r"""
INS/GNSS Simulator — Tahap 1: Peta Globe 3D Navigation (Dark & Light Mode)
Stack: Python + leafmap.maplibregl (MapLibre GL JS v5.3.1) + pywebview

Arsitektur Ringan & Smooth (iGPU VRAM 500 MB):
- Terisolasi penuh di E:\Tugas Akhir\New Firmware\studio\
- Proyeksi 3D Globe (Bola Bumi) native MapLibre GL v5
- Hanya 2 mode mutually exclusive (teardown total via setStyle(..., { diff: false })):
    1. Navigation 3D (Dark)  : Gaya Mapbox Navigation Night / FireMap.live (jalan biru & ungu, batas darat ungu, blok gedung 3D berwarna)
    2. Navigation 3D (Light) : Gaya Navigation 3D terang (OpenFreeMap Liberty murni vektor + blok gedung 3D berwarna)
- Smooth Zoom Architecture:
    * Cache style JSON lokal (studio/cache/) -> instant boot & mode switch
    * WebView2 persistent disk cache (private_mode=False, storage_path=studio/cache/webview_cache)
    * MapLibre cancelPendingTileRequestsWhileZooming=True, maxTileCacheSize=64 (vector only ~15 MB VRAM), maxTileCacheZoomLevels=4
    * Smooth scrollZoom wheel rate (1/300) + rAF-throttled WGS-84 HUD (0 DOM jank)
    * DPR <= 1.25, antialias=False
"""

from __future__ import annotations

import functools
import http.server
import json
import os
import shutil
import subprocess
import threading
import urllib.parse
import urllib.request
import webbrowser
from pathlib import Path

import data_feeds
import mission_io
import leafmap.maplibregl as leafmap_ml
import maplibre._utils as _ml_utils
import maplibre.map as _ml_map


def _read_internal_file_utf8(*args: str) -> str:
    """Fix bug Windows cp1252 pada maplibre._utils.read_internal_file saat membaca pywidget.js."""
    with open(_ml_utils.get_internal_file_path(*args), encoding="utf-8") as f:
        return f.read()


_ml_utils.read_internal_file = _read_internal_file_utf8
_ml_map.read_internal_file = _read_internal_file_utf8

# Koordinat WGS-84 (EPSG:4326): Surabaya, Indonesia
SURABAYA_LON = 112.7521
SURABAYA_LAT = -7.2575
INITIAL_ZOOM = 2.6
INITIAL_PITCH = 32.0
INITIAL_BEARING = -12.0

# Optimasi VRAM 500 MB + Smooth Vector Zoom
MAX_DPR = 1.25
MAX_TILE_CACHE_SIZE = 64  # Vector tiles sangat kecil (~40 KB/tile -> < 15 MB VRAM)
MAX_TILE_CACHE_ZOOM_LEVELS = 4

OPENFREEMAP_DARK_BASE_URL = "https://tiles.openfreemap.org/styles/fiord"
OPENFREEMAP_LIGHT_BASE_URL = "https://tiles.openfreemap.org/styles/liberty"
OPENFREEMAP_SPRITE_URL = "https://tiles.openfreemap.org/sprites/ofm_f384/ofm"

EMPTY_BOOT_STYLE = {
    "version": 8,
    "projection": {"type": "globe"},
    "sources": {},
    "layers": [],
}


def ensure_cached_styles(cache_dir: Path) -> None:
    """Cache style JSON OpenFreeMap secara lokal agar startup & pindah mode instan (0 ms network)."""
    cache_dir.mkdir(parents=True, exist_ok=True)
    targets = [
        ("style_dark_base.json", OPENFREEMAP_DARK_BASE_URL),
        ("style_light_base.json", OPENFREEMAP_LIGHT_BASE_URL),
    ]
    for filename, url in targets:
        dest = cache_dir / filename
        if dest.exists() and dest.stat().st_size > 1000:
            continue
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "sim-map-v1/1.0"})
            with urllib.request.urlopen(req, timeout=10) as resp:
                data = resp.read()
            if len(data) > 1000:
                dest.write_bytes(data)
        except Exception:
            # Fallback otomatis ke URL online di browser bila pre-cache gagal
            pass


def build_map_html() -> str:
    """Bangun halaman peta Globe 3D Navigation fullscreen menggunakan leafmap.maplibregl."""
    m = leafmap_ml.Map(
        center=[SURABAYA_LON, SURABAYA_LAT],
        zoom=INITIAL_ZOOM,
        pitch=INITIAL_PITCH,
        bearing=INITIAL_BEARING,
        style=EMPTY_BOOT_STYLE,
        max_pitch=85,
        controls={},
    )

    raw_html = m.to_html(
        title="Navigation 3D Globe — WGS-84",
        width="100%",
        height="100vh",
    )

    old_bootstrap = (
        'window.pymaplibregl=function({mapOptions:y,calls:h})'
        '{let m="pymaplibregl",x=document.getElementById(m),'
        'g=new sl(Object.assign({container:x?.id},y));'
        'g.getMap().on("load",()=>{g.render(h)})}'
    )
    new_bootstrap = (
        'window.pymaplibregl=function({mapOptions:y,calls:h})'
        '{let m="pymaplibregl",x=document.getElementById(m);'
        f'const safeOpts=Object.assign({{container:x?.id,pixelRatio:Math.min(window.devicePixelRatio||1,{MAX_DPR}),'
        f'maxTileCacheSize:{MAX_TILE_CACHE_SIZE},maxTileCacheZoomLevels:{MAX_TILE_CACHE_ZOOM_LEVELS},'
        'cancelPendingTileRequestsWhileZooming:true,refreshExpiredTiles:false,fadeDuration:180,'
        'canvasContextAttributes:{alpha:true,antialias:false,powerPreference:"default"}},y);'
        'let g=new sl(safeOpts);'
        'window.__simMap=g.getMap();'
        'if(window.__onSimMapReady){window.__onSimMapReady(window.__simMap);}'
        'window.__simMap.on("load",()=>{g.render(h)})}'
    )

    if old_bootstrap not in raw_html:
        raise RuntimeError(
            "Format template leafmap.maplibregl berubah; bootstrap pymaplibregl tidak ditemukan."
        )

    patched_html = raw_html.replace(old_bootstrap, new_bootstrap, 1)

    # 1b) True 3D Depth Horizon Fog langsung di vertex shader fillExtrusion:
    #     Setiap gedung tinggi memudar seragam dari alas sampai atap berdasarkan jarak 3D alasnya ke horizon
    #     (TIDAK PERNAH terpotong garis kabut 2D di tengah gedung!).
    old_fe_proj = (
        "#ifdef GLOBE\n"
        "vec3 spherePos=projectToSphere(posInTile,a_pos);gl_Position=interpolateProjectionFor3D(posInTile,spherePos,elevation);\n"
        "#else\n"
        "gl_Position=u_projection_matrix*vec4(posInTile,elevation,1.0);\n"
        "#endif"
    )
    new_fe_proj = (
        "vec4 _fogBasePos;\n"
        "#ifdef GLOBE\n"
        "vec3 spherePos=projectToSphere(posInTile,a_pos);gl_Position=interpolateProjectionFor3D(posInTile,spherePos,elevation);_fogBasePos=interpolateProjectionFor3D(posInTile,spherePos,0.0);\n"
        "#else\n"
        "gl_Position=u_projection_matrix*vec4(posInTile,elevation,1.0);_fogBasePos=u_projection_matrix*vec4(posInTile,0.0,1.0);\n"
        "#endif"
    )
    old_fe_end = (
        "v_color.b+=clamp(color.b*directional*u_lightcolor.b,mix(0.0,0.3,1.0-u_lightcolor.b),1.0);v_color*=u_opacity;}"
    )
    new_fe_end = (
        "v_color.b+=clamp(color.b*directional*u_lightcolor.b,mix(0.0,0.3,1.0-u_lightcolor.b),1.0);"
        "float _pitchTan=abs(u_projection_matrix[2].y)/(3.0*max(abs(u_projection_matrix[2].w),0.0001));"
        "float _pitchW=smoothstep(1.35,3.2,_pitchTan);"
        "float _horNdcY=3.0/max(_pitchTan,0.001);"
        "float _baseNdcY=_fogBasePos.y/max(_fogBasePos.w,0.0001);"
        "float _bFog=_pitchW*(1.0-smoothstep(0.04,0.52,_horNdcY-_baseNdcY));"
        "vec3 _fogCol=(u_lightintensity>0.40)?vec3(0.192,0.212,0.267):vec3(0.804,0.898,0.976);"
        "v_color.rgb=mix(v_color.rgb,_fogCol,_bFog*0.97);"
        "v_color*=u_opacity;}"
    )
    if old_fe_proj in patched_html and old_fe_end in patched_html:
        patched_html = patched_html.replace(old_fe_proj, new_fe_proj, 1)
        patched_html = patched_html.replace(old_fe_end, new_fe_end, 1)

    ui_css = """
<link rel="stylesheet" href="./assets/fonts.css">
<style>
  html, body {
    margin: 0 !important;
    padding: 0 !important;
    width: 100vw !important;
    height: 100vh !important;
    overflow: hidden !important;
    background-color: #303542;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    -webkit-font-smoothing: antialiased;
  }
  #starfield {
    position: fixed;
    inset: 0;
    width: 100vw;
    height: 100vh;
    z-index: 0;
    pointer-events: none;
    display: block;
  }
  #pymaplibregl {
    width: 100vw !important;
    height: 100vh !important;
    position: fixed !important;
    inset: 0 !important;
    z-index: 1;
    background: transparent !important;
  }
  #wind-canvas {
    position: fixed;
    inset: 0;
    width: 100vw;
    height: 100vh;
    z-index: 2;
    pointer-events: none;
    display: block;
  }
  /* Top-center frameless Saltmere-inspired navbar: Home | Mission (Jingga & Krim gradient) */
  #center-mode-pill {
    position: fixed;
    top: 22px;
    left: 50%;
    transform: translateX(-50%);
    z-index: 9999;
    display: inline-flex;
    align-items: center;
    gap: 40px;
    padding: 4px 10px;
    background: transparent;
    border: none;
    box-shadow: none;
    user-select: none;
  }
  #center-pill-track,
  #center-pill-thumb {
    display: none;
  }
  .pill-tab {
    position: relative;
    z-index: 2;
    appearance: none;
    border: none;
    outline: none;
    background: transparent;
    min-width: auto;
    height: auto;
    padding: 6px 2px 11px 2px;
    border-radius: 0;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 18px;
    font-weight: 500;
    letter-spacing: -0.015em;
    color: #ffffff;
    text-shadow: 0 1px 10px rgba(12, 14, 22, 0.55);
    cursor: pointer;
    transition: color 0.25s ease, opacity 0.25s ease, transform 0.22s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .pill-tab span {
    display: inline-block;
    transition: opacity 0.25s ease, filter 0.25s ease;
  }
  /* Signature Saltmere left-to-right fading gradient underline (Krim -> Jingga -> transparan) */
  .pill-tab::after {
    content: "";
    position: absolute;
    left: 0;
    right: -4px;
    bottom: 2px;
    height: 2px;
    border-radius: 9999px;
    background: linear-gradient(90deg, #FFF2DA 0%, #FFB06E 36%, #EC6028 68%, rgba(236, 96, 40, 0) 100%);
    box-shadow: 0 0 10px rgba(241, 106, 54, 0.42);
    transform: scaleX(0);
    transform-origin: left center;
    opacity: 0;
    pointer-events: none;
    transition: transform 0.34s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.26s ease;
  }
  .pill-tab.active::after,
  .pill-tab:hover::after {
    transform: scaleX(1);
    opacity: 1;
  }
  .pill-tab.active span,
  .pill-tab:hover span {
    background: linear-gradient(95deg, #FFF3DF 0%, #FFB878 48%, #F26A34 100%);
    -webkit-background-clip: text;
    background-clip: text;
    color: transparent;
    text-shadow: none;
    filter: drop-shadow(0 1px 8px rgba(241, 106, 54, 0.34));
  }
  .pill-tab:not(.active):not(:hover) {
    opacity: 0.88;
  }
  /* Adaptive high-contrast mode on light maps (Light 3D / Tactical Sand / Topografi) */
  body.theme-light .pill-tab {
    color: rgba(34, 28, 24, 0.86);
    text-shadow: 0 1px 10px rgba(252, 248, 240, 0.82);
  }
  body.theme-light .pill-tab::after {
    background: linear-gradient(90deg, #D94C18 0%, #F16A36 42%, #F6BA7E 76%, rgba(246, 186, 126, 0) 100%);
    box-shadow: 0 1px 6px rgba(217, 76, 24, 0.26);
  }
  body.theme-light .pill-tab.active span,
  body.theme-light .pill-tab:hover span {
    background: linear-gradient(95deg, #CC4414 0%, #E85D2A 52%, #F08A4B 100%);
    -webkit-background-clip: text;
    background-clip: text;
    color: transparent;
    text-shadow: none;
    filter: drop-shadow(0 1px 6px rgba(252, 248, 240, 0.85));
  }
  /* Left-edge Light Liquid Glass Dock (Map, Satellite, Wind, Camera) with S-curve concave flares */
  #side-glass-dock {
    box-sizing: border-box;
    position: fixed;
    left: 0;
    top: 50%;
    transform: translateY(-50%);
    z-index: 9998;
    width: 76px;
    height: 336px;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 12px;
    padding: 46px 12px;
    user-select: none;
    pointer-events: none;
  }
  #side-dock-glass {
    position: absolute;
    inset: 0;
    background: linear-gradient(
      160deg,
      rgba(255, 255, 255, 0.34) 0%,
      rgba(255, 255, 255, 0.11) 52%,
      rgba(255, 255, 255, 0.22) 100%
    );
    backdrop-filter: blur(11px) saturate(210%) brightness(1.06);
    -webkit-backdrop-filter: blur(11px) saturate(210%) brightness(1.06);
    clip-path: path("M 0 0 C 0 20 16 34 38 34 A 38 38 0 0 1 76 72 L 76 264 A 38 38 0 0 1 38 302 C 16 302 0 316 0 336 Z");
    pointer-events: auto;
  }
  #side-dock-rim {
    position: absolute;
    inset: 0;
    width: 76px;
    height: 336px;
    pointer-events: none;
    filter: drop-shadow(3px 6px 14px rgba(28, 22, 18, 0.18));
  }
  .dock-btn {
    position: relative;
    z-index: 2;
    pointer-events: auto;
    appearance: none;
    border: 1px solid rgba(255, 255, 255, 0.85);
    outline: none;
    width: 52px;
    height: 52px;
    border-radius: 50%;
    background: #FCF9F4;
    color: #292524;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    cursor: pointer;
    box-shadow: 0 3px 10px rgba(28, 22, 18, 0.12), 0 1px 2px rgba(28, 22, 18, 0.06);
    transition: transform 0.18s cubic-bezier(0.22, 1, 0.36, 1), background 0.18s ease, color 0.18s ease, box-shadow 0.18s ease, border-color 0.18s ease;
  }
  .dock-btn:hover {
    transform: scale(1.05);
    background: #FFF3EC;
    color: #E85D2A;
    border-color: rgba(232, 93, 42, 0.35);
    box-shadow: 0 6px 16px rgba(232, 93, 42, 0.20);
  }
  .dock-btn.locked {
    background: rgba(245, 241, 234, 0.72);
    color: #8C857B;
    border-color: rgba(255, 255, 255, 0.52);
    cursor: not-allowed;
    box-shadow: 0 2px 6px rgba(28, 22, 18, 0.08);
  }
  .dock-btn.locked:hover {
    transform: none;
    background: rgba(245, 241, 234, 0.78);
    color: #8C857B;
    border-color: rgba(255, 255, 255, 0.55);
    box-shadow: 0 2px 6px rgba(28, 22, 18, 0.08);
  }
  #dock-btn-camera .icon-cam-on {
    display: block;
  }
  #dock-btn-camera .icon-cam-off {
    display: none;
  }
  #dock-btn-camera.locked .icon-cam-on {
    display: none;
  }
  #dock-btn-camera.locked .icon-cam-off {
    display: block;
  }
  .dock-btn.open {
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border-color: rgba(255, 255, 255, 0.32);
    color: #ffffff;
    box-shadow: 0 6px 16px rgba(232, 93, 42, 0.40);
  }
  .dock-btn svg {
    width: 17px;
    height: 17px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.65;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  .dock-btn::after {
    content: attr(data-label);
    position: absolute;
    left: 62px;
    padding: 5px 10px;
    border-radius: 8px;
    background: rgba(252, 249, 244, 0.96);
    border: 1px solid rgba(232, 93, 42, 0.22);
    box-shadow: 0 4px 12px rgba(28, 22, 18, 0.14);
    color: #1C1917;
    font-size: 12px;
    font-weight: 500;
    white-space: nowrap;
    opacity: 0;
    pointer-events: none;
    transform: translateX(-4px);
    transition: opacity 0.15s ease, transform 0.15s ease;
  }
  .dock-btn:not(.open):hover::after {
    opacity: 1;
    transform: translateX(0);
  }
  /* Crystal iPhone Liquid Glass Popover Panel */
  #dock-popover {
    display: none;
    position: fixed;
    left: 90px;
    top: 50%;
    transform: translateY(-50%);
    z-index: 9998;
    width: 288px;
    border-radius: 22px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.22),
      0 4px 12px rgba(15, 12, 10, 0.08),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
    overflow: hidden;
    user-select: none;
  }
  #dock-popover.visible {
    display: block;
    animation: popSlideIn 0.18s cubic-bezier(0.22, 1, 0.36, 1);
  }
  @keyframes popSlideIn {
    from { opacity: 0; transform: translate(-8px, -50%); }
    to   { opacity: 1; transform: translate(0, -50%); }
  }
  .pop-section {
    display: none;
  }
  .pop-section.active {
    display: block;
  }
  .pop-row {
    padding: 15px 18px;
    border-bottom: 1px solid rgba(28, 25, 23, 0.08);
  }
  .pop-row:last-child {
    border-bottom: none;
  }
  .pop-row-flex {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
  }
  .pop-title {
    font-size: 14px;
    font-weight: 600;
    color: #1C1917;
    letter-spacing: -0.015em;
    line-height: 1.3;
  }
  .pop-sub {
    margin-top: 2px;
    font-size: 12px;
    font-weight: 400;
    color: #78716C;
    line-height: 1.35;
  }
  /* Sleek iOS-style switch with Signal Orange active state */
  .ios-switch {
    position: relative;
    width: 44px;
    height: 26px;
    border-radius: 9999px;
    border: none;
    background: #D6D1C7;
    cursor: pointer;
    flex-shrink: 0;
    transition: background 0.2s ease;
    padding: 0;
  }
  .ios-switch::after {
    content: "";
    position: absolute;
    top: 3px;
    left: 3px;
    width: 20px;
    height: 20px;
    border-radius: 50%;
    background: #ffffff;
    box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);
    transition: transform 0.2s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .ios-switch.on {
    background: #E85D2A;
  }
  .ios-switch.on::after {
    transform: translateX(18px);
  }
  /* Segmented choice chips inside popover */
  .chip-group {
    margin-top: 10px;
    display: flex;
    gap: 6px;
    flex-wrap: wrap;
  }
  .chip-btn {
    appearance: none;
    border: 1px solid rgba(28, 25, 23, 0.11);
    background: #ECE8DF;
    color: #292524;
    padding: 6px 11px;
    border-radius: 9999px;
    font-family: inherit;
    font-size: 12px;
    font-weight: 500;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    gap: 5px;
    transition: background 0.16s ease, color 0.16s ease, border-color 0.16s ease;
  }
  .chip-btn:hover {
    background: #E2DCD0;
  }
  .chip-btn.active {
    background: #E85D2A;
    border-color: #E85D2A;
    color: #ffffff;
  }
  .chip-dot {
    width: 7px;
    height: 7px;
    border-radius: 50%;
    display: inline-block;
  }
  .wind-metric-grid {
    margin-top: 10px;
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .wind-metric-box {
    padding: 9px 11px;
    border-radius: 12px;
    background: #EFECE4;
    border: 1px solid rgba(28, 25, 23, 0.06);
  }
  .wind-metric-val {
    font-size: 15px;
    font-weight: 600;
    color: #1C1917;
    letter-spacing: -0.02em;
  }
  .wind-metric-lbl {
    font-size: 11px;
    color: #78716C;
    margin-top: 1px;
  }
  #sat-detail-card {
    display: none;
    position: fixed;
    bottom: 14px;
    right: 14px;
    z-index: 9999;
    min-width: 280px;
    padding: 10px 12px;
    border-radius: 12px;
    background: rgba(26, 23, 21, 0.92);
    border: 1px solid rgba(232, 93, 42, 0.45);
    box-shadow: 0 6px 20px rgba(0, 0, 0, 0.45);
    backdrop-filter: blur(10px);
  }
  .maplibregl-ctrl-attrib {
    font-size: 10px !important;
    background: rgba(15, 23, 42, 0.65) !important;
    color: #cbd5e1 !important;
  }
  .maplibregl-ctrl-attrib a {
    color: #93c5fd !important;
  }

  /* =========================================================================
     MISSION PLANNER SPLIT WORKSPACE (FireTrace Light Warm Ivory + Signal Orange)
     ========================================================================= */
  :root {
    --mp-sidebar-w: 312px;
    --mp-table-h: 248px;
    --mp-active-right: 0px;
    --mp-active-bottom: 0px;
    --ft-bg: #F6F3EC;
    --ft-card: #FCF9F4;
    --ft-surface: #EFEBE2;
    --ft-border: #E2DBD0;
    --ft-ink: #1C1917;
    --ft-muted: #78716C;
    --ft-orange: #E85D2A;
    --ft-orange-hi: #F16A36;
    --ft-orange-lo: #D44D1B;
    --ft-orange-soft: #FFF1EA;
  }

  /* Smooth viewport shrink in Mission mode — default 100% full-screen until user checks Panel */
  body.mission-active {
    background-color: var(--ft-bg);
  }
  body.mission-active.mp-show-right {
    --mp-active-right: var(--mp-sidebar-w);
  }
  body.mission-active.mp-show-bottom {
    --mp-active-bottom: var(--mp-table-h);
  }
  body.mission-active #pymaplibregl,
  body.mission-active #wind-canvas {
    width: calc(100vw - var(--mp-active-right)) !important;
    height: calc(100vh - var(--mp-active-bottom)) !important;
    top: 0 !important;
    left: 0 !important;
    right: var(--mp-active-right) !important;
    bottom: var(--mp-active-bottom) !important;
    transition: border-radius 0.22s ease;
  }
  body.mission-active.mp-show-right #pymaplibregl {
    border-top-right-radius: 20px;
    border-bottom-right-radius: 20px;
    overflow: hidden;
  }
  body.mission-active.mp-show-bottom #pymaplibregl {
    border-bottom-left-radius: 20px;
    border-bottom-right-radius: 20px;
    overflow: hidden;
  }
  #center-mode-pill {
    transition: left 0.56s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #center-mode-pill {
    left: calc((100vw - var(--mp-active-right)) / 2);
  }
  #side-glass-dock,
  #dock-popover {
    transition:
      top 0.56s cubic-bezier(0.22, 1, 0.36, 1),
      opacity 0.62s cubic-bezier(0.22, 1, 0.36, 1),
      transform 0.68s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #side-glass-dock,
  body.mission-active #dock-popover {
    top: calc((100vh - var(--mp-active-bottom)) / 2);
  }
  body.mission-active #sat-detail-card {
    right: calc(var(--mp-active-right) + 14px);
    bottom: calc(var(--mp-active-bottom) + 64px);
  }
  body.mp-resizing,
  body.mp-resizing * {
    user-select: none !important;
  }
  body.mp-col-resizing,
  body.mp-col-resizing * {
    cursor: col-resize !important;
  }
  body.mp-resizing #center-mode-pill,
  body.mp-resizing #side-glass-dock,
  body.mp-resizing #dock-popover,
  body.mp-resizing #mp-panel-wrap {
    transition: none !important;
  }

  /* Drag-to-resize handles (Sidebar Kanan & Tabel Bawah) */
  #mp-resize-sidebar,
  #mp-resize-table {
    display: none;
    position: fixed;
    z-index: 9997;
    touch-action: none;
  }
  body.mission-active.mp-show-right #mp-resize-sidebar {
    display: block;
    top: 0;
    bottom: 0;
    right: calc(var(--mp-sidebar-w) - 4px);
    width: 8px;
    cursor: ew-resize;
  }
  body.mission-active.mp-show-bottom #mp-resize-table {
    display: block;
    left: 0;
    right: var(--mp-active-right);
    bottom: calc(var(--mp-table-h) - 4px);
    height: 8px;
    cursor: ns-resize;
  }
  #mp-resize-sidebar::before,
  #mp-resize-table::before {
    content: "";
    position: absolute;
    background: transparent;
    transition: background 0.14s ease;
  }
  #mp-resize-sidebar::before {
    top: 0;
    bottom: 0;
    left: 3px;
    width: 2px;
  }
  #mp-resize-table::before {
    left: 0;
    right: 0;
    top: 3px;
    height: 2px;
  }
  #mp-resize-sidebar:hover::before,
  #mp-resize-sidebar.active::before,
  #mp-resize-table:hover::before,
  #mp-resize-table.active::before {
    background: var(--ft-orange);
  }
  #mp-resize-sidebar::after,
  #mp-resize-table::after {
    content: "";
    position: absolute;
    border-radius: 9999px;
    background: #C9BFAE;
    opacity: 0.72;
    transition: background 0.14s ease, opacity 0.14s ease, transform 0.14s ease;
  }
  #mp-resize-sidebar::after {
    top: 50%;
    left: 2px;
    width: 4px;
    height: 36px;
    transform: translateY(-50%);
  }
  #mp-resize-table::after {
    left: 50%;
    top: 2px;
    width: 36px;
    height: 4px;
    transform: translateX(-50%);
  }
  #mp-resize-sidebar:hover::after,
  #mp-resize-sidebar.active::after,
  #mp-resize-table:hover::after,
  #mp-resize-table.active::after {
    background: var(--ft-orange);
    opacity: 1;
  }

  /* Right Inspector Sidebar (BRANJA Organic Orange-Cream-White Mesh + Liquid Glass Cards) */
  #mission-sidebar {
    display: none;
    box-sizing: border-box;
    position: fixed;
    top: 8px;
    right: 8px;
    bottom: 8px;
    width: calc(var(--mp-sidebar-w) - 16px);
    z-index: 9995;
    border-radius: 22px;
    background:
      radial-gradient(ellipse 98% 46% at 96% 6%, rgba(241, 106, 54, 0.30) 0%, rgba(255, 174, 118, 0.16) 44%, rgba(255, 248, 238, 0) 76%),
      radial-gradient(ellipse 88% 44% at 4% 48%, rgba(255, 206, 156, 0.34) 0%, rgba(255, 240, 220, 0.14) 52%, rgba(255, 255, 255, 0) 80%),
      radial-gradient(ellipse 92% 40% at 92% 94%, rgba(232, 93, 42, 0.24) 0%, rgba(253, 194, 142, 0.14) 48%, rgba(255, 255, 255, 0) 78%),
      linear-gradient(175deg, #FFFDFB 0%, #FAF3E8 52%, #FDF8F1 100%);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 10px 30px rgba(28, 20, 14, 0.12), inset 0 1px 0 rgba(255, 255, 255, 0.94);
    color: var(--ft-ink);
    flex-direction: column;
    overflow: hidden;
    user-select: none;
  }
  body.mission-active.mp-show-right #mission-sidebar {
    display: flex;
  }
  .mp-side-header {
    padding: 14px 16px 12px;
    background: rgba(255, 253, 250, 0.46);
    border-bottom: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(185%);
    -webkit-backdrop-filter: blur(18px) saturate(185%);
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    flex-shrink: 0;
  }
  .mp-side-brand {
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .mp-brand-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: var(--ft-orange);
    box-shadow: 0 0 0 3px rgba(232, 93, 42, 0.16);
  }
  .mp-side-title {
    font-size: 13.5px;
    font-weight: 700;
    letter-spacing: -0.015em;
    color: var(--ft-ink);
  }
  .mp-count-pill {
    padding: 2px 9px;
    border-radius: 9999px;
    background: rgba(255, 255, 255, 0.62);
    border: 1px solid rgba(232, 93, 42, 0.28);
    backdrop-filter: blur(10px);
    color: var(--ft-orange);
    font-size: 11px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
  }
  .mp-side-scroll {
    flex: 1;
    overflow-y: auto;
    padding: 12px 14px;
    display: flex;
    flex-direction: column;
    gap: 11px;
  }
  .mp-side-scroll::-webkit-scrollbar,
  .mp-table-wrap::-webkit-scrollbar {
    width: 6px;
    height: 6px;
  }
  .mp-side-scroll::-webkit-scrollbar-thumb,
  .mp-table-wrap::-webkit-scrollbar-thumb {
    background: rgba(182, 152, 126, 0.42);
    border-radius: 9999px;
  }
  .mp-card {
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.68) 0%,
      rgba(255, 252, 248, 0.40) 56%,
      rgba(255, 255, 255, 0.56) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.84);
    border-radius: 16px;
    padding: 12px 13px;
    backdrop-filter: blur(18px) saturate(185%);
    -webkit-backdrop-filter: blur(18px) saturate(185%);
    box-shadow:
      0 8px 24px rgba(186, 108, 62, 0.08),
      0 2px 6px rgba(28, 22, 18, 0.04),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.94),
      inset 1px 0 1px rgba(255, 255, 255, 0.55);
    will-change: transform;
    transition: border-color 0.16s ease, box-shadow 0.16s ease;
  }
  .mp-card.mp-floating {
    position: fixed !important;
    z-index: 10050 !important;
    margin: 0 !important;
    pointer-events: none !important;
    border-color: rgba(232, 93, 42, 0.55) !important;
    box-shadow: 0 20px 42px rgba(24, 18, 12, 0.24), 0 6px 14px rgba(232, 93, 42, 0.14) !important;
    transform: scale(1.025) rotate(0.4deg);
    transition: box-shadow 0.16s ease, border-color 0.16s ease;
  }
  .mp-card.mp-settling {
    transition: left 0.2s cubic-bezier(0.22, 1, 0.36, 1), top 0.2s cubic-bezier(0.22, 1, 0.36, 1), transform 0.2s cubic-bezier(0.22, 1, 0.36, 1), box-shadow 0.2s ease !important;
    transform: scale(1) rotate(0deg) !important;
    box-shadow: 0 4px 12px rgba(24, 18, 12, 0.10) !important;
  }
  .mp-card-placeholder {
    border-radius: 12px;
    border: 1.5px dashed rgba(232, 93, 42, 0.42);
    background: rgba(232, 93, 42, 0.06);
    box-sizing: border-box;
    flex-shrink: 0;
    transition: height 0.18s ease;
  }
  .mp-card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    margin-bottom: 8px;
    cursor: grab;
  }
  .mp-card-head:active {
    cursor: grabbing;
  }
  .mp-card-title-wrap {
    display: inline-flex;
    align-items: center;
    gap: 5px;
  }
  .mp-drag-grip {
    width: 12px;
    height: 12px;
    color: #B6ADA0;
    flex-shrink: 0;
    transition: color 0.14s ease;
  }
  .mp-card-head:hover .mp-drag-grip {
    color: var(--ft-orange);
  }
  .mp-card-title {
    font-size: 11px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.05em;
    color: var(--ft-muted);
  }
  .mp-field-grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 8px;
    align-items: end;
  }
  .mp-field {
    display: flex;
    flex-direction: column;
    justify-content: flex-end;
    gap: 3px;
    min-width: 0;
  }
  .mp-field.full {
    grid-column: 1 / -1;
  }
  .mp-field label {
    font-size: 10.5px;
    font-weight: 500;
    color: var(--ft-muted);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .mp-input {
    box-sizing: border-box;
    width: 100%;
    height: 30px;
    padding: 0 9px;
    border-radius: 9px;
    border: 1px solid rgba(28, 22, 18, 0.10);
    background: rgba(255, 255, 255, 0.58);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.85);
    color: var(--ft-ink);
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
    outline: none;
    transition: border-color 0.15s ease, background 0.15s ease, box-shadow 0.15s ease;
  }
  .mp-input:focus {
    border-color: var(--ft-orange);
    background: rgba(255, 255, 255, 0.90);
    box-shadow: 0 0 0 3px rgba(232, 93, 42, 0.12);
  }
  .mp-seg-toggle {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 4px;
    padding: 3px;
    border-radius: 10px;
    background: rgba(255, 255, 255, 0.46);
    border: 1px solid rgba(255, 255, 255, 0.80);
    box-shadow: inset 0 1px 2px rgba(28, 22, 18, 0.05);
  }
  .mp-seg-btn {
    appearance: none;
    border: none;
    background: transparent;
    color: var(--ft-muted);
    height: 25px;
    border-radius: 6px;
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.15s ease, color 0.15s ease;
  }
  .mp-seg-btn.active {
    background: var(--ft-orange);
    color: #FFFFFF;
    box-shadow: 0 1px 4px rgba(232, 93, 42, 0.30);
  }
  .mp-home-coords {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 6px;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
  }
  .mp-home-stat {
    min-width: 0;
    padding: 6px 9px;
    border-radius: 9px;
    background: rgba(255, 255, 255, 0.56);
    border: 1px solid rgba(255, 255, 255, 0.84);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.9);
  }
  .mp-home-stat span {
    display: block;
    font-size: 10px;
    color: var(--ft-muted);
  }
  .mp-home-stat strong {
    display: block;
    font-size: 11.5px;
    color: var(--ft-ink);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .mp-mini-btn {
    appearance: none;
    border: 1px solid rgba(232, 93, 42, 0.30);
    background: rgba(255, 244, 236, 0.76);
    color: var(--ft-orange);
    padding: 3px 9px;
    border-radius: 8px;
    font-family: inherit;
    font-size: 11px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.15s ease, color 0.15s ease;
  }
  .mp-mini-btn:hover,
  .mp-mini-btn.active {
    background: var(--ft-orange);
    color: #FFFFFF;
  }
  .mp-cmd-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 5px;
  }
  .mp-cmd-chip {
    appearance: none;
    border: 1px solid rgba(28, 22, 18, 0.09);
    background: rgba(255, 255, 255, 0.56);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.88);
    color: var(--ft-ink);
    padding: 6px 8px;
    border-radius: 9px;
    font-family: inherit;
    font-size: 11px;
    font-weight: 600;
    text-align: left;
    cursor: pointer;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    transition: all 0.14s ease;
  }
  .mp-cmd-chip:hover {
    border-color: rgba(232, 93, 42, 0.45);
    background: rgba(255, 241, 232, 0.88);
    color: var(--ft-orange);
  }
  .mp-cmd-chip.active {
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border-color: var(--ft-orange);
    box-shadow: 0 3px 10px rgba(232, 93, 42, 0.30);
    color: #FFFFFF;
  }
  .mp-hint {
    margin-top: 7px;
    font-size: 11px;
    color: var(--ft-muted);
    line-height: 1.38;
  }

  /* Pinned Liquid Glass Action Footer inside Right Sidebar */
  .mp-side-footer {
    padding: 11px 14px 13px;
    background: rgba(255, 252, 248, 0.52);
    border-top: 1px solid rgba(255, 255, 255, 0.80);
    backdrop-filter: blur(18px) saturate(185%);
    -webkit-backdrop-filter: blur(18px) saturate(185%);
    display: flex;
    flex-direction: column;
    gap: 8px;
    flex-shrink: 0;
  }
  .mp-action-row {
    display: grid;
    grid-template-columns: 1fr auto;
    gap: 7px;
  }
  .mp-btn {
    appearance: none;
    border-radius: 10px;
    height: 36px;
    padding: 0 12px;
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 600;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    gap: 6px;
    transition: transform 0.12s ease, background 0.16s ease, box-shadow 0.16s ease, border-color 0.16s ease;
  }
  .mp-btn:active {
    transform: scale(0.98);
  }
  .mp-btn svg {
    width: 15px;
    height: 15px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.85;
    stroke-linecap: round;
    stroke-linejoin: round;
    flex-shrink: 0;
  }
  .mp-btn-secondary {
    background: rgba(255, 255, 255, 0.62);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 2px 8px rgba(28, 22, 18, 0.06), inset 0 1px 0 rgba(255, 255, 255, 0.94);
    color: var(--ft-ink);
  }
  .mp-btn-secondary:hover {
    background: rgba(255, 255, 255, 0.86);
    border-color: rgba(232, 93, 42, 0.28);
  }
  .mp-btn-danger {
    background: rgba(255, 240, 236, 0.72);
    border: 1px solid rgba(220, 38, 38, 0.24);
    color: #B91C1C;
    padding: 0 11px;
  }
  .mp-btn-danger:hover {
    background: rgba(254, 226, 226, 0.90);
    border-color: rgba(220, 38, 38, 0.42);
  }
  .mp-btn-primary {
    width: 100%;
    height: 40px;
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border: 1px solid rgba(255, 255, 255, 0.28);
    color: #FFFFFF;
    box-shadow: 0 6px 16px rgba(232, 93, 42, 0.34), inset 0 1px 0 rgba(255, 255, 255, 0.30);
  }
  .mp-btn-primary:hover {
    box-shadow: 0 8px 20px rgba(232, 93, 42, 0.46), inset 0 1px 0 rgba(255, 255, 255, 0.34);
    filter: brightness(1.03);
  }
  #mp-status-toast {
    display: none;
    padding: 7px 10px;
    border-radius: 10px;
    background: rgba(255, 243, 235, 0.82);
    border: 1px solid rgba(232, 93, 42, 0.28);
    backdrop-filter: blur(12px);
    color: var(--ft-orange-lo);
    font-size: 11px;
    font-weight: 600;
  }
  #mp-status-toast.show {
    display: block;
  }

  /* Bottom Route Table Dock (BRANJA Organic Orange-Cream-White Mesh + Liquid Glass) */
  #mission-table-dock {
    display: none;
    box-sizing: border-box;
    position: fixed;
    left: 8px;
    right: calc(var(--mp-active-right) + 8px);
    bottom: 8px;
    height: calc(var(--mp-table-h) - 16px);
    z-index: 9994;
    border-radius: 22px;
    background:
      radial-gradient(ellipse 42% 120% at 92% 8%, rgba(241, 106, 54, 0.26) 0%, rgba(255, 182, 128, 0.14) 48%, rgba(255, 255, 255, 0) 78%),
      radial-gradient(ellipse 38% 110% at 12% 96%, rgba(255, 198, 148, 0.28) 0%, rgba(255, 240, 220, 0.12) 50%, rgba(255, 255, 255, 0) 78%),
      linear-gradient(180deg, #FFFDFB 0%, #FAF3E8 100%);
    border: 1px solid rgba(255, 255, 255, 0.88);
    box-shadow: 0 10px 28px rgba(28, 20, 14, 0.11), inset 0 1px 0 rgba(255, 255, 255, 0.94);
    color: var(--ft-ink);
    flex-direction: column;
    overflow: hidden;
  }
  body.mission-active.mp-show-bottom #mission-table-dock {
    display: flex;
  }

  /* iPhone Liquid Glass "Panel" Switcher anchored to bottom-right of active 2D map viewport */
  #mp-panel-wrap {
    display: none;
    position: fixed;
    right: calc(var(--mp-active-right) + 18px);
    bottom: calc(var(--mp-active-bottom) + 18px);
    z-index: 9998;
    user-select: none;
    transition: right 0.22s cubic-bezier(0.22, 1, 0.36, 1), bottom 0.22s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #mp-panel-wrap {
    display: block;
  }
  #mp-panel-btn {
    appearance: none;
    height: 40px;
    padding: 0 15px 0 13px;
    border-radius: 9999px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.22),
      0 4px 12px rgba(15, 12, 10, 0.08),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 13px;
    font-weight: 600;
    letter-spacing: -0.01em;
    display: inline-flex;
    align-items: center;
    gap: 7px;
    cursor: pointer;
    transition: transform 0.18s cubic-bezier(0.22, 1, 0.36, 1), background 0.18s ease, box-shadow 0.18s ease, border-color 0.18s ease;
  }
  #mp-panel-btn:hover {
    transform: translateY(-1px) scale(1.03);
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.64) 0%,
      rgba(255, 252, 248, 0.42) 55%,
      rgba(255, 255, 255, 0.54) 100%
    );
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.24),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.96),
      inset 1px 0 1px rgba(255, 255, 255, 0.60);
  }
  #mp-panel-btn.open {
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.66) 0%,
      rgba(255, 252, 248, 0.44) 55%,
      rgba(255, 255, 255, 0.56) 100%
    );
    border-color: rgba(232, 93, 42, 0.46);
    color: var(--ft-orange);
    box-shadow:
      0 14px 36px rgba(232, 93, 42, 0.20),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.95);
  }
  #mp-panel-btn svg {
    width: 15px;
    height: 15px;
    stroke: currentColor;
    fill: none;
    stroke-width: 1.85;
    stroke-linecap: round;
    stroke-linejoin: round;
    flex-shrink: 0;
  }
  #mp-panel-badge {
    display: none;
    min-width: 18px;
    height: 18px;
    padding: 0 5px;
    border-radius: 9999px;
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    color: #FFFFFF;
    font-size: 10.5px;
    font-weight: 700;
    align-items: center;
    justify-content: center;
    box-shadow: 0 2px 6px rgba(232, 93, 42, 0.36);
  }
  #mp-panel-badge.has-count {
    display: inline-flex;
  }
  #mp-panel-menu {
    display: none;
    position: absolute;
    right: 0;
    bottom: calc(100% + 10px);
    width: 240px;
    padding: 8px;
    border-radius: 22px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.22),
      0 4px 12px rgba(15, 12, 10, 0.08),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
  }
  #mp-panel-menu.visible {
    display: block;
    animation: mpGlassPop 0.18s cubic-bezier(0.22, 1, 0.36, 1);
  }
  @keyframes mpGlassPop {
    from { opacity: 0; transform: translateY(6px) scale(0.96); }
    to   { opacity: 1; transform: translateY(0) scale(1); }
  }
  .mp-pm-head {
    padding: 6px 10px 8px;
    font-size: 11px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.06em;
    color: #78716C;
  }
  .mp-pm-item {
    width: 100%;
    appearance: none;
    border: none;
    background: transparent;
    padding: 9px 10px;
    border-radius: 13px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    text-align: left;
    cursor: pointer;
    font-family: inherit;
    transition: background 0.15s ease;
  }
  .mp-pm-item:hover {
    background: rgba(255, 255, 255, 0.62);
  }
  .mp-pm-label {
    font-size: 13px;
    font-weight: 600;
    color: #1C1917;
    line-height: 1.25;
  }
  .mp-pm-sub {
    font-size: 11px;
    color: #78716C;
    margin-top: 1px;
  }
  .mp-pm-check {
    width: 21px;
    height: 21px;
    border-radius: 7px;
    border: 1.5px solid rgba(28, 25, 23, 0.22);
    background: rgba(255, 255, 255, 0.72);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    flex-shrink: 0;
    transition: all 0.16s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-pm-check svg {
    width: 13px;
    height: 13px;
    stroke: #FFFFFF;
    fill: none;
    stroke-width: 2.6;
    stroke-linecap: round;
    stroke-linejoin: round;
    opacity: 0;
    transform: scale(0.6);
    transition: opacity 0.14s ease, transform 0.16s ease;
  }
  .mp-pm-item.checked .mp-pm-check {
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border-color: var(--ft-orange);
    box-shadow: 0 2px 8px rgba(232, 93, 42, 0.35);
  }
  .mp-pm-item.checked .mp-pm-check svg {
    opacity: 1;
    transform: scale(1);
  }
  .mp-table-bar {
    padding: 8px 14px;
    background: rgba(255, 253, 250, 0.50);
    border-bottom: 1px solid rgba(255, 255, 255, 0.78);
    backdrop-filter: blur(16px) saturate(185%);
    -webkit-backdrop-filter: blur(16px) saturate(185%);
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    flex-shrink: 0;
  }
  .mp-table-bar-left {
    display: flex;
    align-items: center;
    gap: 12px;
  }
  .mp-table-heading {
    font-size: 12.5px;
    font-weight: 700;
    color: var(--ft-ink);
    letter-spacing: -0.01em;
  }
  .mp-summary-chips {
    display: flex;
    align-items: center;
    gap: 8px;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
    color: var(--ft-muted);
  }
  .mp-summary-chips b {
    color: var(--ft-ink);
    font-weight: 700;
  }
  .mp-summary-chips .orange {
    color: var(--ft-orange);
  }
  .mp-table-bar-right {
    display: flex;
    align-items: center;
    gap: 6px;
  }
  .mp-table-wrap {
    flex: 1;
    overflow: auto;
    background: transparent;
  }
  #mp-route-table {
    table-layout: fixed;
    width: auto;
    border-collapse: collapse;
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
  }
  #mp-route-table thead th {
    position: sticky;
    top: 0;
    z-index: 2;
    background: rgba(255, 252, 248, 0.72);
    backdrop-filter: blur(14px) saturate(170%);
    -webkit-backdrop-filter: blur(14px) saturate(170%);
    color: var(--ft-muted);
    font-size: 10.5px;
    font-weight: 700;
    text-transform: uppercase;
    letter-spacing: 0.04em;
    text-align: left;
    padding: 7px 10px 7px 8px;
    border-bottom: 1px solid rgba(28, 22, 18, 0.08);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    user-select: none;
  }
  .mp-col-resizer {
    position: absolute;
    top: 0;
    right: 0;
    bottom: 0;
    width: 7px;
    cursor: col-resize;
    z-index: 3;
    touch-action: none;
  }
  .mp-col-resizer::after {
    content: "";
    position: absolute;
    top: 22%;
    bottom: 22%;
    right: 2px;
    width: 2px;
    border-radius: 9999px;
    background: rgba(28, 22, 18, 0.14);
    transition: background 0.14s ease, top 0.14s ease, bottom 0.14s ease;
  }
  .mp-col-resizer:hover::after,
  .mp-col-resizer.active::after {
    top: 8%;
    bottom: 8%;
    background: var(--ft-orange);
  }
  #mp-route-table tbody tr {
    border-bottom: 1px solid rgba(28, 22, 18, 0.06);
    transition: background 0.14s ease;
  }
  #mp-route-table tbody tr:hover {
    background: rgba(255, 255, 255, 0.56);
  }
  #mp-route-table tbody tr.selected {
    background: rgba(241, 106, 54, 0.13);
  }
  #mp-route-table td {
    padding: 4px 6px;
    vertical-align: middle;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .mp-seq-badge {
    display: inline-flex;
    align-items: center;
    justify-content: center;
    min-width: 22px;
    height: 22px;
    padding: 0 5px;
    border-radius: 6px;
    background: var(--ft-surface);
    color: var(--ft-ink);
    font-weight: 700;
    font-size: 11px;
    cursor: pointer;
  }
  #mp-route-table tbody tr.selected .mp-seq-badge {
    background: var(--ft-orange);
    color: #FFFFFF;
  }
  .mp-cell-select,
  .mp-cell-input {
    box-sizing: border-box;
    height: 26px;
    padding: 0 6px;
    border-radius: 6px;
    border: 1px solid transparent;
    background: transparent;
    color: var(--ft-ink);
    font-family: inherit;
    font-size: 11.5px;
    font-weight: 500;
    font-variant-numeric: tabular-nums;
    outline: none;
  }
  .mp-cell-select {
    width: 100%;
    min-width: 0;
    background: rgba(255, 255, 255, 0.62);
    border-color: rgba(28, 22, 18, 0.10);
    font-weight: 600;
    cursor: pointer;
  }
  .mp-cell-input {
    width: 100%;
    min-width: 0;
  }
  .mp-cell-input.sm {
    width: 100%;
    min-width: 0;
  }
  .mp-cell-input:hover,
  .mp-cell-select:hover {
    border-color: #D2C8B8;
    background: #FFFFFF;
  }
  .mp-cell-input:focus,
  .mp-cell-select:focus {
    border-color: var(--ft-orange);
    background: #FFFFFF;
  }
  .mp-cell-muted {
    color: #A8A29E;
    padding-left: 6px;
    font-size: 11px;
  }
  .mp-param-wrap {
    display: flex;
    align-items: center;
    gap: 4px;
    width: 100%;
    min-width: 0;
  }
  .mp-param-wrap .mp-cell-input {
    flex: 1;
    min-width: 34px;
  }
  .mp-param-unit {
    font-size: 10.5px;
    color: var(--ft-muted);
    font-weight: 600;
    flex-shrink: 0;
  }
  .mp-row-actions {
    display: inline-flex;
    align-items: center;
    gap: 3px;
  }
  .mp-act-btn {
    appearance: none;
    width: 24px;
    height: 24px;
    border-radius: 6px;
    border: 1px solid var(--ft-border);
    background: var(--ft-bg);
    color: var(--ft-ink);
    font-size: 11px;
    font-weight: 700;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    transition: all 0.12s ease;
  }
  .mp-act-btn:hover {
    background: var(--ft-orange-soft);
    border-color: rgba(232, 93, 42, 0.45);
    color: var(--ft-orange);
  }
  .mp-act-btn.del:hover {
    background: #FEE2E2;
    border-color: rgba(220, 38, 38, 0.45);
    color: #B91C1C;
  }
  .mp-empty-state {
    padding: 36px 20px;
    text-align: center;
    color: var(--ft-muted);
    font-size: 12.5px;
  }
  .mp-empty-state strong {
    color: var(--ft-orange);
  }

  /* Custom MapLibre Waypoint & Home Markers (FireTrace Tactical Pins) */
  .mp-marker {
    position: relative;
    display: flex;
    flex-direction: column;
    align-items: center;
    cursor: grab;
    user-select: none;
  }
  .mp-marker:active {
    cursor: grabbing;
  }
  .mp-pin {
    min-width: 26px;
    height: 26px;
    padding: 0 6px;
    border-radius: 9999px;
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border: 2px solid #FCF9F4;
    color: #FFFFFF;
    font-family: "Plus Jakarta Sans", sans-serif;
    font-size: 11px;
    font-weight: 700;
    display: flex;
    align-items: center;
    justify-content: center;
    box-shadow: 0 3px 10px rgba(28, 22, 18, 0.36);
    white-space: nowrap;
  }
  .mp-pin.home {
    background: #1C1917;
    border: 2px solid #F16A36;
    color: #FCF9F4;
  }
  .mp-pin.takeoff {
    background: #15803D;
  }
  .mp-pin.land {
    background: #B91C1C;
  }
  .mp-pin.loiter {
    background: #D97706;
  }
  .mp-pin-tag {
    margin-top: 2px;
    padding: 1px 5px;
    border-radius: 4px;
    background: rgba(252, 249, 244, 0.92);
    border: 1px solid rgba(28, 25, 23, 0.14);
    color: #1C1917;
    font-family: "Plus Jakarta Sans", sans-serif;
    font-size: 9.5px;
    font-weight: 700;
    white-space: nowrap;
    box-shadow: 0 1px 4px rgba(0, 0, 0, 0.16);
  }

  /* =========================================================================
     CINEMATIC START SCREEN ("Cloud Pass" Editorial Hero over Live 3D Globe)
     ========================================================================= */
  body.intro-active #center-mode-pill {
    opacity: 0;
    transform: translate3d(-50%, -18px, 0);
    pointer-events: none;
    will-change: transform, opacity;
  }
  body.intro-active #side-glass-dock {
    opacity: 0;
    transform: translate3d(-84px, -50%, 0);
    pointer-events: none;
    will-change: transform, opacity;
  }
  body.intro-active #side-glass-dock .dock-btn {
    opacity: 0;
    transform: scale(0.84);
  }
  body.app-entered #center-mode-pill {
    opacity: 1;
    transform: translate3d(-50%, 0, 0);
    transition:
      opacity 0.68s cubic-bezier(0.22, 1, 0.36, 1) 0.10s,
      transform 0.74s cubic-bezier(0.22, 1, 0.36, 1) 0.10s,
      left 0.56s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.app-entered #side-glass-dock {
    opacity: 1;
    transform: translate3d(0, -50%, 0);
    transition:
      opacity 0.66s cubic-bezier(0.22, 1, 0.36, 1) 0.14s,
      transform 0.74s cubic-bezier(0.22, 1, 0.36, 1) 0.14s,
      top 0.56s cubic-bezier(0.22, 1, 0.36, 1);
  }
  /* Smoothly slide left Liquid Glass dock off-screen in Mission mode; slides right back in Home */
  body.app-entered.mission-active #side-glass-dock {
    opacity: 0;
    transform: translate3d(-92px, -50%, 0);
    pointer-events: none;
    transition:
      opacity 0.58s cubic-bezier(0.22, 1, 0.36, 1),
      transform 0.68s cubic-bezier(0.22, 1, 0.36, 1);
  }
  body.mission-active #dock-popover,
  body.mission-active #wind-canvas,
  body.mission-active #sat-detail-card {
    display: none !important;
  }

  /* Base Map visual thumbnail selector inside Mission Right Sidebar */
  .mp-basemap-grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 8px;
  }
  .mp-bm-card {
    position: relative;
    appearance: none;
    border: 1.5px solid rgba(28, 22, 18, 0.09);
    background: rgba(255, 255, 255, 0.62);
    box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.90);
    border-radius: 13px;
    padding: 5px 5px 7px;
    display: flex;
    flex-direction: column;
    align-items: center;
    gap: 6px;
    cursor: pointer;
    font-family: inherit;
    text-align: center;
    min-width: 0;
    transition: border-color 0.16s ease, background 0.16s ease, box-shadow 0.16s ease, transform 0.16s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-bm-card:hover {
    border-color: rgba(232, 93, 42, 0.48);
    background: rgba(255, 248, 242, 0.88);
    transform: translateY(-1px);
  }
  .mp-bm-card.active {
    border-color: var(--ft-orange);
    background: rgba(255, 241, 232, 0.88);
    box-shadow: 0 4px 14px rgba(232, 93, 42, 0.18), inset 0 1px 0 rgba(255, 255, 255, 0.92);
  }
  .mp-bm-thumb {
    position: relative;
    width: 100%;
    aspect-ratio: 16 / 10;
    border-radius: 8px;
    overflow: hidden;
    background: #DDD6C9;
  }
  .mp-bm-thumb img {
    width: 100%;
    height: 100%;
    object-fit: cover;
    display: block;
    transition: transform 0.28s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-bm-card:hover .mp-bm-thumb img {
    transform: scale(1.05);
  }
  .mp-bm-check {
    position: absolute;
    top: 5px;
    right: 5px;
    width: 20px;
    height: 20px;
    border-radius: 50%;
    background: linear-gradient(180deg, var(--ft-orange-hi) 0%, var(--ft-orange-lo) 100%);
    border: 1.5px solid #FFFFFF;
    box-shadow: 0 2px 8px rgba(232, 93, 42, 0.45);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    opacity: 0;
    transform: scale(0.55);
    pointer-events: none;
    transition: opacity 0.16s ease, transform 0.2s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .mp-bm-check svg {
    width: 11px;
    height: 11px;
    stroke: #FFFFFF;
    fill: none;
    stroke-width: 2.8;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  .mp-bm-card.active .mp-bm-check {
    opacity: 1;
    transform: scale(1);
  }
  .mp-bm-label {
    font-size: 11.5px;
    font-weight: 600;
    color: var(--ft-ink);
    line-height: 1.2;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
    max-width: 100%;
  }
  .mp-bm-card.active .mp-bm-label {
    color: var(--ft-orange-lo);
    font-weight: 700;
  }
  body.app-entered #side-glass-dock .dock-btn {
    opacity: 1;
    transform: scale(1);
    transition:
      opacity 0.36s cubic-bezier(0.22, 1, 0.36, 1),
      transform 0.42s cubic-bezier(0.22, 1, 0.36, 1),
      background 0.18s ease,
      color 0.18s ease,
      box-shadow 0.18s ease,
      border-color 0.18s ease;
  }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(1) { transition-delay: 0.24s, 0.24s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(2) { transition-delay: 0.30s, 0.30s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(3) { transition-delay: 0.36s, 0.36s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:nth-of-type(4) { transition-delay: 0.42s, 0.42s, 0s, 0s, 0s, 0s; }
  body.app-entered #side-glass-dock .dock-btn:not(.locked):hover {
    transition-delay: 0s !important;
    transform: scale(1.05);
  }

  /* =========================================================================
     HOME 3D SIMULATION CONTROL BAR (Start / Stop / End — iPhone Liquid Glass)
     ========================================================================= */
  #sim-control-bar {
    display: none;
    position: fixed;
    left: 50%;
    bottom: 24px;
    transform: translateX(-50%);
    z-index: 9996;
    min-width: 390px;
    padding: 10px 14px 11px;
    border-radius: 22px;
    background: linear-gradient(
      145deg,
      rgba(255, 255, 255, 0.56) 0%,
      rgba(255, 252, 248, 0.34) 55%,
      rgba(255, 255, 255, 0.46) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.72);
    backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    -webkit-backdrop-filter: blur(18px) saturate(210%) brightness(1.08);
    box-shadow:
      0 18px 44px rgba(15, 12, 10, 0.24),
      0 4px 12px rgba(15, 12, 10, 0.10),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.92),
      inset 1px 0 1px rgba(255, 255, 255, 0.52),
      inset 0 -1.5px 2px rgba(255, 255, 255, 0.24);
    color: #181412;
    user-select: none;
    flex-direction: column;
    gap: 8px;
  }
  body.app-entered:not(.mission-active) #sim-control-bar.visible {
    display: flex;
    animation: simBarRise 0.34s cubic-bezier(0.22, 1, 0.36, 1);
  }
  @keyframes simBarRise {
    from { opacity: 0; transform: translate(-50%, 16px); }
    to   { opacity: 1; transform: translate(-50%, 0); }
  }
  .sim-telem-strip {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    font-size: 11px;
    font-weight: 600;
    font-variant-numeric: tabular-nums;
    color: #3F3A35;
  }
  .sim-telem-group {
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .sim-telem-accent {
    color: var(--ft-orange-lo);
    font-weight: 700;
  }
  .sim-src-badge {
    padding: 1px 7px;
    border-radius: 9999px;
    background: rgba(255, 255, 255, 0.64);
    border: 1px solid rgba(28, 22, 18, 0.08);
    font-size: 9.5px;
    font-weight: 700;
    letter-spacing: 0.03em;
    color: #57534E;
  }
  .sim-prog-track {
    width: 100%;
    height: 4px;
    border-radius: 9999px;
    background: rgba(28, 22, 18, 0.12);
    overflow: hidden;
  }
  #sim-prog-fill {
    width: 0%;
    height: 100%;
    border-radius: 9999px;
    background: linear-gradient(90deg, #F16A36 0%, #FFB06E 100%);
    transition: width 0.12s linear;
  }
  .sim-btn-row {
    display: flex;
    align-items: center;
    justify-content: center;
    gap: 8px;
  }
  .sim-btn {
    appearance: none;
    height: 36px;
    padding: 0 16px;
    border-radius: 9999px;
    border: 1px solid rgba(255, 255, 255, 0.80);
    background: rgba(255, 255, 255, 0.66);
    color: #1C1917;
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 600;
    display: inline-flex;
    align-items: center;
    justify-content: center;
    gap: 6px;
    cursor: pointer;
    box-shadow: 0 2px 8px rgba(24, 18, 12, 0.10), inset 0 1px 0 rgba(255, 255, 255, 0.90);
    transition: transform 0.15s cubic-bezier(0.22, 1, 0.36, 1), background 0.15s ease, box-shadow 0.15s ease, opacity 0.15s ease;
  }
  .sim-btn:hover:not(:disabled) {
    transform: translateY(-1px) scale(1.03);
    background: rgba(255, 255, 255, 0.88);
  }
  .sim-btn:disabled {
    opacity: 0.45;
    cursor: not-allowed;
    transform: none;
  }
  .sim-btn svg {
    width: 13px;
    height: 13px;
    fill: currentColor;
    flex-shrink: 0;
  }
  .sim-btn-start {
    background: linear-gradient(180deg, #F16A36 0%, #DF521E 100%);
    border-color: rgba(255, 255, 255, 0.32);
    color: #FFFFFF;
    min-width: 96px;
    box-shadow: 0 4px 14px rgba(232, 93, 42, 0.40), inset 0 1px 0 rgba(255, 255, 255, 0.32);
  }
  .sim-btn-start:hover:not(:disabled) {
    background: linear-gradient(180deg, #F57542 0%, #E65924 100%);
    box-shadow: 0 6px 18px rgba(232, 93, 42, 0.50);
  }
  .sim-btn-end {
    background: rgba(255, 240, 236, 0.78);
    border-color: rgba(220, 38, 38, 0.28);
    color: #B91C1C;
  }
  .sim-btn-end:hover:not(:disabled) {
    background: rgba(254, 226, 226, 0.95);
  }
  .sim-btn-speed {
    min-width: 44px;
    padding: 0 11px;
    font-size: 11.5px;
    font-weight: 700;
    color: var(--ft-orange-lo);
  }

  /* Minimal Tactical EO/IR 3D Drone Camera (FPV) HUD Overlay */
  #fpv-hud-overlay {
    display: none;
    position: fixed;
    inset: 0;
    z-index: 9992;
    pointer-events: none;
    user-select: none;
  }
  #fpv-hud-overlay.visible {
    display: block;
  }
  .fpv-corner {
    position: absolute;
    width: 24px;
    height: 24px;
    border-color: rgba(255, 246, 235, 0.65);
    border-style: solid;
  }
  .fpv-c-tl { top: 22px; left: 92px; border-width: 2px 0 0 2px; }
  .fpv-c-tr { top: 22px; right: 24px; border-width: 2px 2px 0 0; }
  .fpv-c-bl { bottom: 24px; left: 92px; border-width: 0 0 2px 2px; }
  .fpv-c-br { bottom: 24px; right: 24px; border-width: 0 2px 2px 0; }
  .fpv-reticle {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 240px;
    height: 160px;
    transform: translate(-50%, -50%);
    opacity: 0.86;
    overflow: visible;
  }
  .fpv-center-dot {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 14px;
    height: 14px;
    transform: translate(-50%, -50%);
    border: 1.5px solid rgba(241, 106, 54, 0.95);
    border-radius: 50%;
    box-shadow: 0 0 8px rgba(241, 106, 54, 0.55);
  }
  .fpv-center-dot::after {
    content: "";
    position: absolute;
    left: 50%;
    top: 50%;
    width: 3px;
    height: 3px;
    border-radius: 50%;
    background: #FFFFFF;
    transform: translate(-50%, -50%);
  }
  #fpv-horizon-bar {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 190px;
    height: 2px;
    transform: translate(-50%, -50%);
    transform-origin: center center;
    transition: transform 0.06s linear;
  }
  #fpv-horizon-bar::before,
  #fpv-horizon-bar::after {
    content: "";
    position: absolute;
    top: 0;
    width: 66px;
    height: 2px;
    background: rgba(255, 246, 235, 0.82);
    box-shadow: 0 0 6px rgba(0, 0, 0, 0.55);
  }
  #fpv-horizon-bar::before { left: 0; }
  #fpv-horizon-bar::after { right: 0; }
  .fpv-pitch-tick {
    position: absolute;
    left: 50%;
    width: 44px;
    height: 1px;
    transform: translateX(-50%);
    background: rgba(255, 246, 235, 0.42);
  }
  .fpv-pitch-tick.t-up { top: -24px; }
  .fpv-pitch-tick.t-dn { top: 24px; }
  .fpv-hint-pill {
    position: absolute;
    right: 36px;
    bottom: 36px;
    padding: 6px 11px;
    border-radius: 10px;
    background: rgba(18, 16, 15, 0.54);
    border: 1px solid rgba(255, 246, 235, 0.18);
    backdrop-filter: blur(10px);
    color: rgba(246, 240, 230, 0.78);
    font-size: 10.5px;
    font-weight: 500;
  }
  .fpv-top-badge {
    position: absolute;
    top: 24px;
    right: 36px;
    display: flex;
    align-items: center;
    gap: 8px;
    padding: 6px 12px;
    border-radius: 9999px;
    background: rgba(20, 18, 16, 0.64);
    border: 1px solid rgba(255, 246, 235, 0.22);
    backdrop-filter: blur(12px);
    color: #FCF8F2;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.08em;
    pointer-events: auto;
  }
  .fpv-live-dot {
    width: 7px;
    height: 7px;
    border-radius: 50%;
    background: #F16A36;
    box-shadow: 0 0 10px #F16A36;
  }
  #fpv-exit-btn {
    appearance: none;
    border: 1px solid rgba(255, 255, 255, 0.25);
    background: rgba(255, 255, 255, 0.14);
    color: #FFFFFF;
    border-radius: 9999px;
    padding: 2px 8px;
    font-family: inherit;
    font-size: 10.5px;
    font-weight: 600;
    cursor: pointer;
  }
  #fpv-exit-btn:hover {
    background: #E85D2A;
    border-color: #E85D2A;
  }
  .fpv-telemetry-card {
    position: absolute;
    left: 104px;
    bottom: 36px;
    padding: 10px 13px;
    border-radius: 14px;
    background: rgba(18, 16, 15, 0.62);
    border: 1px solid rgba(255, 246, 235, 0.20);
    backdrop-filter: blur(12px);
    color: #FCF8F2;
    font-family: Consolas, "Plus Jakarta Sans", monospace;
    font-size: 11px;
    line-height: 1.55;
    font-variant-numeric: tabular-nums;
  }
  .fpv-telemetry-card span.k {
    color: rgba(246, 240, 230, 0.62);
    margin-right: 4px;
  }
  .fpv-telemetry-card span.o {
    color: #FF8B54;
    font-weight: 700;
  }

  #intro-overlay {
    position: fixed;
    inset: 0;
    z-index: 10020;
    pointer-events: none;
    display: flex;
    flex-direction: column;
    justify-content: flex-end;
    align-items: flex-start;
    padding: clamp(32px, 5vw, 60px);
    background: linear-gradient(
      72deg,
      rgba(16, 18, 26, 0.54) 0%,
      rgba(16, 18, 26, 0.18) 34%,
      rgba(16, 18, 26, 0.0) 60%
    );
    will-change: opacity;
    transition: opacity 0.38s cubic-bezier(0.22, 1, 0.36, 1);
    user-select: none;
  }
  #intro-overlay.leaving {
    opacity: 0;
    pointer-events: none !important;
  }
  #intro-overlay.leaving .intro-hero {
    transform: translate3d(0, 14px, 0);
    opacity: 0;
  }
  #intro-overlay.hidden {
    display: none;
  }
  .intro-hero {
    width: min(390px, 86vw);
    will-change: transform, opacity;
    transition: transform 0.36s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.32s ease;
  }
  .intro-eyebrow {
    display: block;
    margin-bottom: 12px;
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.18em;
    text-transform: uppercase;
    color: rgba(251, 246, 238, 0.78);
    animation: introRise 0.65s cubic-bezier(0.22, 1, 0.36, 1) 0.05s both;
  }
  .intro-title {
    margin: 0;
    font-size: clamp(38px, 4.3vw, 52px);
    font-weight: 700;
    line-height: 1.02;
    letter-spacing: -0.04em;
    color: #FBF6EE;
    text-shadow: 0 8px 28px rgba(10, 12, 18, 0.42);
    animation: introRise 0.72s cubic-bezier(0.22, 1, 0.36, 1) 0.12s both;
  }
  .intro-title .intro-dot {
    color: #F16A36;
    text-shadow: 0 0 20px rgba(241, 106, 54, 0.55);
  }
  .intro-sub {
    margin: 16px 0 24px;
    width: 100%;
    font-size: 14px;
    font-weight: 400;
    line-height: 1.55;
    letter-spacing: -0.005em;
    color: rgba(246, 240, 230, 0.80);
    text-shadow: 0 2px 12px rgba(10, 12, 18, 0.42);
    animation: introRise 0.72s cubic-bezier(0.22, 1, 0.36, 1) 0.20s both;
  }
  #btn-start-simulate {
    pointer-events: auto;
    appearance: none;
    height: 46px;
    padding: 0 22px 0 8px;
    border-radius: 9999px;
    background: linear-gradient(
      135deg,
      rgba(255, 255, 255, 0.26) 0%,
      rgba(255, 255, 255, 0.09) 55%,
      rgba(255, 255, 255, 0.18) 100%
    );
    border: 1px solid rgba(255, 255, 255, 0.42);
    backdrop-filter: blur(14px) saturate(210%) brightness(1.06);
    -webkit-backdrop-filter: blur(14px) saturate(210%) brightness(1.06);
    box-shadow:
      0 12px 30px rgba(8, 10, 16, 0.34),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.68),
      inset 1px 0 1px rgba(255, 255, 255, 0.32);
    color: #FCF8F2;
    font-family: "Plus Jakarta Sans", -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    font-size: 14px;
    font-weight: 600;
    letter-spacing: -0.01em;
    display: inline-flex;
    align-items: center;
    gap: 11px;
    cursor: pointer;
    animation: introRise 0.85s cubic-bezier(0.22, 1, 0.36, 1) 0.36s both;
    transition: transform 0.22s cubic-bezier(0.22, 1, 0.36, 1), background 0.22s ease, border-color 0.22s ease, box-shadow 0.22s ease;
  }
  #btn-start-simulate:hover {
    transform: translateY(-2px) scale(1.03);
    background: linear-gradient(
      135deg,
      rgba(255, 255, 255, 0.36) 0%,
      rgba(255, 255, 255, 0.16) 55%,
      rgba(255, 255, 255, 0.26) 100%
    );
    border-color: rgba(241, 106, 54, 0.72);
    box-shadow:
      0 14px 34px rgba(232, 93, 42, 0.30),
      inset 0 1.5px 1px rgba(255, 255, 255, 0.84);
  }
  #btn-start-simulate:active {
    transform: scale(0.98);
  }
  .intro-play-badge {
    width: 30px;
    height: 30px;
    border-radius: 50%;
    background: linear-gradient(180deg, #F16A36 0%, #D94F1C 100%);
    box-shadow: 0 3px 12px rgba(232, 93, 42, 0.55), inset 0 1px 0 rgba(255, 255, 255, 0.32);
    display: inline-flex;
    align-items: center;
    justify-content: center;
    flex-shrink: 0;
    transition: transform 0.22s cubic-bezier(0.22, 1, 0.36, 1);
  }
  #btn-start-simulate:hover .intro-play-badge {
    transform: scale(1.08);
  }
  .intro-play-badge svg {
    width: 11px;
    height: 11px;
    fill: #FFFFFF;
    margin-left: 1.5px;
    transition: transform 0.22s ease;
  }
  #btn-start-simulate:hover .intro-play-badge svg {
    transform: translateX(1px);
  }
  .intro-drag-hint {
    margin-top: 16px;
    font-size: 11px;
    font-weight: 500;
    letter-spacing: 0.04em;
    color: rgba(246, 240, 230, 0.48);
    animation: introRise 0.85s cubic-bezier(0.22, 1, 0.36, 1) 0.46s both;
  }
  @keyframes introRise {
    from {
      opacity: 0;
      transform: translateY(18px);
    }
    to {
      opacity: 1;
      transform: translateY(0);
    }
  }
</style>
"""

    ui_markup_and_script = f"""
<canvas id="starfield"></canvas>
<canvas id="wind-canvas"></canvas>

<!-- Cinematic Start Screen Overlay (Earth stays 100% interactive behind it) -->
<section id="intro-overlay" aria-label="Welcome">
  <div class="intro-hero">
    <div class="intro-eyebrow">
      <span>INS / GNSS Navigation Simulator</span>
    </div>
    <h1 class="intro-title">Anti Jam-Spoof<br>Studio<span class="intro-dot">.</span></h1>
    <p class="intro-sub">Resilient inertial &amp; satellite navigation, engineered for contested skies across the globe.</p>
    <button id="btn-start-simulate" type="button">
      <span class="intro-play-badge" aria-hidden="true">
        <svg viewBox="0 0 12 12"><polygon points="2.5,1.5 10.5,6 2.5,10.5"/></svg>
      </span>
      <span>Simulate</span>
    </button>
  </div>
</section>

<nav id="center-mode-pill" data-active="3d" role="tablist" aria-label="Workspace Mode">
  <button id="tab-3d" class="pill-tab active" type="button" role="tab" aria-selected="true" data-mode="3d">
    <span>Home</span>
  </button>
  <button id="tab-mission" class="pill-tab" type="button" role="tab" aria-selected="false" data-mode="mission">
    <span>Mission</span>
  </button>
</nav>
<div id="sat-detail-card"></div>

<!-- Left-edge Liquid Glass Dock: Map, Satellite, Wind, Camera -->
<aside id="side-glass-dock" aria-label="Layer Controls">
  <div id="side-dock-glass" aria-hidden="true"></div>
  <svg id="side-dock-rim" viewBox="0 0 76 336" fill="none" aria-hidden="true">
    <path d="M 0.5 0 C 0.5 20 16 34 38 34 A 37.5 37.5 0 0 1 75.5 72 L 75.5 264 A 37.5 37.5 0 0 1 38 302 C 16 302 0.5 316 0.5 336" stroke="rgba(255, 255, 255, 0.85)" stroke-width="1.25" />
  </svg>
  <button class="dock-btn" type="button" data-panel="map" data-label="Map" aria-label="Map">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <polygon points="3 6 9 3 15 6 21 3 21 18 15 21 9 18 3 21 3 6"/>
      <line x1="9" y1="3" x2="9" y2="18"/>
      <line x1="15" y1="6" x2="15" y2="21"/>
    </svg>
  </button>
  <button class="dock-btn" type="button" data-panel="satellite" data-label="Satellite" aria-label="Satellite">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <circle cx="12" cy="12" r="2"/>
      <path d="M12 14v7"/>
      <path d="M8.5 8.5a5 5 0 0 0 0 7"/>
      <path d="M15.5 8.5a5 5 0 0 1 0 7"/>
      <path d="M5.6 5.6a9 9 0 0 0 0 12.8"/>
      <path d="M18.4 5.6a9 9 0 0 1 0 12.8"/>
    </svg>
  </button>
  <button class="dock-btn" type="button" data-panel="wind" data-label="Wind" aria-label="Wind">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <path d="M17.7 7.7A2.5 2.5 0 1 1 19.5 12H3"/>
      <path d="M9.6 4.6A2 2 0 1 1 11 8H3"/>
      <path d="M12.6 19.4A2 2 0 1 0 14 16H3"/>
    </svg>
  </button>
  <button id="dock-btn-camera" class="dock-btn locked" type="button" data-label="Camera (Start Mission First)" aria-label="Drone 3D Camera" aria-disabled="true">
    <svg class="icon-cam-on" viewBox="0 0 24 24" aria-hidden="true">
      <path d="M15 8a2 2 0 0 0-2-2H5a2 2 0 0 0-2 2v8a2 2 0 0 0 2 2h8a2 2 0 0 0 2-2v-2.2l5 2.7V5.5l-5 2.7Z"/>
    </svg>
    <svg class="icon-cam-off" viewBox="0 0 24 24" aria-hidden="true">
      <path d="M10.6 6H13a2 2 0 0 1 2 2v2.2l5-2.7v9l-2.6-1.4"/>
      <path d="M15 16a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h.8"/>
      <line x1="2.5" y1="2.5" x2="21.5" y2="21.5"/>
    </svg>
  </button>
</aside>

<!-- Home 3D Simulation Control Bar (Start / Stop / End) -->
<div id="sim-control-bar" role="region" aria-label="Drone Simulation Controls">
  <div class="sim-telem-strip">
    <div class="sim-telem-group">
      <span class="sim-telem-accent" id="sim-stat-spd">0.0 m/s</span>
      <span>·</span>
      <span id="sim-stat-alt">0 m AGL</span>
      <span>·</span>
      <span id="sim-stat-asl">0 m ASL</span>
    </div>
    <div class="sim-telem-group">
      <span class="sim-src-badge" id="sim-stat-src">KINEMATIC</span>
      <span id="sim-stat-time">00:00 / 00:00</span>
    </div>
  </div>
  <div class="sim-prog-track"><div id="sim-prog-fill"></div></div>
  <div class="sim-btn-row">
    <button id="sim-btn-start" class="sim-btn sim-btn-start" type="button">
      <svg viewBox="0 0 12 12"><polygon points="2.5,1.5 10.5,6 2.5,10.5"/></svg>
      <span>Start</span>
    </button>
    <button id="sim-btn-stop" class="sim-btn" type="button" disabled>
      <svg viewBox="0 0 12 12"><rect x="2" y="2" width="3" height="8" rx="0.6"/><rect x="7" y="2" width="3" height="8" rx="0.6"/></svg>
      <span>Stop</span>
    </button>
    <button id="sim-btn-end" class="sim-btn sim-btn-end" type="button" disabled>
      <svg viewBox="0 0 12 12"><rect x="2.2" y="2.2" width="7.6" height="7.6" rx="1.2"/></svg>
      <span>End</span>
    </button>
    <button id="sim-btn-speed" class="sim-btn sim-btn-speed" type="button" title="Simulation Speed (1x / 2x / 5x)">1x</button>
  </div>
</div>

<!-- Minimal Tactical 3D Drone Camera (FPV) HUD -->
<div id="fpv-hud-overlay" aria-live="polite">
  <div class="fpv-corner fpv-c-tl"></div>
  <div class="fpv-corner fpv-c-tr"></div>
  <div class="fpv-corner fpv-c-bl"></div>
  <div class="fpv-corner fpv-c-br"></div>
  <div class="fpv-reticle">
    <div id="fpv-horizon-bar">
      <div class="fpv-pitch-tick t-up"></div>
      <div class="fpv-pitch-tick t-dn"></div>
    </div>
    <div class="fpv-center-dot"></div>
  </div>
  <div class="fpv-top-badge">
    <span class="fpv-live-dot"></span>
    <span id="fpv-cam-label">ONBOARD DRONE CAM · FOV 60° · TILT -8°</span>
    <button id="fpv-exit-btn" type="button">Chase View</button>
  </div>
  <div class="fpv-hint-pill">Scroll: Gimbal Tilt · Drag: Look Around</div>
  <div class="fpv-telemetry-card">
    <div><span class="k">HDG</span><span class="o" id="fpv-hdg">000°</span> &nbsp; <span class="k">SPD</span><span class="o" id="fpv-spd">0.0 m/s</span></div>
    <div><span class="k">ALT AGL</span><span id="fpv-agl">0.0 m</span> &nbsp; <span class="k">MSL</span><span id="fpv-msl">0.0 m</span></div>
    <div><span class="k">TERRAIN</span><span id="fpv-terr">0.0 m</span> &nbsp; <span class="k">ATT</span><span id="fpv-att">R 0.0° · P 0.0°</span></div>
    <div><span class="k">WGS84</span><span id="fpv-coord">0.000000, 0.000000</span></div>
  </div>
</div>

<!-- Frosted Popover Panel -->
<div id="dock-popover" role="dialog" aria-label="Settings Panel">
  <!-- 1. MAP PANEL -->
  <div class="pop-section" id="panel-map">
    <div id="map-opts-home">
      <div class="pop-row">
        <div class="pop-title">Map Theme</div>
        <div class="pop-sub">Choose Navigation 3D map appearance</div>
        <div class="chip-group">
          <button class="chip-btn active" type="button" data-theme="dark">Dark 3D</button>
          <button class="chip-btn" type="button" data-theme="light">Light 3D</button>
        </div>
      </div>
      <div class="pop-row pop-row-flex">
        <div>
          <div class="pop-title">GeoColor Earth</div>
          <div class="pop-sub">True-color Earth imagery at orbital zoom</div>
        </div>
        <button id="sw-geocolor" class="ios-switch on" type="button" aria-label="Toggle GeoColor Earth"></button>
      </div>
      <div class="pop-row">
        <div class="pop-title">Google Places 3D Labels</div>
        <div class="pop-sub" id="pop-gkey-status">Using local OSM tiles (optional Google API key for full business &amp; house POIs)</div>
        <div style="display:flex;gap:6px;margin-top:6px;">
          <input id="inp-google-key" type="password" placeholder="Paste Google Maps API Key..." autocomplete="off" style="flex:1;min-width:0;height:30px;padding:0 9px;border-radius:9px;border:1px solid rgba(28,22,18,0.14);background:rgba(255,255,255,0.72);color:#1C1917;font-family:inherit;font-size:11px;outline:none;" />
          <button id="btn-save-gkey" class="chip-btn active" type="button" style="height:30px;padding:0 11px;font-size:11px;">Save</button>
        </div>
      </div>
    </div>
    <div id="map-opts-mission" style="display:none">
      <div class="pop-row">
        <div class="pop-title">Mission 2D Map</div>
        <div class="pop-sub" id="pop-mission-map-sub">Tactical Sand — golden relief &amp; slate-blue ocean</div>
        <div class="chip-group">
          <button class="chip-btn active" type="button" data-mission-map="tactical_sand">Tactical Sand</button>
          <button class="chip-btn" type="button" data-mission-map="google_terrain">Topography</button>
          <button class="chip-btn" type="button" data-mission-map="google_hybrid">Satellite</button>
        </div>
      </div>
    </div>
  </div>

  <!-- 2. SATELLITE PANEL -->
  <div class="pop-section" id="panel-satellite">
    <div class="pop-row pop-row-flex">
      <div>
        <div class="pop-title">Live GNSS Satellites</div>
        <div class="pop-sub" id="pop-gnss-sub">126 active GNSS satellites in real time</div>
      </div>
      <button id="sw-gnss" class="ios-switch on" type="button" aria-label="Toggle Live GNSS Satellites"></button>
    </div>
    <div class="pop-row">
      <div class="pop-title">Constellation</div>
      <div class="pop-sub">Filter GNSS satellite constellations</div>
      <div class="chip-group">
        <button class="chip-btn active" type="button" data-gnss-const="ALL">All</button>
        <button class="chip-btn" type="button" data-gnss-const="GPS"><span class="chip-dot" style="background:#22d3ee"></span>GPS</button>
        <button class="chip-btn" type="button" data-gnss-const="GLONASS"><span class="chip-dot" style="background:#34d399"></span>GLO</button>
        <button class="chip-btn" type="button" data-gnss-const="Galileo"><span class="chip-dot" style="background:#a78bfa"></span>GAL</button>
        <button class="chip-btn" type="button" data-gnss-const="BeiDou"><span class="chip-dot" style="background:#fbbf24"></span>BDS</button>
      </div>
    </div>
    <div class="pop-row">
      <div class="pop-title">Orbit Track</div>
      <div class="pop-sub">Ground track projection mode</div>
      <div class="chip-group">
        <button class="chip-btn active" type="button" data-track-mode="arc">Arc</button>
        <button class="chip-btn" type="button" data-track-mode="full">Full 12h</button>
        <button class="chip-btn" type="button" data-track-mode="off">Off</button>
      </div>
    </div>
  </div>

  <!-- 3. WIND PANEL -->
  <div class="pop-section" id="panel-wind">
    <div class="pop-row pop-row-flex">
      <div>
        <div class="pop-title">Live Wind</div>
        <div class="pop-sub">Open-Meteo global wind streamlines</div>
      </div>
      <button id="sw-wind" class="ios-switch on" type="button" aria-label="Toggle Live Wind"></button>
    </div>
    <div class="pop-row">
      <div class="pop-title">Map Center Wind Data</div>
      <div class="pop-sub" id="pop-wind-sub">Real-time wind speed &amp; direction</div>
      <div class="wind-metric-grid">
        <div class="wind-metric-box">
          <div class="wind-metric-val" id="pop-wind-spd">-- m/s</div>
          <div class="wind-metric-lbl" id="pop-wind-kmh">-- km/h</div>
        </div>
        <div class="wind-metric-box">
          <div class="wind-metric-val" id="pop-wind-dir">--°</div>
          <div class="wind-metric-lbl" id="pop-wind-gust">Gust -- m/s</div>
        </div>
      </div>
    </div>
  </div>
</div>

<!-- iPhone Liquid Glass "Panel" Switcher (bottom-right of Mission 2D map viewport) -->
<div id="mp-panel-wrap">
  <div id="mp-panel-menu" role="menu" aria-label="Mission Panels">
    <div class="mp-pm-head">Panel</div>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="basemap">
      <div class="mp-pm-label">Base Map</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="global">
      <div class="mp-pm-label">Global Parameters</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="home">
      <div class="mp-pm-label">Home Location</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="command">
      <div class="mp-pm-label">Command</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
    <button class="mp-pm-item" type="button" role="menuitemcheckbox" aria-checked="false" data-mp-panel-toggle="table">
      <div class="mp-pm-label">Route Table</div>
      <span class="mp-pm-check" aria-hidden="true">
        <svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg>
      </span>
    </button>
  </div>
  <button id="mp-panel-btn" type="button" aria-haspopup="true" aria-expanded="false">
    <svg viewBox="0 0 24 24" aria-hidden="true">
      <rect x="3" y="4" width="18" height="16" rx="3"/>
      <line x1="15" y1="4" x2="15" y2="20"/>
      <line x1="3" y1="14" x2="15" y2="14"/>
    </svg>
    <span>Panel</span>
    <span id="mp-panel-badge">0</span>
  </button>
</div>

<!-- Drag-to-resize split handles (double-click to reset) -->
<div id="mp-resize-sidebar" title="Drag to resize sidebar (double-click to reset)"></div>
<div id="mp-resize-table" title="Drag to resize route table (double-click to reset)"></div>

<!-- Mission Mode Right Sidebar (FireTrace Light Inspector) -->
<aside id="mission-sidebar" aria-label="Mission Parameters">
  <div class="mp-side-header">
    <div class="mp-side-brand">
      <span class="mp-brand-dot"></span>
      <span class="mp-side-title">Mission Plan</span>
    </div>
    <span class="mp-count-pill" id="mp-side-wp-pill">0 WP</span>
  </div>

  <div class="mp-side-scroll" id="mp-right-cards">
    <!-- Base Map (Visual Real Map Thumbnails) -->
    <section class="mp-card" id="mp-card-basemap" data-mp-card="basemap">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Base Map</span>
        </span>
      </div>
      <div class="mp-basemap-grid">
        <button class="mp-bm-card active" type="button" data-mission-map="tactical_sand">
          <div class="mp-bm-thumb">
            <img src="./assets/thumbs/tactical_sand.jpg" alt="Tactical Sand preview" loading="lazy">
            <span class="mp-bm-check" aria-hidden="true"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span>
          </div>
          <span class="mp-bm-label">Tactical Sand</span>
        </button>
        <button class="mp-bm-card" type="button" data-mission-map="google_terrain">
          <div class="mp-bm-thumb">
            <img src="./assets/thumbs/topography.jpg" alt="Topography preview" loading="lazy">
            <span class="mp-bm-check" aria-hidden="true"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span>
          </div>
          <span class="mp-bm-label">Topography</span>
        </button>
        <button class="mp-bm-card" type="button" data-mission-map="google_hybrid">
          <div class="mp-bm-thumb">
            <img src="./assets/thumbs/satellite.jpg" alt="Satellite preview" loading="lazy">
            <span class="mp-bm-check" aria-hidden="true"><svg viewBox="0 0 24 24"><polyline points="20 6 9 17 4 12"/></svg></span>
          </div>
          <span class="mp-bm-label">Satellite</span>
        </button>
      </div>
    </section>

    <!-- Global Parameters -->
    <section class="mp-card" id="mp-card-global" data-mp-card="global">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Global Parameters</span>
        </span>
      </div>
      <div class="mp-field-grid">
        <div class="mp-field">
          <label for="mp-default-alt">Default Alt (m)</label>
          <input id="mp-default-alt" class="mp-input" type="number" step="5" min="0" value="100">
        </div>
        <div class="mp-field">
          <label for="mp-cruise-speed">Cruise Speed (m/s)</label>
          <input id="mp-cruise-speed" class="mp-input" type="number" step="1" min="1" value="15">
        </div>
        <div class="mp-field">
          <label for="mp-wp-radius">WP Radius (m)</label>
          <input id="mp-wp-radius" class="mp-input" type="number" step="5" min="1" value="30">
        </div>
        <div class="mp-field">
          <label for="mp-loiter-radius">Loiter Radius (m)</label>
          <input id="mp-loiter-radius" class="mp-input" type="number" step="5" min="5" value="45">
        </div>
        <div class="mp-field full">
          <label>Altitude Frame</label>
          <div class="mp-seg-toggle" id="mp-frame-toggle">
            <button class="mp-seg-btn active" type="button" data-mp-frame="Relative">Relative</button>
            <button class="mp-seg-btn" type="button" data-mp-frame="Absolute">Absolute</button>
          </div>
        </div>
      </div>
    </section>

    <!-- Home Location -->
    <section class="mp-card" id="mp-card-home" data-mp-card="home">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Home Location (H)</span>
        </span>
        <button id="mp-btn-set-home" class="mp-mini-btn" type="button">Set Home</button>
      </div>
      <div class="mp-home-coords">
        <div class="mp-home-stat"><span>Latitude</span><strong id="mp-home-lat">Not set</strong></div>
        <div class="mp-home-stat"><span>Longitude</span><strong id="mp-home-lon">Not set</strong></div>
      </div>
    </section>

    <!-- Map Click Command -->
    <section class="mp-card" id="mp-card-command" data-mp-card="command">
      <div class="mp-card-head" title="Drag to reorder card">
        <span class="mp-card-title-wrap">
          <svg class="mp-drag-grip" viewBox="0 0 12 12" fill="currentColor" aria-hidden="true"><circle cx="3.5" cy="2.5" r="1"/><circle cx="8.5" cy="2.5" r="1"/><circle cx="3.5" cy="6" r="1"/><circle cx="8.5" cy="6" r="1"/><circle cx="3.5" cy="9.5" r="1"/><circle cx="8.5" cy="9.5" r="1"/></svg>
          <span class="mp-card-title">Map Click Command</span>
        </span>
      </div>
      <div class="mp-cmd-grid" id="mp-cmd-palette">
        <button class="mp-cmd-chip active" type="button" data-draw-cmd="WAYPOINT">WAYPOINT</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="TAKEOFF">TAKEOFF</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="LOITER_TURNS">LOITER_TURNS</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="LOITER_TIME">LOITER_TIME</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="DELAY">DELAY</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="RETURN_TO_LAUNCH">RTL</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="LAND">LAND</button>
        <button class="mp-cmd-chip" type="button" data-draw-cmd="CONDITION_YAW">COND_YAW</button>
      </div>
      <div class="mp-hint" id="mp-draw-hint">Click the 2D map to add <strong>WAYPOINT</strong>. Drag pins to reposition.</div>
    </section>

    <div id="mp-status-toast"></div>
  </div>

  <!-- Action Buttons -->
  <div class="mp-side-footer">
    <input id="mp-file-input" type="file" accept=".ulg,.waypoints,.txt" style="display:none">
    <div class="mp-action-row">
      <button id="mp-btn-upload" class="mp-btn mp-btn-secondary" type="button">
        <svg viewBox="0 0 24 24"><path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/><polyline points="17 8 12 3 7 8"/><line x1="12" y1="3" x2="12" y2="15"/></svg>
        <span>Upload (.ulg / .waypoints)</span>
      </button>
      <button id="mp-btn-clear" class="mp-btn mp-btn-danger" type="button" title="Clear all waypoints">Clear</button>
    </div>
    <button id="mp-btn-save-3d" class="mp-btn mp-btn-primary" type="button">
      <svg viewBox="0 0 24 24"><path d="M12 2.75 4.25 7.2v9.6L12 21.25l7.75-4.45V7.2L12 2.75Z"/><path d="M4.25 7.2 12 11.65 19.75 7.2"/><path d="M12 11.65v9.6"/></svg>
      <span>Save &amp; Open in 3D Map</span>
    </button>
  </div>
</aside>

<!-- Mission Mode Bottom Route Table Dock -->
<section id="mission-table-dock" aria-label="Mission Route Table">
  <div class="mp-table-bar">
    <div class="mp-table-bar-left">
      <span class="mp-table-heading">Route Table</span>
      <div class="mp-summary-chips">
        <span>Dist: <b class="orange" id="mp-sum-dist">0 m</b></span>
        <span>·</span>
        <span>Duration: <b id="mp-sum-time">0m 00s</b></span>
        <span>·</span>
        <span>Frame: <b id="mp-sum-frame">Relative</b></span>
      </div>
    </div>
    <div class="mp-table-bar-right">
      <button id="mp-btn-add-row" class="mp-mini-btn" type="button">+ Add Row</button>
    </div>
  </div>
  <div class="mp-table-wrap">
    <table id="mp-route-table">
      <colgroup id="mp-route-colgroup">
        <col data-col-key="no" style="width:48px">
        <col data-col-key="cmd" style="width:158px">
        <col data-col-key="lat" style="width:118px">
        <col data-col-key="lon" style="width:124px">
        <col data-col-key="alt" style="width:82px">
        <col data-col-key="param" style="width:154px">
        <col data-col-key="dist" style="width:82px">
        <col data-col-key="az" style="width:68px">
        <col data-col-key="act" style="width:102px">
      </colgroup>
      <thead>
        <tr>
          <th data-col-idx="0">No.<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="1">Command<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="2">Lat<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="3">Lon<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="4">Alt (m)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="5">Param (Radius / Turns / Sec)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="6">Dist (m)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="7">AZ (°)<span class="mp-col-resizer" title="Drag to resize column (double-click to reset)"></span></th>
          <th data-col-idx="8">Actions</th>
        </tr>
      </thead>
      <tbody id="mp-route-tbody">
        <tr><td colspan="9" class="mp-empty-state">Click the 2D map above to start building a mission route, or click <strong>Upload (.ulg / .waypoints)</strong>.</td></tr>
      </tbody>
    </table>
  </div>
</section>

<script src="./assets/satellite.min.js"></script>
<script src="./assets/three.min.js"></script>
<script src="./assets/live_layers.js"></script>
<script src="./assets/mission_planner.js"></script>
<script src="./assets/drone_3d.js"></script>
<script>
(() => {{
  document.body.classList.add("intro-active");
  // --- 1) 3D Celestial Sphere Starfield (ikut berputar realistis sesuai rotasi kamera Bumi) ---
  // Berjalan hanya saat ruang angkasa terlihat (zoom < 7) & kamera bergerak (< 0.2 ms/frame, 0 VRAM)
  const starCanvas = document.getElementById("starfield");
  const starCtx = starCanvas ? starCanvas.getContext("2d", {{ alpha: false }}) : null;
  let starW = 1, starH = 1, starDpr = 1;

  // Bangkitkan 3200 bintang seragam pada bola langit satuan 3D (celestial sphere) sekali saja
  const STAR_COUNT = 3200;
  const starX = new Float32Array(STAR_COUNT);
  const starY = new Float32Array(STAR_COUNT);
  const starZ = new Float32Array(STAR_COUNT);
  const starSize = new Float32Array(STAR_COUNT);
  const starFill = new Array(STAR_COUNT);
  const starBright = new Uint8Array(STAR_COUNT);
  (() => {{
    let seed = 133742;
    const rand = () => {{
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    }};
    const tints = [
      [255, 255, 255],
      [238, 240, 255],
      [226, 224, 252],
      [255, 246, 232]
    ];
    for (let i = 0; i < STAR_COUNT; i++) {{
      const u = rand() * 2 - 1;
      const phi = rand() * Math.PI * 2;
      const s = Math.sqrt(Math.max(0, 1 - u * u));
      starX[i] = s * Math.cos(phi);
      starY[i] = s * Math.sin(phi);
      starZ[i] = u;
      const p = rand();
      const t = tints[Math.floor(rand() * tints.length)];
      let sz = 1.0, a = 0.55;
      if (p < 0.62) {{
        sz = 0.95 + rand() * 0.45;
        a = 0.36 + rand() * 0.36;
      }} else if (p < 0.91) {{
        sz = 1.35 + rand() * 0.55;
        a = 0.65 + rand() * 0.28;
      }} else {{
        sz = 1.9 + rand() * 0.7;
        a = 0.96;
        starBright[i] = 1;
      }}
      starSize[i] = sz;
      starFill[i] = `rgba(${{t[0]}},${{t[1]}},${{t[2]}},${{a.toFixed(2)}})`;
    }}
  }})();

  let lastStarCamKey = "";

  function resizeStarfield() {{
    if (!starCanvas || !starCtx) return;
    starDpr = Math.min(window.devicePixelRatio || 1, 1.25);
    starW = Math.max(1, window.innerWidth);
    starH = Math.max(1, window.innerHeight);
    starCanvas.width = Math.floor(starW * starDpr);
    starCanvas.height = Math.floor(starH * starDpr);
    starCtx.setTransform(starDpr, 0, 0, starDpr, 0, 0);
    lastStarCamKey = "";
    renderStarfield(window.__simMap);
  }}

  function renderStarfield(map) {{
    if (!starCtx) return;
    if (window.__activeViewMode === "mission") return;

    const zoom = map ? map.getZoom() : {INITIAL_ZOOM};
    const pitchDeg = map ? map.getPitch() : {INITIAL_PITCH};
    if (zoom >= 4.2) {{
      const mapWrap = document.getElementById("pymaplibregl");
      if (mapWrap && mapWrap.style.filter !== "none") mapWrap.style.filter = "none";
    }}
    // Hemat CPU saat zoom kota top-down ATAU saat simulasi drone 3D aktif di ketinggian jalan/gedung
    if (map && ((zoom >= 7.2 && pitchDeg < 45) || (window.__drone3dActiveFlight && zoom >= 12.5))) return;

    const c = map ? map.getCenter() : {{ lng: {SURABAYA_LON}, lat: {SURABAYA_LAT} }};
    const bearingDeg = map ? map.getBearing() : {INITIAL_BEARING};

    const camKey = `${{c.lng.toFixed(3)}}|${{c.lat.toFixed(3)}}|${{bearingDeg.toFixed(2)}}|${{pitchDeg.toFixed(2)}}|${{zoom.toFixed(2)}}`;
    if (camKey === lastStarCamKey) return;
    lastStarCamKey = camKey;

    // Langit ruang angkasa slate sedikit tint ungu-indigo lembut (#303542 -> #272b38)
    const spaceGrad = starCtx.createRadialGradient(
      starW * 0.5, starH * 0.52, Math.min(starW, starH) * 0.12,
      starW * 0.5, starH * 0.52, Math.max(starW, starH) * 0.78
    );
    spaceGrad.addColorStop(0, "#333746");
    spaceGrad.addColorStop(0.55, "#2f3341");
    spaceGrad.addColorStop(1, "#262a36");
    starCtx.fillStyle = spaceGrad;
    starCtx.fillRect(0, 0, starW, starH);

    // Bangun basis kamera 3D pada bola langit dari (lon, lat, bearing, pitch)
    const DEG = Math.PI / 180;
    const lon = c.lng * DEG;
    const lat = c.lat * DEG;
    const bear = bearingDeg * DEG;
    const tilt = pitchDeg * DEG * (zoom >= 7.2 ? 0.85 : 0.55);

    const cLon = Math.cos(lon), sLon = Math.sin(lon);
    const cLat = Math.cos(lat), sLat = Math.sin(lat);

    // Vektor arah pandang kamera dari orbit menembus pusat Bumi ke bola langit di belakangnya (-r_cam)
    const fx0 = -cLat * cLon, fy0 = -cLat * sLon, fz0 = -sLat;
    // Basis lokal East & North di titik pusat peta
    const ex0 = -sLon, ey0 = cLon, ez0 = 0;
    const nx0 = -sLat * cLon, ny0 = -sLat * sLon, nz0 = cLat;

    // Rotasi bearing di bidang tangent (East, North)
    const cB = Math.cos(bear), sB = Math.sin(bear);
    const rx = ex0 * cB - nx0 * sB;
    const ry = ey0 * cB - ny0 * sB;
    const rz = ez0 * cB - nz0 * sB;

    const ux0 = ex0 * sB + nx0 * cB;
    const uy0 = ey0 * sB + ny0 * cB;
    const uz0 = ez0 * sB + nz0 * cB;

    // Terapkan pitch (miringkan arah pandang ke arah up/horizon)
    const cP = Math.cos(tilt), sP = Math.sin(tilt);
    const fwdX = fx0 * cP + ux0 * sP;
    const fwdY = fy0 * cP + uy0 * sP;
    const fwdZ = fz0 * cP + uz0 * sP;

    const upX = ux0 * cP - fx0 * sP;
    const upY = uy0 * cP - fy0 * sP;
    const upZ = uz0 * cP - fz0 * sP;

    const cx = starW * 0.5;
    const cy = starH * 0.5;
    const focal = Math.max(starW, starH) * 0.72;

    // Proyeksi 1650 bintang tajam pada bola langit 3D
    for (let i = 0; i < STAR_COUNT; i++) {{
      const x = starX[i], y = starY[i], z = starZ[i];
      const dz = x * fwdX + y * fwdY + z * fwdZ;
      if (dz <= 0.14) continue;
      const dx = x * rx + y * ry + z * rz;
      const dy = x * upX + y * upY + z * upZ;
      const sx = cx + (dx / dz) * focal;
      const sy = cy - (dy / dz) * focal;
      if (sx < -4 || sx > starW + 4 || sy < -4 || sy > starH + 4) continue;

      const sz = starSize[i];
      starCtx.fillStyle = starFill[i];
      if (starBright[i]) {{
        starCtx.beginPath();
        starCtx.arc(sx, sy, sz * 0.65, 0, Math.PI * 2);
        starCtx.fill();
      }} else {{
        starCtx.fillRect(sx - sz * 0.5, sy - sz * 0.5, sz, sz);
      }}
    }}

    // Bayangan lembut menempel persis pada siluet 3D Bola Bumi (tidak pernah meleset saat pitch/zoom)
    const mapWrap = document.getElementById("pymaplibregl");
    if (mapWrap) {{
      if (zoom < 4.2) {{
        const sAlpha = (zoom > 3.2 ? Math.max(0, 1 - (zoom - 3.2)) : 1) * 0.65;
        mapWrap.style.filter = `drop-shadow(0 0 22px rgba(10, 12, 22, ${{sAlpha.toFixed(2)}}))`;
      }} else if (mapWrap.style.filter !== "none") {{
        mapWrap.style.filter = "none";
      }}
    }}
  }}

  resizeStarfield();
  window.addEventListener("resize", resizeStarfield);

  const DARK_LOCAL_URL = "./cache/style_dark_base.json";
  const LIGHT_LOCAL_URL = "./cache/style_light_base.json";
  const DARK_REMOTE_URL = {json.dumps(OPENFREEMAP_DARK_BASE_URL)};
  const LIGHT_REMOTE_URL = {json.dumps(OPENFREEMAP_LIGHT_BASE_URL)};
  const OFM_SPRITE_URL = {json.dumps(OPENFREEMAP_SPRITE_URL)};

  let currentMode = null;
  let currentMissionMap = "tactical_sand";
  let isSwitching = false;
  let geoColorEnabled = true;
  let savedHomeCam = null;
  let savedMissionCam = null;
  window.__activeViewMode = "3d";
  const styleCache = {{ dark: null, light: null }};
  let cursorLat = {SURABAYA_LAT};
  let cursorLon = {SURABAYA_LON};
  let hudScheduled = false;
  let lastHudText = "";

  const btnDark = document.getElementById("btn-dark");
  const btnLight = document.getElementById("btn-light");
  const btnGeoColor = document.getElementById("btn-geocolor");
  const hudBox = document.getElementById("wgs84-box");

  const GEOCOLOR_SOURCE_ID = "geocolor-earth";
  const GEOCOLOR_LAYER_ID = "geocolor-earth-layer";
  const GEOCOLOR_TILE_URL =
    "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{{z}}/{{y}}/{{x}}";

  function syncGeoColorLayer(map) {{
    if (!map) return;

    if (!geoColorEnabled) {{
      // Teardown penuh source & layer agar 0 MB VRAM saat dimatikan
      if (map.getLayer(GEOCOLOR_LAYER_ID)) map.removeLayer(GEOCOLOR_LAYER_ID);
      if (map.getSource(GEOCOLOR_SOURCE_ID)) map.removeSource(GEOCOLOR_SOURCE_ID);
      return;
    }}

    if (!map.getSource(GEOCOLOR_SOURCE_ID)) {{
      map.addSource(GEOCOLOR_SOURCE_ID, {{
        type: "raster",
        tiles: [GEOCOLOR_TILE_URL],
        tileSize: 256,
        minzoom: 0,
        maxzoom: 5, // Hanya muat tile kasar skala luar angkasa (z 0..5 = < 4 MB VRAM!)
        attribution: "Esri / NASA Earth"
      }});
    }}

    if (!map.getLayer(GEOCOLOR_LAYER_ID)) {{
      // Sisipkan tepat di BAWAH batas negara, label kota, & satelit GNSS agar semua label tetap tajam terbaca
      const layers = map.getStyle()?.layers || [];
      let beforeId = undefined;
      for (const l of layers) {{
        if ((l.id || "").includes("boundary") || l.type === "symbol" || (l.id || "").startsWith("gnss-")) {{
          beforeId = l.id;
          break;
        }}
      }}
      map.addLayer(
        {{
          id: GEOCOLOR_LAYER_ID,
          type: "raster",
          source: GEOCOLOR_SOURCE_ID,
          minzoom: 0,
          maxzoom: 6.2, // Otomatis nonaktif penuh saat zoom masuk ke kota -> 0 beban render!
          paint: {{
            // Transisi cross-fade mulus dari Bumi asli (z <= 4.0) ke Navigation 3D Dark/Light (z >= 5.8)
            "raster-opacity": [
              "interpolate",
              ["linear"],
              ["zoom"],
              0, 0.94,
              4.0, 0.90,
              5.0, 0.48,
              5.8, 0.0
            ],
            "raster-contrast": 0.08,
            "raster-saturation": 0.06,
            "raster-brightness-max": currentMode === "dark" ? 0.88 : 0.98
          }}
        }},
        beforeId
      );
    }} else {{
      map.setPaintProperty(
        GEOCOLOR_LAYER_ID,
        "raster-brightness-max",
        currentMode === "dark" ? 0.88 : 0.98
      );
    }}
  }}

  document.body.classList.add("theme-dark");

  function setActiveButtons(mode, busy = false) {{
    if (btnDark) {{
      btnDark.classList.toggle("active", mode === "dark");
      btnDark.disabled = busy;
    }}
    if (btnLight) {{
      btnLight.classList.toggle("active", mode === "light");
      btnLight.disabled = busy;
    }}
  }}

  // Throttle DOM HUD agar tidak pernah mengganggu frame WebGL saat zoom cepat
  function scheduleHudUpdate(map) {{
    if (!hudBox || hudScheduled || !map) return;
    hudScheduled = true;
    requestAnimationFrame(() => {{
      hudScheduled = false;
      const pitch = map.getPitch();
      const zoom = map.getZoom();
      const txt =
        `WGS-84 | Lat: ${{cursorLat.toFixed(6)}}  Lon: ${{cursorLon.toFixed(6)}} | Pitch: ${{pitch.toFixed(1)}}° | Zoom: ${{zoom.toFixed(2)}}`;
      if (txt !== lastHudText) {{
        lastHudText = txt;
        hudBox.textContent = txt;
      }}
    }});
  }}

  async function fetchBaseStyle(isDark) {{
    const localUrl = isDark ? DARK_LOCAL_URL : LIGHT_LOCAL_URL;
    const remoteUrl = isDark ? DARK_REMOTE_URL : LIGHT_REMOTE_URL;
    try {{
      const rLocal = await fetch(localUrl);
      if (rLocal.ok) return await rLocal.json();
    }} catch (_) {{}}
    const rRemote = await fetch(remoteUrl);
    if (!rRemote.ok) throw new Error("Gagal memuat style OpenFreeMap: " + rRemote.status);
    return await rRemote.json();
  }}

  function stripRastersAndDem(style) {{
    delete style.terrain;
    if (style.sources) {{
      for (const [k, src] of Object.entries(style.sources)) {{
        if (src && (src.type === "raster" || src.type === "raster-dem")) {{
          delete style.sources[k];
        }}
      }}
    }}
    if (Array.isArray(style.layers)) {{
      style.layers = style.layers.filter((l) => {{
        if (l.type === "raster" || l.type === "hillshade") return false;
        if (l.source && style.sources && !style.sources[l.source]) return false;
        return true;
      }});
    }}
  }}

  function findFirstSymbolIndex(layers) {{
    const idx = layers.findIndex((l) => l.type === "symbol");
    return idx === -1 ? layers.length : idx;
  }}

  function makeBuilding3DLayer(isDark) {{
    return {{
      id: "building-3d-colored",
      type: "fill-extrusion",
      source: "openmaptiles",
      "source-layer": "building",
      minzoom: 13.5,
      filter: ["!", ["has", "hide_3d"]],
      paint: {{
        "fill-extrusion-base": ["coalesce", ["get", "render_min_height"], 0],
        "fill-extrusion-height": ["coalesce", ["get", "render_height"], 8],
        "fill-extrusion-opacity": 0.95,
        "fill-extrusion-vertical-gradient": true,
        "fill-extrusion-color": isDark
          ? [
              "step",
              ["coalesce", ["get", "render_height"], ["get", "height"], 0],
              "#759BAF",
              30, "#EAD9B7"
            ]
          : [
              "step",
              ["coalesce", ["get", "render_height"], ["get", "height"], 0],
              "#D8DCE3",
              30, "#F2E4C4"
            ]
      }}
    }};
  }}

  function makeBridgeHighlightLayers(isDark) {{
    return [
      {{
        id: "nav-bridges-casing",
        type: "line",
        source: "openmaptiles",
        "source-layer": "transportation",
        minzoom: 11.5,
        filter: ["==", ["get", "brunnel"], "bridge"],
        layout: {{ "line-cap": "butt", "line-join": "round" }},
        paint: {{
          "line-color": isDark ? "#1a2836" : "#334155",
          "line-width": ["interpolate", ["exponential", 1.5], ["zoom"], 11.5, 2.5, 15, 7.0, 18, 14.0],
          "line-opacity": 0.85
        }}
      }},
      {{
        id: "nav-bridges-deck",
        type: "line",
        source: "openmaptiles",
        "source-layer": "transportation",
        minzoom: 11.5,
        filter: ["==", ["get", "brunnel"], "bridge"],
        layout: {{ "line-cap": "butt", "line-join": "round" }},
        paint: {{
          "line-color": isDark ? "#769be0" : "#3b82f6",
          "line-width": ["interpolate", ["exponential", 1.5], ["zoom"], 11.5, 1.4, 15, 4.4, 18, 9.5],
          "line-opacity": 0.92
        }}
      }}
    ];
  }}

  function makeHighwayShieldLayers() {{
    const shieldLayoutCommon = {{
      "icon-rotation-alignment": "viewport",
      "icon-pitch-alignment": "viewport",
      "text-rotation-alignment": "viewport",
      "text-pitch-alignment": "viewport",
      "icon-allow-overlap": false,
      "text-allow-overlap": false,
      "icon-padding": 12,
      "text-padding": 12,
      "symbol-spacing": 380,
      "text-font": ["Noto Sans Bold"],
      "text-size": 10
    }};
    return [
      {{
        id: "highway-shield-us-interstate",
        type: "symbol",
        source: "openmaptiles",
        "source-layer": "transportation_name",
        minzoom: 6.5,
        filter: [
          "all",
          ["<=", ["get", "ref_length"], 3],
          ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false],
          ["==", ["get", "network"], "us-interstate"]
        ],
        layout: Object.assign({{}}, shieldLayoutCommon, {{
          "icon-image": ["concat", "us-interstate_", ["get", "ref_length"]],
          "icon-size": 1.0,
          "symbol-placement": ["step", ["zoom"], "point", 7, "line"],
          "text-field": ["to-string", ["get", "ref"]]
        }}),
        paint: {{
          "text-color": "#ffffff",
          "icon-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5],
          "text-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5]
        }}
      }},
      {{
        id: "road_shield_us",
        type: "symbol",
        source: "openmaptiles",
        "source-layer": "transportation_name",
        minzoom: 8,
        filter: [
          "all",
          ["<=", ["get", "ref_length"], 3],
          ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false],
          ["match", ["get", "network"], ["us-highway", "us-state"], true, false]
        ],
        layout: Object.assign({{}}, shieldLayoutCommon, {{
          "icon-image": ["concat", ["get", "network"], "_", ["get", "ref_length"]],
          "icon-size": 0.95,
          "symbol-placement": ["step", ["zoom"], "point", 10, "line"],
          "text-field": ["to-string", ["get", "ref"]]
        }}),
        paint: {{
          "text-color": "#1e293b",
          "icon-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5],
          "text-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5]
        }}
      }},
      {{
        id: "highway-shield-non-us",
        type: "symbol",
        source: "openmaptiles",
        "source-layer": "transportation_name",
        minzoom: 7.5,
        filter: [
          "all",
          [">", ["get", "ref_length"], 0],
          ["<=", ["get", "ref_length"], 6],
          ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false],
          ["match", ["get", "network"], ["us-highway", "us-interstate", "us-state"], false, true]
        ],
        layout: Object.assign({{}}, shieldLayoutCommon, {{
          "icon-image": ["concat", "road_", ["get", "ref_length"]],
          "icon-size": 0.95,
          "symbol-placement": ["step", ["zoom"], "point", 10, "line"],
          "text-field": ["to-string", ["get", "ref"]]
        }}),
        paint: {{
          "text-color": "#1e293b",
          "icon-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5],
          "text-opacity": ["interpolate", ["linear"], ["zoom"], 15, 0.9, 18.5, 0.5]
        }}
      }}
    ];
  }}

  function makeDarkPoiLandmarkLayer() {{
    return {{
      id: "poi-landmark-dark",
      type: "symbol",
      source: "openmaptiles",
      "source-layer": "poi",
      minzoom: 13.5,
      filter: [
        "match", ["geometry-type"], ["MultiPoint", "Point"], true, false
      ],
      layout: {{
        "icon-image": [
          "match",
          ["get", "subclass"],
          ["florist", "furniture"],
          ["get", "subclass"],
          ["get", "class"]
        ],
        "icon-size": 0.85,
        "icon-optional": true,
        "text-anchor": "top",
        "text-offset": [0, 0.55],
        "text-field": ["coalesce", ["get", "name:latin"], ["get", "name:en"], ["get", "name"]],
        "text-font": ["Noto Sans Regular"],
        "text-size": ["interpolate", ["linear"], ["zoom"], 13.5, 10.5, 16.5, 11.5, 18.5, 12.5],
        "text-max-width": 9,
        "text-padding": 6,
        "text-allow-overlap": false,
        "text-ignore-placement": false
      }},
      paint: {{
        "text-color": "#e6eff5",
        "text-halo-color": "#1b2429",
        "text-halo-width": 1.4,
        "text-opacity": 0.94
      }}
    }};
  }}

  async function buildNavigation3DStyle(mode) {{
    if (styleCache[mode]) {{
      return JSON.parse(JSON.stringify(styleCache[mode]));
    }}

    const isDark = mode === "dark";
    const style = await fetchBaseStyle(isDark);
    stripRastersAndDem(style);

    // Pastikan sprite OpenFreeMap tersedia di kedua mode untuk logo shield rute jalan
    style.sprite = OFM_SPRITE_URL;
    style.projection = {{ type: "globe" }};
    style.light = {{
      anchor: "viewport",
      color: isDark ? "#F8FAFC" : "#FFFFFF",
      intensity: isDark ? 0.45 : 0.35,
      position: [1.15, 210, 35]
    }};
    // Sky transparan pada Dark Mode (baik Globe maupun zoom kota miring) agar bintang tetap terlihat di langit!
    style.sky = isDark
      ? {{
          "sky-color": "rgba(0, 0, 0, 0)",
          "horizon-color": ["interpolate", ["linear"], ["zoom"], 0, "rgba(74, 110, 138, 0.45)", 6, "rgba(46, 55, 64, 0.35)", 8, "rgba(46, 55, 64, 0.0)"],
          "fog-color": "#2e3740",
          "sky-horizon-blend": 0.25,
          "horizon-fog-blend": 0.85,
          "fog-ground-blend": 0.65,
          "atmosphere-blend": ["interpolate", ["linear"], ["zoom"], 0, 0.42, 4.5, 0.22, 7, 0]
        }}
      : {{
          "sky-color": ["interpolate", ["linear"], ["zoom"], 0, "rgba(0, 0, 0, 0)", 5.5, "rgba(0, 0, 0, 0)", 7, "#82c2f5"],
          "horizon-color": "rgba(216, 234, 248, 0.90)",
          "fog-color": "#d8eaf8",
          "sky-horizon-blend": 0.35,
          "horizon-fog-blend": 0.85,
          "fog-ground-blend": 0.65,
          "atmosphere-blend": ["interpolate", ["linear"], ["zoom"], 0, 0.6, 5, 0.35, 7, 0]
        }};

    const addNoMaritimeFilter = (layer) => {{
      const noMaritime = ["!=", ["get", "maritime"], 1];
      layer.filter = layer.filter ? ["all", layer.filter, noMaritime] : noMaritime;
    }};

    if (isDark && Array.isArray(style.layers)) {{
      style.layers = style.layers.filter((l) => l.id !== "park_outline");

      // Pindahkan landuse/landcover/park ke BAWAH water agar lautan 100% bebas bercak marine park
      const underWaterIds = new Set(["landuse_residential", "landcover_wood", "park"]);
      const underWaterLayers = style.layers.filter((l) => underWaterIds.has(l.id));
      const remainingLayers = style.layers.filter((l) => !underWaterIds.has(l.id));
      const waterIdx = remainingLayers.findIndex((l) => l.id === "water");
      if (waterIdx !== -1) {{
        remainingLayers.splice(waterIdx, 0, ...underWaterLayers);
        style.layers = remainingLayers;
      }}

      // Palet Mapbox Navigation Night / FireMap.live:
      // - Motorway/Tol : Biru Navigasi (#4682b4 -> #5aa0dc)
      // - Trunk/Primary: Ungu-Biru Navigasi (#7668a8 / #6374a8)
      // - Secondary    : Slate-Biru (#4e6678)
      // - Batas Negara : Ungu Lavender (#8a78ba)
      for (const layer of style.layers) {{
        const id = layer.id || "";
        const paint = layer.paint || (layer.paint = {{}});
        const layout = layer.layout || (layer.layout = {{}});

        if (layer.type === "background") {{
          paint["background-color"] = "#384546";
        }} else if (id === "water") {{
          paint["fill-color"] = "#56656c";
        }} else if (id === "waterway") {{
          paint["line-color"] = "#56656c";
        }} else if (id === "landcover_wood") {{
          layer.minzoom = 9;
          paint["fill-color"] = "#3e4f4b";
          paint["fill-opacity"] = 0.45;
        }} else if (id === "park") {{
          layer.minzoom = 9;
          paint["fill-color"] = "#40544e";
          paint["fill-opacity"] = 0.45;
        }} else if (id === "landuse_residential") {{
          layer.minzoom = 10;
          paint["fill-color"] = "#3d4b4d";
          paint["fill-opacity"] = 0.45;
        }} else if (id === "building") {{
          paint["fill-color"] = "#2c383c";
          paint["fill-opacity"] = 0.65;
        }} else if (id === "highway_motorway_subtle") {{
          // Urat jalan tol biru lembut mulai zoom regional (z=5) seperti FireMap
          layer.minzoom = 5;
          paint["line-color"] = "#4a7fa8";
          paint["line-opacity"] = ["interpolate", ["linear"], ["zoom"], 5, 0.55, 8, 0.85];
        }} else if (id === "highway_motorway_inner") {{
          layer.minzoom = 6;
          paint["line-color"] = [
            "interpolate", ["linear"], ["zoom"],
            6, "#467aa6",
            10, "#4f8ec4",
            14, "#60a5e8"
          ];
        }} else if (id === "highway_motorway_casing") {{
          layer.minzoom = 6;
          paint["line-color"] = "#1f3242";
        }} else if (id === "highway_major_subtle") {{
          // Arteri trunk ungu-biru & primary biru-ungu mulai zoom 5.5
          layer.minzoom = 5.5;
          paint["line-color"] = [
            "match", ["get", "class"],
            "trunk", "#7b6ca8",
            "primary", "#6474a6",
            "secondary", "#4e677a",
            "#465a66"
          ];
          paint["line-opacity"] = ["interpolate", ["linear"], ["zoom"], 5.5, 0.45, 9, 0.85];
        }} else if (id === "highway_major_inner") {{
          paint["line-color"] = [
            "match", ["get", "class"],
            "trunk", "#8876bd",
            "primary", "#6c7eb8",
            "secondary", "#54728a",
            "#495f6e"
          ];
        }} else if (id === "highway_major_casing") {{
          paint["line-color"] = "#232e38";
        }} else if (id === "highway_minor") {{
          layer.minzoom = 11;
          paint["line-color"] = "#455761";
        }} else if (id === "highway_path") {{
          layer.minzoom = 13;
          paint["line-color"] = "#435259";
        }} else if (id.startsWith("boundary_country")) {{
          addNoMaritimeFilter(layer);
          paint["line-color"] = "#8a78ba";
          paint["line-opacity"] = 0.9;
        }} else if (id === "boundary_state") {{
          addNoMaritimeFilter(layer);
          layer.minzoom = 5;
          paint["line-color"] = "#565d73";
          paint["line-opacity"] = 0.58;
        }} else if (layer.type === "symbol") {{
          if (id === "place_state") {{
            layer.minzoom = 7;
          }}
          if (id === "place_continent") {{
            layer.minzoom = 1;
            layer.maxzoom = 3;
          }}
          if (id === "place_other" || id === "place_suburb") {{
            layer.maxzoom = 18;
          }}
          if (id === "highway_name_other") {{
            layer.filter = ["match", ["geometry-type"], ["LineString", "MultiLineString"], true, false];
            layout["text-size"] = ["interpolate", ["linear"], ["zoom"], 13, 10.5, 16, 11.5, 18, 12.5];
          }}
          if (layout["text-transform"]) {{
            layout["text-transform"] = "none";
          }}
          if (id === "water_name") {{
            paint["text-color"] = "#8fa2ac";
            paint["text-halo-color"] = "#4a5960";
            paint["text-halo-width"] = 0.8;
          }} else {{
            paint["text-color"] = "#dfe8ec";
            paint["text-halo-color"] = "#253136";
            paint["text-halo-width"] = id === "highway_name_other" ? 1.5 : 1.1;
          }}
        }}
      }}
    }} else if (!isDark && Array.isArray(style.layers)) {{
      for (const layer of style.layers) {{
        if ((layer.id || "").includes("boundary")) {{
          addNoMaritimeFilter(layer);
        }}
      }}
    }}

    if (Array.isArray(style.layers)) {{
      // Bersihkan layer 3D & shield lama agar konsisten di kedua mode
      const replacedIds = new Set([
        "building-3d",
        "highway_ref",
        "highway-shield-non-us",
        "highway-shield-us-interstate",
        "road_shield_us",
        "poi-landmark-dark"
      ]);
      style.layers = style.layers.filter(
        (l) => !replacedIds.has(l.id) && l.type !== "fill-extrusion"
      );

      // Klasifikasi simbol:
      // 1) Macro regional/global (negara, provinsi, kota besar) tetap di atas untuk zoom globe (fade out saat street-canyon z>=15)
      // 2) Nama jalan, shield jalan, POI/gedung, & nama tempat lokal ditaruh SEBELUM building-3d-colored
      //    agar 100% TERTUTUP gedung 3D secara natural & kepadatan nama jalan dikurangi secara signifikan!
      const macroPlaceIds = new Set([
        "place_continent",
        "place_country_major",
        "place_country_minor",
        "place_country_other",
        "place_state",
        "place_city_large",
        "place_city",
        "label_country_1",
        "label_country_2",
        "label_country_3",
        "label_state",
        "label_city_capital",
        "label_city"
      ]);

      const baseNonSymbolLayers = [];
      const groundSymbolLayers = [];
      const macroSymbolLayers = [];

      for (const l of style.layers) {{
        if (l.type !== "symbol") {{
          baseNonSymbolLayers.push(l);
          continue;
        }}
        const id = l.id || "";
        const srcLyr = l["source-layer"] || "";
        const lay = l.layout || (l.layout = {{}});
        const pnt = l.paint || (l.paint = {{}});

        if (macroPlaceIds.has(id)) {{
          // Sembunyikan nama kota/negara raksasa saat sudah masuk lorong gedung (z>=15)
          l.maxzoom = Math.min(l.maxzoom || 24, 15.2);
          macroSymbolLayers.push(l);
          continue;
        }}

        // Default / Idle Home: nama jalan dan nama bangunan/tempat tampil LENGKAP & JELAS di atas gedung 3D.
        // Saat tombol Play ditekan, drone_3d.js otomatis memindahkannya ke bawah gedung 3D, mengurangi kepadatan jalan,
        // menyembunyikan POI 2D datar, dan menampilkan badge 3D rooftop hanya di sekitar drone!
        if (srcLyr === "transportation_name") {{
          lay["symbol-spacing"] = 320;
          lay["text-padding"] = 6;
          lay["text-pitch-alignment"] = "viewport";
          lay["text-allow-overlap"] = false;
          lay["text-ignore-placement"] = false;
          pnt["text-opacity"] = 0.92;
        }} else if (srcLyr === "poi" || srcLyr === "place" || srcLyr === "aerodrome_label") {{
          if (id === "poi_r1") l.minzoom = 14;
          else if (id === "poi_r7") l.minzoom = 15;
          else if (id === "poi_r20") l.minzoom = 16;
          lay["text-padding"] = 6;
          lay["text-allow-overlap"] = false;
          lay["text-ignore-placement"] = false;
        }}
        groundSymbolLayers.push(l);
      }}

      const shields = makeHighwayShieldLayers();
      const extraPoi = isDark ? [makeDarkPoiLandmarkLayer()] : [];

      // Susunan Default (Idle Home):
      // [Permukaan Tanah & Jalan] -> [Jembatan] -> [Gedung 3D] -> [Nama Jalan, Shield & Nama Bangunan/Tempat Lengkap] -> [Macro Global]
      // Saat Play aktif, drone_3d.js memindahkan layer urban ke sebelum building-3d-colored agar tertutup gedung & hanya di sekitar drone!
      style.layers = [
        ...baseNonSymbolLayers,
        ...makeBridgeHighlightLayers(isDark),
        makeBuilding3DLayer(isDark),
        ...groundSymbolLayers,
        ...shields,
        ...extraPoi,
        ...macroSymbolLayers
      ];
    }}

    styleCache[mode] = style;
    return JSON.parse(JSON.stringify(style));
  }}

  // WebGL CustomLayer kabut horizon KHUSUS permukaan tanah/jalan/sungai — diletakkan tepat SEBELUM building-3d-colored
  // sehingga gedung tinggi TIDAK PERNAH terpotong garis kabut 2D di tengahnya!
  function attachGroundHorizonFogLayer(map) {{
    if (!map || map.getLayer("ground-horizon-fog")) return;
    if (!map.getLayer("building-3d-colored")) return;

    const fogLayer = {{
      id: "ground-horizon-fog",
      type: "custom",
      renderingMode: "2d",
      onAdd(m, gl) {{
        this._map = m;
        const vsSrc = `
          attribute vec2 a_pos;
          varying vec2 v_ndc;
          void main() {{
            v_ndc = a_pos;
            gl_Position = vec4(a_pos, 0.0, 1.0);
          }}
        `;
        const fsSrc = `
          precision mediump float;
          varying vec2 v_ndc;
          uniform float u_horY;
          uniform float u_strength;
          uniform vec3 u_color;
          void main() {{
            // Jarak vertikal NDC dari garis horizon (+ ke bawah menuju daratan)
            float d = u_horY - v_ndc.y;
            // Di atas horizon sedikit memudar cepat agar langit berbintang 100% tajam
            float topFade = smoothstep(-0.22, -0.02, d);
            // Ke arah daratan memudar eksponensial mulus dari puncak kabut (d ~ 0.0..0.08) ke foreground (d ~ 0.65)
            float groundFade = 1.0 - smoothstep(0.04, 0.68, d);
            float alpha = clamp(topFade * groundFade * groundFade * u_strength * 0.98, 0.0, 0.98);
            if (alpha < 0.004) discard;
            gl_FragColor = vec4(u_color * alpha, alpha);
          }}
        `;
        const compile = (type, src) => {{
          const s = gl.createShader(type);
          gl.shaderSource(s, src);
          gl.compileShader(s);
          return s;
        }};
        const vs = compile(gl.VERTEX_SHADER, vsSrc);
        const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
        const prog = gl.createProgram();
        gl.attachShader(prog, vs);
        gl.attachShader(prog, fs);
        gl.linkProgram(prog);
        gl.deleteShader(vs);
        gl.deleteShader(fs);

        this._prog = prog;
        this._aPos = gl.getAttribLocation(prog, "a_pos");
        this._uHorY = gl.getUniformLocation(prog, "u_horY");
        this._uStrength = gl.getUniformLocation(prog, "u_strength");
        this._uColor = gl.getUniformLocation(prog, "u_color");

        this._buf = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.bufferData(
          gl.ARRAY_BUFFER,
          new Float32Array([-1, -1, 1, -1, -1, 1, -1, 1, 1, -1, 1, 1]),
          gl.STATIC_DRAW
        );
      }},
      render(gl) {{
        const m = this._map;
        if (!m || !this._prog) return;
        const zoom = m.getZoom();
        const pitch = m.getPitch();
        if (zoom < 6.5 || pitch < 52) return;

        const fovRad = (m.transform && m.transform._fovInRadians) ? m.transform._fovInRadians : 0.6435011;
        const tanHalfFov = Math.tan(fovRad * 0.5);
        const tanPitch = Math.tan(pitch * (Math.PI / 180));
        // Posisi NDC garis horizon (+1 top, -1 bottom), diturunkan sedikit (-0.06) pas menutupi far-clip tanah
        const horNdcY = (1.0 / (tanHalfFov * Math.max(tanPitch, 0.01))) - 0.06;
        const strength = Math.min(1.0, Math.max(0.0, (pitch - 52.0) / 16.0));
        const isDark = currentMode !== "light";

        gl.useProgram(this._prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.enableVertexAttribArray(this._aPos);
        gl.vertexAttribPointer(this._aPos, 2, gl.FLOAT, false, 0, 0);

        gl.disable(gl.DEPTH_TEST);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

        gl.uniform1f(this._uHorY, horNdcY);
        gl.uniform1f(this._uStrength, strength);
        if (isDark) {{
          gl.uniform3f(this._uColor, 0.192, 0.212, 0.267); // #313644 Dark Sky
        }} else {{
          gl.uniform3f(this._uColor, 0.804, 0.898, 0.976); // #CDE5F9 Light Sky
        }}

        gl.drawArrays(gl.TRIANGLES, 0, 6);
        gl.disableVertexAttribArray(this._aPos);
      }},
      onRemove(m, gl) {{
        if (this._buf) gl.deleteBuffer(this._buf);
        if (this._prog) gl.deleteProgram(this._prog);
        this._buf = null;
        this._prog = null;
      }}
    }};

    map.addLayer(fogLayer, "building-3d-colored");
  }}

  function attachTacticalSandGradeLayer(map) {{
    const beforeId = map && map.getLayer("mission-hillshade")
      ? "mission-hillshade"
      : (map && map.getLayer("mission-water-mask") ? "mission-water-mask" : null);
    if (!map || !beforeId) return;
    if (map.getLayer("tactical-ochre-grade")) return;

    const gradeLayer = {{
      id: "tactical-ochre-grade",
      type: "custom",
      renderingMode: "2d",
      onAdd(m, gl) {{
        const vsSrc = `
          attribute vec2 a_pos;
          void main() {{
            gl_Position = vec4(a_pos, 0.0, 1.0);
          }}
        `;
        const fsSrc = `
          precision mediump float;
          uniform vec4 u_color;
          void main() {{
            gl_FragColor = u_color;
          }}
        `;
        const compile = (type, src) => {{
          const s = gl.createShader(type);
          gl.shaderSource(s, src);
          gl.compileShader(s);
          return s;
        }};
        const prog = gl.createProgram();
        gl.attachShader(prog, compile(gl.VERTEX_SHADER, vsSrc));
        gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, fsSrc));
        gl.linkProgram(prog);
        this._prog = prog;
        this._aPos = gl.getAttribLocation(prog, "a_pos");
        this._uColor = gl.getUniformLocation(prog, "u_color");
        this._buf = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.bufferData(
          gl.ARRAY_BUFFER,
          new Float32Array([-1, -1, 1, -1, -1, 1, -1, 1, 1, -1, 1, 1]),
          gl.STATIC_DRAW
        );
      }},
      render(gl) {{
        if (!this._prog || !this._buf) return;
        gl.useProgram(this._prog);
        gl.bindBuffer(gl.ARRAY_BUFFER, this._buf);
        gl.enableVertexAttribArray(this._aPos);
        gl.vertexAttribPointer(this._aPos, 2, gl.FLOAT, false, 0, 0);
        gl.enable(gl.BLEND);

        // Pass 1: Balanced Exposure Gain (keeps fine micro-detail without clipping bright plains!)
        gl.blendFunc(gl.DST_COLOR, gl.ONE);
        gl.uniform4f(this._uColor, 0.46, 0.34, 0.08, 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, 6);

        // Pass 2: Gentle Warm Sand Screen Lift
        gl.blendFunc(gl.ONE_MINUS_DST_COLOR, gl.ONE);
        gl.uniform4f(this._uColor, 0.24, 0.19, 0.07, 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, 6);

        // Pass 3: Champagne Gold Highlight Cap
        gl.blendFunc(gl.DST_COLOR, gl.ZERO);
        gl.uniform4f(this._uColor, 1.0, 0.95, 0.80, 1.0);
        gl.drawArrays(gl.TRIANGLES, 0, 6);

        gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
        gl.disableVertexAttribArray(this._aPos);
      }},
      onRemove(m, gl) {{
        if (this._buf) gl.deleteBuffer(this._buf);
        if (this._prog) gl.deleteProgram(this._prog);
        this._buf = null;
        this._prog = null;
      }}
    }};

    map.addLayer(gradeLayer, beforeId);
  }}

  function buildMission2DStyle(provider) {{
    if (provider === "tactical_sand") {{
      return {{
        version: 8,
        projection: {{ type: "mercator" }},
        glyphs: "https://tiles.openfreemap.org/fonts/{{fontstack}}/{{range}}.pbf",
        sources: {{
          "mission-raster": {{
            type: "raster",
            tiles: [
              "https://mt0.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}",
              "https://mt1.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}",
              "https://mt2.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}",
              "https://mt3.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}"
            ],
            tileSize: 256,
            maxzoom: 20,
            attribution: "Tactical Sand Relief"
          }},
          "terrarium-dem": {{
            type: "raster-dem",
            tiles: [
              "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{{z}}/{{x}}/{{y}}.png"
            ],
            tileSize: 256,
            maxzoom: 15,
            encoding: "terrarium"
          }},
          openmaptiles: {{
            type: "vector",
            url: "https://tiles.openfreemap.org/planet"
          }}
        }},
        layers: [
          {{
            id: "mission-bg",
            type: "background",
            paint: {{ "background-color": "#778E98" }}
          }},
          {{
            id: "mission-raster-layer",
            type: "raster",
            source: "mission-raster",
            paint: {{
              "raster-saturation": -0.92,
              "raster-contrast": 0.14,
              "raster-brightness-min": 0.06,
              "raster-brightness-max": 1.0
            }}
          }},
          {{
            id: "mission-hillshade",
            type: "hillshade",
            source: "terrarium-dem",
            paint: {{
              "hillshade-illumination-direction": 315,
              "hillshade-exaggeration": 0.68,
              "hillshade-shadow-color": "#4A3618",
              "hillshade-highlight-color": "#FFF5D6",
              "hillshade-accent-color": "#7C5F30"
            }}
          }},
          {{
            id: "mission-waterway",
            type: "line",
            source: "openmaptiles",
            "source-layer": "waterway",
            minzoom: 8,
            paint: {{
              "line-color": "#778E98",
              "line-width": ["interpolate", ["linear"], ["zoom"], 8, 0.6, 14, 2.2],
              "line-opacity": 0.85
            }}
          }},
          {{
            id: "mission-water-mask",
            type: "fill",
            source: "openmaptiles",
            "source-layer": "water",
            paint: {{
              "fill-color": "#778E98"
            }}
          }},
          {{
            id: "mission-roads",
            type: "line",
            source: "openmaptiles",
            "source-layer": "transportation",
            minzoom: 8,
            filter: ["in", "class", "motorway", "trunk", "primary", "secondary", "tertiary", "minor"],
            layout: {{ "line-cap": "round", "line-join": "round" }},
            paint: {{
              "line-color": "#FBF0D4",
              "line-opacity": ["interpolate", ["linear"], ["zoom"], 8, 0.35, 13, 0.72],
              "line-width": ["interpolate", ["linear"], ["zoom"], 8, 0.5, 12, 1.4, 16, 3.2]
            }}
          }},
          {{
            id: "mission-boundaries",
            type: "line",
            source: "openmaptiles",
            "source-layer": "boundary",
            filter: ["!=", ["get", "maritime"], 1],
            paint: {{
              "line-color": "#6E5734",
              "line-opacity": 0.52,
              "line-width": ["interpolate", ["linear"], ["zoom"], 3, 0.7, 10, 1.2],
              "line-dasharray": [3, 2]
            }}
          }},
          {{
            id: "mission-place-labels",
            type: "symbol",
            source: "openmaptiles",
            "source-layer": "place",
            minzoom: 6,
            filter: ["in", "class", "city", "town", "village"],
            layout: {{
              "text-field": ["coalesce", ["get", "name:latin"], ["get", "name"]],
              "text-font": ["Noto Sans Regular"],
              "text-size": ["interpolate", ["linear"], ["zoom"], 6, 10, 12, 13],
              "text-max-width": 8
            }},
            paint: {{
              "text-color": "#3B2D1A",
              "text-halo-color": "rgba(248, 236, 206, 0.88)",
              "text-halo-width": 1.3
            }}
          }}
        ]
      }};
    }}

    const isTerrain = provider === "google_terrain";
    return {{
      version: 8,
      projection: {{ type: "mercator" }},
      sources: {{
        "mission-raster": {{
          type: "raster",
          tiles: isTerrain
            ? [
                "https://mt0.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}",
                "https://mt1.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}",
                "https://mt2.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}",
                "https://mt3.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}"
              ]
            : [
                "https://mt0.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}",
                "https://mt1.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}",
                "https://mt2.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}",
                "https://mt3.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}"
              ],
          tileSize: 256,
          maxzoom: isTerrain ? 16 : 20,
          attribution: isTerrain ? "Google Terrain" : "Google Hybrid"
        }}
      }},
      layers: [
        {{
          id: "mission-bg",
          type: "background",
          paint: {{ "background-color": isTerrain ? "#e8ece5" : "#182028" }}
        }},
        {{
          id: "mission-raster-layer",
          type: "raster",
          source: "mission-raster"
        }}
      ]
    }};
  }}

  function switchMissionMap(provider, force = false) {{
    const map = window.__simMap;
    const valid = ["tactical_sand", "google_terrain", "google_hybrid"];
    const next = valid.includes(provider) ? provider : "tactical_sand";
    if (!map) return;
    if (!force && (isSwitching || (window.__activeViewMode === "mission" && next === currentMissionMap))) return;

    isSwitching = true;
    currentMissionMap = next;
    document.querySelectorAll("[data-mission-map]").forEach((b) => {{
      b.classList.toggle("active", b.getAttribute("data-mission-map") === next);
    }});
    const subEl = document.getElementById("pop-mission-map-sub");
    if (subEl) {{
      if (next === "tactical_sand") {{
        subEl.textContent = "Tactical Sand — golden relief & slate-blue ocean";
      }} else if (next === "google_terrain") {{
        subEl.textContent = "Google Terrain topographic relief & contours";
      }} else {{
        subEl.textContent = "Google Hybrid satellite imagery & road labels";
      }}
    }}

    document.body.classList.toggle("theme-dark", next !== "google_terrain");
    document.body.classList.toggle("theme-light", next === "google_terrain");

    map.setStyle(buildMission2DStyle(next), {{ diff: false }});
    map.once("style.load", () => {{
      if (typeof map.setProjection === "function") {{
        map.setProjection({{ type: "mercator" }});
      }}
      if (next === "tactical_sand") {{
        attachTacticalSandGradeLayer(map);
      }}
      if (window.__liveLayers) {{
        window.__liveLayers.onStyleLoaded(map, next === "google_hybrid", true);
      }}
      if (window.__missionPlanner) {{
        window.__missionPlanner.onStyleLoaded(map, true);
      }}
      if (window.__drone3d) {{
        window.__drone3d.onStyleLoaded(map, true);
      }}
      isSwitching = false;
      scheduleHudUpdate(map);
    }});
  }}

  async function switchMode(targetMode, force = false) {{
    const map = window.__simMap;
    if (!map || isSwitching || (!force && targetMode === currentMode)) return;

    isSwitching = true;
    setActiveButtons(targetMode, true);

    try {{
      const freshStyle = await buildNavigation3DStyle(targetMode);
      map.setStyle(freshStyle, {{ diff: false }});
      currentMode = targetMode;
      document.body.classList.toggle("theme-dark", targetMode === "dark");
      document.body.classList.toggle("theme-light", targetMode === "light");
    }} catch (err) {{
      console.error("Gagal mengganti mode Navigation 3D:", err);
      setActiveButtons(currentMode || "dark", false);
      isSwitching = false;
      return;
    }}

    map.once("style.load", () => {{
      if (typeof map.setProjection === "function") {{
        map.setProjection({{ type: "globe" }});
      }}
      if (typeof map.setLight === "function") {{
        if (currentMode === "dark") {{
          map.setLight({{ anchor: "viewport", color: "#F8FAFC", intensity: 0.45, position: [1.15, 210, 35] }});
        }} else {{
          map.setLight({{ anchor: "viewport", color: "#FFFFFF", intensity: 0.35, position: [1.15, 210, 35] }});
        }}
      }}
      syncGeoColorLayer(map);
      attachGroundHorizonFogLayer(map);
      if (window.__liveLayers) {{
        window.__liveLayers.onStyleLoaded(map, currentMode === "dark", false);
      }}
      if (window.__missionPlanner) {{
        window.__missionPlanner.onStyleLoaded(map, false);
        if (window.__pendingMission3DFocus) {{
          window.__pendingMission3DFocus = false;
          window.__missionPlanner.flyToMission3D(map);
        }}
      }}
      if (window.__drone3d) {{
        window.__drone3d.onStyleLoaded(map, false);
      }}
      isSwitching = false;
      setActiveButtons(currentMode, false);
      scheduleHudUpdate(map);
    }});
  }}

  window.__onSimMapReady = function(map) {{
    const targetDpr = Math.min(window.devicePixelRatio || 1, {MAX_DPR});
    if (typeof map.setPixelRatio === "function") {{
      map.setPixelRatio(targetDpr);
    }}
    // Smooth scroll zoom rate ala Mapbox / FireMap.live
    if (map.scrollZoom && typeof map.scrollZoom.setWheelZoomRate === "function") {{
      map.scrollZoom.setWheelZoomRate(1 / 300);
    }}

    map.on("mousemove", (e) => {{
      cursorLat = e.lngLat.lat;
      cursorLon = e.lngLat.lng;
      scheduleHudUpdate(map);
    }});

    map.on("move", () => {{
      if (!window.__drone3dActiveFlight) {{
        renderStarfield(map);
        scheduleHudUpdate(map);
      }}
    }});

    map.on("render", () => {{
      if (!window.__drone3dActiveFlight) {{
        renderStarfield(map);
      }}
    }});

    if (btnDark) btnDark.addEventListener("click", () => switchMode("dark"));
    if (btnLight) btnLight.addEventListener("click", () => switchMode("light"));
    if (btnGeoColor) {{
      btnGeoColor.addEventListener("click", () => {{
        geoColorEnabled = !geoColorEnabled;
        btnGeoColor.classList.toggle("active", geoColorEnabled);
        syncGeoColorLayer(map);
      }});
    }}

    // Top-center segmented pill: Home (3D Globe) | Mission (2D Plan Map)
    let activeViewMode = "3d";
    const modePill = document.getElementById("center-mode-pill");
    const tab3d = document.getElementById("tab-3d");
    const tabMission = document.getElementById("tab-mission");
    const mapOptsHome = document.getElementById("map-opts-home");
    const mapOptsMission = document.getElementById("map-opts-mission");

    function setViewMode(mode, opts = {{}}) {{
      const next = mode === "mission" ? "mission" : "3d";
      const prev = activeViewMode;
      activeViewMode = next;
      window.__activeViewMode = next;
      if (modePill) modePill.setAttribute("data-active", next);
      if (tab3d) {{
        tab3d.classList.toggle("active", next === "3d");
        tab3d.setAttribute("aria-selected", String(next === "3d"));
      }}
      if (tabMission) {{
        tabMission.classList.toggle("active", next === "mission");
        tabMission.setAttribute("aria-selected", String(next === "mission"));
      }}
      if (mapOptsHome) mapOptsHome.style.display = next === "3d" ? "" : "none";
      if (mapOptsMission) mapOptsMission.style.display = next === "mission" ? "" : "none";
      if (next === "mission" && typeof setOpenPanel === "function" && openPanel) {{
        setOpenPanel(null);
      }}
      document.body.classList.toggle("mission-active", next === "mission");

      if (prev !== next) {{
        const mapWrap = document.getElementById("pymaplibregl");
        if (next === "mission") {{
          savedHomeCam = {{
            center: map.getCenter(),
            zoom: map.getZoom(),
            pitch: map.getPitch(),
            bearing: map.getBearing()
          }};
          if (starCanvas) starCanvas.style.display = "none";
          if (mapWrap) mapWrap.style.filter = "none";
          if (map.dragRotate) map.dragRotate.disable();
          if (map.touchPitch) map.touchPitch.disable();
          if (typeof map.setMaxPitch === "function") map.setMaxPitch(0);
          requestAnimationFrame(() => {{
            map.resize();
            window.dispatchEvent(new Event("resize"));
          }});
          const targetCam = savedMissionCam || {{
            center: map.getZoom() < 7 ? [{SURABAYA_LON}, {SURABAYA_LAT}] : map.getCenter(),
            zoom: Math.max(map.getZoom(), 13)
          }};
          map.jumpTo({{
            center: targetCam.center,
            zoom: targetCam.zoom,
            pitch: 0,
            bearing: 0
          }});
          // Let compositor kick off smooth dock slide-out before heavy WebGL style swap
          setTimeout(() => {{
            if (activeViewMode === "mission") switchMissionMap(currentMissionMap, true);
          }}, 75);
        }} else {{
          savedMissionCam = {{
            center: map.getCenter(),
            zoom: map.getZoom()
          }};
          if (starCanvas) starCanvas.style.display = "block";
          if (typeof map.setMaxPitch === "function") map.setMaxPitch(85);
          if (map.dragRotate) map.dragRotate.enable();
          if (map.touchPitch) map.touchPitch.enable();
          requestAnimationFrame(() => {{
            map.resize();
            window.dispatchEvent(new Event("resize"));
          }});
          const mpState = window.__missionPlanner ? window.__missionPlanner.getState() : null;
          const hasRoute = !!(mpState && mpState.waypoints && mpState.waypoints.length > 0);
          if ((opts && opts.focusMission) || hasRoute) {{
            if (window.__missionPlanner && typeof window.__missionPlanner.syncTo3D === "function") {{
              window.__missionPlanner.syncTo3D();
            }}
            window.__pendingMission3DFocus = true;
          }} else if (savedHomeCam) {{
            map.jumpTo(savedHomeCam);
          }}
          setTimeout(() => {{
            if (activeViewMode === "3d") switchMode(currentMode || "dark", true);
          }}, 75);
          lastStarCamKey = "";
          renderStarfield(map);
        }}
      }} else if (next === "3d" && opts && opts.focusMission && window.__missionPlanner) {{
        window.__missionPlanner.flyToMission3D(map);
      }}
      if (window.__liveLayers && typeof window.__liveLayers.setMissionMode === "function") {{
        window.__liveLayers.setMissionMode(next === "mission");
      }}
      if (window.__missionPlanner) {{
        window.__missionPlanner.setMode(next);
      }}
      if (window.__drone3d) {{
        window.__drone3d.setMode(next);
      }}
      window.dispatchEvent(new CustomEvent("studio:viewmode", {{ detail: {{ mode: next }} }}));
    }}

    if (tab3d) {{
      tab3d.addEventListener("click", () => setViewMode("3d"));
      tab3d.addEventListener("mouseenter", () => modePill && modePill.setAttribute("data-hover", "3d"));
    }}
    if (tabMission) {{
      tabMission.addEventListener("click", () => setViewMode("mission"));
      tabMission.addEventListener("mouseenter", () => modePill && modePill.setAttribute("data-hover", "mission"));
    }}
    if (modePill) {{
      modePill.addEventListener("mouseleave", () => modePill.removeAttribute("data-hover"));
    }}

    // --- Left Liquid Glass Dock & Popover Controls ---
    const dockBtns = Array.from(document.querySelectorAll("#side-glass-dock .dock-btn[data-panel]"));
    const popoverEl = document.getElementById("dock-popover");
    let openPanel = null;

    function setOpenPanel(panelId) {{
      openPanel = openPanel === panelId ? null : panelId;
      dockBtns.forEach((b) => b.classList.toggle("open", b.getAttribute("data-panel") === openPanel));
      document.querySelectorAll("#dock-popover .pop-section").forEach((sec) => {{
        sec.classList.toggle("active", sec.id === `panel-${{openPanel}}`);
      }});
      if (popoverEl) {{
        popoverEl.classList.toggle("visible", !!openPanel);
      }}
    }}

    dockBtns.forEach((btn) => {{
      btn.addEventListener("click", (e) => {{
        e.stopPropagation();
        setOpenPanel(btn.getAttribute("data-panel"));
      }});
    }});

    document.addEventListener("click", (e) => {{
      if (!openPanel) return;
      const t = e.target;
      if (popoverEl && popoverEl.contains(t)) return;
      if (t && t.closest && t.closest("#side-glass-dock")) return;
      setOpenPanel(null);
    }});

    // Map Panel bindings (Home 3D + Mission 2D)
    document.querySelectorAll("[data-theme]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const theme = btn.getAttribute("data-theme") || "dark";
        document.querySelectorAll("[data-theme]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-theme") === theme);
        }});
        switchMode(theme);
      }});
    }});

    document.querySelectorAll("[data-mission-map]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const provider = btn.getAttribute("data-mission-map") || "google_hybrid";
        switchMissionMap(provider);
      }});
    }});

    const swGeoColor = document.getElementById("sw-geocolor");
    if (swGeoColor) {{
      swGeoColor.addEventListener("click", () => {{
        geoColorEnabled = !geoColorEnabled;
        swGeoColor.classList.toggle("on", geoColorEnabled);
        syncGeoColorLayer(map);
      }});
    }}

    // Satellite Panel bindings
    const swGnss = document.getElementById("sw-gnss");
    if (swGnss) {{
      swGnss.addEventListener("click", () => {{
        const next = !swGnss.classList.contains("on");
        swGnss.classList.toggle("on", next);
        if (window.__liveLayers) window.__liveLayers.setGnssEnabled(next);
      }});
    }}

    document.querySelectorAll("[data-gnss-const]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const val = btn.getAttribute("data-gnss-const") || "ALL";
        document.querySelectorAll("[data-gnss-const]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-gnss-const") === val);
        }});
        if (window.__liveLayers) window.__liveLayers.setConstellation(val);
      }});
    }});

    document.querySelectorAll("[data-track-mode]").forEach((btn) => {{
      btn.addEventListener("click", () => {{
        const mode = btn.getAttribute("data-track-mode") || "arc";
        document.querySelectorAll("[data-track-mode]").forEach((b) => {{
          b.classList.toggle("active", b.getAttribute("data-track-mode") === mode);
        }});
        if (window.__liveLayers) window.__liveLayers.setTrackMode(mode);
      }});
    }});

    // Wind Panel bindings
    const swWind = document.getElementById("sw-wind");
    if (swWind) {{
      swWind.addEventListener("click", () => {{
        const next = !swWind.classList.contains("on");
        swWind.classList.toggle("on", next);
        if (window.__liveLayers) window.__liveLayers.setWindEnabled(next);
      }});
    }}

    // Live Telemetry -> update Angin & Satellite popover readouts
    window.addEventListener("studio:telemetry", (ev) => {{
      const d = ev.detail || {{}};
      const gnssSub = document.getElementById("pop-gnss-sub");
      if (gnssSub && typeof d.gnssActiveCount === "number") {{
        gnssSub.textContent = d.gnssEnabled
          ? `${{d.gnssActiveCount}} satellites (${{d.constellation}}) · ${{d.utc}} UTC`
          : "Disabled";
      }}
      if (d.wind) {{
        const w = d.wind;
        const spdEl = document.getElementById("pop-wind-spd");
        const kmhEl = document.getElementById("pop-wind-kmh");
        const dirEl = document.getElementById("pop-wind-dir");
        const gstEl = document.getElementById("pop-wind-gust");
        if (spdEl) spdEl.textContent = `${{w.speedMs.toFixed(1)}} m/s`;
        if (kmhEl) kmhEl.textContent = `${{w.speedKmh.toFixed(1)}} km/h`;
        if (dirEl) dirEl.textContent = `${{w.dirDeg.toFixed(0)}}° ${{w.cardinal}}`;
        if (gstEl) gstEl.textContent = `Gust ${{w.gustMs.toFixed(1)}} m/s`;
      }}
    }});

    // --- Cinematic Start Screen (Live Interactive Globe, 60 FPS GPU-composited exit) ---
    let introActive = true;
    let userDraggingGlobe = false;
    let idleSpinRaf = 0;
    let lastSpinTs = 0;

    function tickIdleGlobe(ts) {{
      if (!introActive) return;
      if (lastSpinTs && !userDraggingGlobe && !map.isMoving()) {{
        const dt = Math.min(0.05, (ts - lastSpinTs) / 1000);
        const c = map.getCenter();
        map.jumpTo({{ center: [c.lng + dt * 2.1, c.lat] }});
      }}
      lastSpinTs = ts;
      idleSpinRaf = requestAnimationFrame(tickIdleGlobe);
    }}
    map.on("mousedown", () => {{ userDraggingGlobe = true; }});
    map.on("touchstart", () => {{ userDraggingGlobe = true; }});
    map.on("mouseup", () => {{ userDraggingGlobe = false; }});
    map.on("touchend", () => {{ userDraggingGlobe = false; }});
    idleSpinRaf = requestAnimationFrame(tickIdleGlobe);

    function enterStudio() {{
      if (!introActive) return;
      introActive = false;
      if (idleSpinRaf) cancelAnimationFrame(idleSpinRaf);

      const overlay = document.getElementById("intro-overlay");
      if (overlay) {{
        overlay.classList.add("leaving");
        setTimeout(() => overlay.classList.add("hidden"), 410);
      }}

      // Pure GPU translate3d + opacity reveal (zero blur-filter stalls)
      requestAnimationFrame(() => {{
        document.body.classList.remove("intro-active");
        document.body.classList.add("app-entered");

        const z = map.getZoom();
        if (z < 3.4) {{
          map.easeTo({{
            zoom: Math.max(z, 2.95),
            pitch: Math.max(map.getPitch(), 34),
            duration: 580,
            easing: (t) => 1 - Math.pow(1 - t, 3)
          }});
        }}
      }});

      // Stage Wind & GNSS activation AFTER UI & camera transitions finish (prevents SGP4 frame hitch!)
      setTimeout(() => {{
        if (swWind) swWind.classList.add("on");
        if (window.__liveLayers) window.__liveLayers.setWindEnabled(true);
      }}, 640);
      setTimeout(() => {{
        if (swGnss) swGnss.classList.add("on");
        if (window.__liveLayers) window.__liveLayers.setGnssEnabled(true);
      }}, 760);
    }}

    const btnSimulate = document.getElementById("btn-start-simulate");
    if (btnSimulate) {{
      btnSimulate.addEventListener("pointerdown", () => {{
        if (idleSpinRaf) cancelAnimationFrame(idleSpinRaf);
      }});
      btnSimulate.addEventListener("click", enterStudio);
    }}

    // API bersih untuk sistem menu baru
    window.__studioApi = {{
      enterStudio,
      setViewMode,
      getViewMode: () => activeViewMode,
      setTheme: (mode) => switchMode(mode),
      getTheme: () => currentMode || "dark",
      setMissionMap: (provider) => switchMissionMap(provider),
      getMissionMap: () => currentMissionMap,
      setGeoColor: (enabled) => {{
        geoColorEnabled = !!enabled;
        syncGeoColorLayer(map);
      }},
      getGeoColor: () => geoColorEnabled,
      getCamera: () => ({{
        lat: cursorLat,
        lon: cursorLon,
        center: map.getCenter(),
        pitch: map.getPitch(),
        bearing: map.getBearing(),
        zoom: map.getZoom()
      }})
    }};

    renderStarfield(map);
    scheduleHudUpdate(map);
    if (window.__liveLayers) {{
      window.__liveLayers.init(map);
    }}
    if (window.__missionPlanner) {{
      window.__missionPlanner.init(map);
    }}
    if (window.__drone3d) {{
      if (typeof map.setMaxPitch === "function") map.setMaxPitch(85);
      window.__drone3d.init(map);
    }}

    // Wire optional Google Places API Key input inside Map popover
    const gKeyInput = document.getElementById("inp-google-key");
    const gKeyBtn = document.getElementById("btn-save-gkey");
    const gKeyStatus = document.getElementById("pop-gkey-status");
    async function refreshGoogleKeyStatus() {{
      try {{
        const r = await fetch("/api/settings/google-key");
        const d = await r.json();
        if (gKeyStatus) {{
          gKeyStatus.textContent = d && d.hasKey
            ? "Connected · Live Google Places POI & category logos active"
            : "Local OSM POI active · Paste Google Maps API key for full Google Places data";
        }}
      }} catch (_e) {{}}
    }}
    refreshGoogleKeyStatus();
    if (gKeyBtn && gKeyInput) {{
      gKeyBtn.addEventListener("click", async () => {{
        try {{
          const r = await fetch("/api/settings/google-key", {{
            method: "POST",
            headers: {{ "Content-Type": "application/json" }},
            body: JSON.stringify({{ apiKey: gKeyInput.value.trim() }})
          }});
          const d = await r.json();
          gKeyInput.value = "";
          if (gKeyStatus) {{
            gKeyStatus.textContent = d && d.hasKey
              ? "Saved · Google Places POI active on next flight refresh!"
              : "Cleared · Switched back to Local OSM POI tiles";
          }}
          if (window.__drone3d && typeof window.__drone3d.refreshPois === "function") {{
            window.__drone3d.refreshPois();
          }}
        }} catch (_e) {{}}
      }});
    }}

    switchMode("dark");
  }};
}})();
</script>
"""

    patched_html = patched_html.replace("</head>", ui_css + "\n</head>", 1)
    if "</head>" not in patched_html:
        patched_html = patched_html.replace("<style>", ui_css + "\n<style>", 1)

    patched_html = patched_html.replace(
        '<div id="pymaplibregl"',
        ui_markup_and_script + '\n<div id="pymaplibregl"',
        1,
    )
    # Fix upstream MapLibre GL JS v5.3.1 bugs at high pitch / high zoom (Chase & FPV 3D):
    # 1) Road-line labels pushing null glyphs into `q` when crossing behind the near plane.
    # 2) _updateRetainedTiles indexing z[0].key when S.children(maxzoom) is empty at z>=19.
    patched_html = patched_html.replace(
        "for(let ee of q)s.ao(T,ee.point,ee.angle);return{}",
        "if(q.some(g=>!g))return{notEnoughRoom:!0};for(let ee of q)s.ao(T,ee.point,ee.angle);return{}",
        1,
    )
    patched_html = patched_html.replace(
        "if(i+1>this._source.maxzoom){let z=S.children(this._source.maxzoom)[0],N=this.getTile(z);if(N&&N.hasData()){l[z.key]=z;continue}}else{let z=S.children(this._source.maxzoom);if(l[z[0].key]&&l[z[1].key]&&l[z[2].key]&&l[z[3].key])continue}",
        "if(i+1>this._source.maxzoom){let z=S.children(this._source.maxzoom)[0],N=z&&this.getTile(z);if(N&&N.hasData()){l[z.key]=z;continue}}else{let z=S.children(this._source.maxzoom);if(z.length===4&&l[z[0].key]&&l[z[1].key]&&l[z[2].key]&&l[z[3].key])continue}",
        1,
    )
    return patched_html


class _StudioHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, format: str, *args) -> None:
        return

    def _send_json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload).encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        except (ConnectionAbortedError, BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        cache_dir = Path(self.directory) / "cache"

        if parsed.path in ("/api/sprite/ofm@2x.json", "/api/sprite/ofm@2x.png"):
            fname = parsed.path.rsplit("/", 1)[-1]
            ctype = "application/json; charset=utf-8" if fname.endswith(".json") else "image/png"
            local_file = cache_dir / fname
            try:
                if not local_file.exists() or local_file.stat().st_size == 0:
                    cache_dir.mkdir(parents=True, exist_ok=True)
                    remote_url = f"{OPENFREEMAP_SPRITE_URL}@2x.{'json' if fname.endswith('.json') else 'png'}"
                    req = urllib.request.Request(remote_url, headers={"User-Agent": "AntiJamSpoofStudio/1.0"})
                    with urllib.request.urlopen(req, timeout=15) as resp:
                        raw = resp.read()
                    local_file.write_bytes(raw)
                body = local_file.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "public, max-age=86400")
                self.end_headers()
                self.wfile.write(body)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/gnss":
            try:
                data = data_feeds.get_gnss_tle_payload(cache_dir)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/wind/grid":
            try:
                data = data_feeds.get_global_wind_grid(cache_dir)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/wind/point":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                lat = float(qs.get("lat", [str(SURABAYA_LAT)])[0])
                lon = float(qs.get("lon", [str(SURABAYA_LON)])[0])
                data = data_feeds.get_point_wind(lat, lon)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=502)
            return

        if parsed.path == "/api/mission/load":
            try:
                data = mission_io.load_active_mission()
                self._send_json({"ok": True, "mission": data})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=500)
            return

        if parsed.path == "/api/elevation":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                lat = float(qs.get("lat", [str(SURABAYA_LAT)])[0])
                lon = float(qs.get("lon", [str(SURABAYA_LON)])[0])
                elev = mission_io.get_elevation_asl(lat, lon)
                self._send_json({"ok": True, "lat": lat, "lon": lon, "elevation_m": elev})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/pois/nearby":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                lat = float(qs.get("lat", [str(SURABAYA_LAT)])[0])
                lon = float(qs.get("lon", [str(SURABAYA_LON)])[0])
                rad = float(qs.get("radius", ["220"])[0])
                data = data_feeds.get_nearby_google_pois(cache_dir, lat, lon, rad)
                self._send_json(data)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc), "places": []}, status=400)
            return

        if parsed.path == "/api/settings/google-key":
            has_key = bool(data_feeds.get_google_places_key(cache_dir))
            self._send_json({"ok": True, "hasKey": has_key})
            return

        super().do_GET()

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        cache_dir = Path(self.directory) / "cache"
        content_len = int(self.headers.get("Content-Length", "0") or "0")
        if content_len > 64 * 1024 * 1024:
            self._send_json({"ok": False, "error": "File size exceeds 64 MB limit."}, status=413)
            return
        raw_body = self.rfile.read(content_len) if content_len > 0 else b""

        if parsed.path == "/api/settings/google-key":
            try:
                body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                has_key = data_feeds.save_google_places_key(cache_dir, str(body.get("apiKey") or ""))
                self._send_json({"ok": True, "hasKey": has_key})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/elevation/batch":
            try:
                body = json.loads(raw_body.decode("utf-8"))
                pts = body.get("points", [])
                elevs = mission_io.get_elevations_batch(pts)
                self._send_json({"ok": True, "elevations_m": elevs})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/mission/save":
            try:
                payload = json.loads(raw_body.decode("utf-8"))
                mission_io.save_active_mission(payload)
                self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        if parsed.path == "/api/mission/parse":
            try:
                qs = urllib.parse.parse_qs(parsed.query)
                filename = (qs.get("filename", ["mission.waypoints"])[0] or "").lower()
                if filename.endswith(".ulg"):
                    result = mission_io.parse_ulg_bytes(raw_body)
                else:
                    text = raw_body.decode("utf-8-sig", errors="replace")
                    result = mission_io.parse_waypoints_text(text)
                self._send_json({"ok": True, "mission": result})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, status=400)
            return

        self._send_json({"ok": False, "error": "Endpoint not found."}, status=404)


def start_local_server(directory: Path) -> tuple[http.server.ThreadingHTTPServer, int]:
    """Jalankan HTTP server lokal ringan (localhost only) + API live GNSS & Wind."""
    handler = functools.partial(_StudioHandler, directory=str(directory))
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, port


def launch_browser_app_fallback(url: str) -> None:
    """Fallback ringan: buka Microsoft Edge / Chrome dalam app mode jika pywebview gagal."""
    candidates = [
        shutil.which("msedge"),
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        shutil.which("chrome"),
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    ]
    for exe in candidates:
        if exe and os.path.exists(exe):
            subprocess.Popen([exe, f"--app={url}", "--window-size=1280,780"])
            return
    webbrowser.open(url)


def _acquire_storage_lock(storage_dir: Path):
    """Cegah error WebView2 0x800700AA bila 2 jendela dibuka bersamaan."""
    lock_path = storage_dir / ".instance.lock"
    fh = open(lock_path, "a+b")
    try:
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(fh.fileno(), msvcrt.LK_NBLCK, 1)
        return fh
    except OSError:
        fh.close()
        return None


def main() -> None:
    app_dir = Path(__file__).resolve().parent
    cache_dir = app_dir / "cache"
    webview_storage = cache_dir / "webview_cache"
    webview_storage.mkdir(parents=True, exist_ok=True)
    lock_fh = _acquire_storage_lock(webview_storage)

    # Pre-cache style JSON lokal agar startup & switch Dark<->Light instan
    ensure_cached_styles(cache_dir)

    html_path = app_dir / "index.html"
    html_content = build_map_html()
    html_path.write_text(html_content, encoding="utf-8")

    server, port = start_local_server(app_dir)
    url = f"http://127.0.0.1:{port}/index.html"
    print(f"[studio] Globe Navigation 3D WGS-84 siap di {url}")

    try:
        import webview

        webview.create_window(
            title="Navigation 3D Globe — WGS-84",
            url=url,
            width=1280,
            height=780,
            resizable=True,
            background_color="#303542",
        )
        # private_mode=False + storage_path saat folder cache bebas; fallback aman jika sedang dipakai instance lain
        if lock_fh is not None:
            webview.start(
                gui="edgechromium",
                debug=False,
                private_mode=False,
                storage_path=str(webview_storage),
            )
        else:
            webview.start(
                gui="edgechromium",
                debug=False,
                private_mode=True,
            )
    except Exception as exc:
        print(f"[studio] PyWebView tidak tersedia ({exc}), memakai browser app mode...")
        launch_browser_app_fallback(url)
        try:
            input("Tekan Enter untuk menghentikan server lokal...")
        except EOFError:
            pass
    finally:
        server.shutdown()
        if lock_fh is not None:
            try:
                lock_fh.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
