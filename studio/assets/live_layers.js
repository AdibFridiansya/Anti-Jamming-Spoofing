/*
 * Live Wind Particles (Open-Meteo GFS) + Real-Time GNSS Satellites & Orbit Tracks (CelesTrak + SGP4)
 * Strictly GNSS ONLY (GPS, GLONASS, Galileo, BeiDou) — VRAM-safe Canvas 2D + lightweight MapLibre GeoJSON.
 */
(() => {
  const CONSTELLATION_COLORS = {
    GPS: "#22d3ee",
    GLONASS: "#34d399",
    Galileo: "#a78bfa",
    BeiDou: "#fbbf24",
  };

  const state = {
    map: null,
    isDark: true,
    isMissionMode: false,
    windEnabled: false,
    gnssEnabled: false,
    constellationFilter: "ALL", // ALL | GPS | GLONASS | Galileo | BeiDou
    trackMode: "arc",           // arc (±60m) | full (12h) | off
    selectedNorad: null,
    satRecords: [],             // { name, shortName, noradId, constellation, satrec }
    satMeta: null,
    windGrid: null,
    pointWind: null,
    lastTrackBuildMs: 0,
    lastWindFetchKey: "",
    windFetchTimer: null,
  };

  // --- DOM refs (injected by app.py) ---
  let windCanvas = null;
  let windCtx = null;
  let windW = 1, windH = 1, windDpr = 1;
  let windRafId = 0;
  let windLastFrame = 0;
  let windPausedForMove = false;
  let windResumeTimer = null;

  // =========================================================================
  // 1) LIVE WIND PARTICLE SYSTEM (Open-Meteo Global Vector Grid, Canvas 2D)
  // =========================================================================
  const WIND_PARTICLE_COUNT = 300;
  // Float64Array wajib agar presisi koordinat tetap akurat hingga zoom kota z=20 (Float32 membeku di z>=16!)
  const pLon = new Float64Array(WIND_PARTICLE_COUNT);
  const pLat = new Float64Array(WIND_PARTICLE_COUNT);
  const pAge = new Float32Array(WIND_PARTICLE_COUNT);
  const pMaxAge = new Float32Array(WIND_PARTICLE_COUNT);
  const pPrevX = new Float32Array(WIND_PARTICLE_COUNT);
  const pPrevY = new Float32Array(WIND_PARTICLE_COUNT);
  const pHasPrev = new Uint8Array(WIND_PARTICLE_COUNT);

  function sampleWindUV(lon, lat) {
    const g = state.windGrid;
    if (!g || !g.lats || !g.lons || !g.u) return null;

    const lats = g.lats; // [-60, -40, ..., 60]
    const lons = g.lons; // [-180, -160, ..., 160]
    const nLat = lats.length;
    const nLon = lons.length;

    const latClamped = Math.max(lats[0], Math.min(lats[nLat - 1], lat));
    let lonNorm = ((lon + 180) % 360 + 360) % 360 - 180; // [-180, 180)

    const latStep = lats[1] - lats[0];
    const lonStep = lons[1] - lons[0];

    const fRow = (latClamped - lats[0]) / latStep;
    const r0 = Math.min(nLat - 2, Math.max(0, Math.floor(fRow)));
    const r1 = r0 + 1;
    const ty = fRow - r0;

    const fCol = (lonNorm - lons[0]) / lonStep;
    const c0 = ((Math.floor(fCol) % nLon) + nLon) % nLon;
    const c1 = (c0 + 1) % nLon;
    const tx = fCol - Math.floor(fCol);

    const i00 = r0 * nLon + c0;
    const i10 = r0 * nLon + c1;
    const i01 = r1 * nLon + c0;
    const i11 = r1 * nLon + c1;

    const u0 = g.u[i00] * (1 - tx) + g.u[i10] * tx;
    const u1 = g.u[i01] * (1 - tx) + g.u[i11] * tx;
    const v0 = g.v[i00] * (1 - tx) + g.v[i10] * tx;
    const v1 = g.v[i01] * (1 - tx) + g.v[i11] * tx;

    const u = u0 * (1 - ty) + u1 * ty;
    const v = v0 * (1 - ty) + v1 * ty;
    const speed = Math.hypot(u, v);
    return { u, v, speed };
  }

  function isOnFrontHemisphere(lonDeg, latDeg, camCenter) {
    const DEG = Math.PI / 180;
    const lat1 = latDeg * DEG, lon1 = lonDeg * DEG;
    const lat2 = camCenter.lat * DEG, lon2 = camCenter.lng * DEG;
    const dot =
      Math.sin(lat1) * Math.sin(lat2) +
      Math.cos(lat1) * Math.cos(lat2) * Math.cos(lon1 - lon2);
    return dot > 0.14;
  }

  function respawnParticle(i, map) {
    const zoom = map.getZoom();
    if (zoom < 4.5) {
      // Spawn merata di hemisfer depan Bola Bumi yang menghadap kamera
      const c = map.getCenter();
      for (let tries = 0; tries < 8; tries++) {
        const dLon = (Math.random() - 0.5) * 160;
        const dLat = (Math.random() - 0.5) * 130;
        let lon = c.lng + dLon;
        lon = ((lon + 180) % 360 + 360) % 360 - 180;
        const lat = Math.max(-72, Math.min(72, c.lat + dLat));
        if (isOnFrontHemisphere(lon, lat, c)) {
          pLon[i] = lon;
          pLat[i] = lat;
          break;
        }
      }
    } else {
      // Spawn langsung dalam ruang layar (screen-space unproject) di bawah garis horizon agar aman di pitch tinggi (FPV/Chase 3D)
      const pitch = typeof map.getPitch === "function" ? map.getPitch() : 0;
      const minY = pitch > 55 ? windH * 0.34 : 0;
      const rx = Math.random() * windW;
      const ry = minY + Math.random() * Math.max(10, windH - minY);
      let ll = null;
      try {
        ll = map.unproject([rx, ry]);
      } catch (_e) {
        ll = null;
      }
      if (ll && Number.isFinite(ll.lng) && Number.isFinite(ll.lat) && Math.abs(ll.lat) <= 78) {
        pLon[i] = ll.lng;
        pLat[i] = ll.lat;
      } else {
        const b = map.getBounds();
        pLon[i] = b.getWest() + Math.random() * (b.getEast() - b.getWest());
        pLat[i] = Math.max(-75, b.getSouth()) + Math.random() * (Math.min(75, b.getNorth()) - Math.max(-75, b.getSouth()));
      }
    }
    pAge[i] = 0;
    pMaxAge[i] = 65 + Math.random() * 85;
    pHasPrev[i] = 0;
  }

  function clearWindCanvas() {
    if (!windCtx) return;
    windCtx.clearRect(0, 0, windW, windH);
    pHasPrev.fill(0);
  }

  function resizeWindCanvas() {
    if (!windCanvas || !windCtx) return;
    windDpr = Math.min(window.devicePixelRatio || 1, 1.25);
    windW = Math.max(1, windCanvas.clientWidth || window.innerWidth);
    windH = Math.max(1, windCanvas.clientHeight || window.innerHeight);
    windCanvas.width = Math.floor(windW * windDpr);
    windCanvas.height = Math.floor(windH * windDpr);
    windCtx.setTransform(windDpr, 0, 0, windDpr, 0, 0);
    clearWindCanvas();
  }

  function stepWindAnimation(ts) {
    windRafId = requestAnimationFrame(stepWindAnimation);
    if (
      state.isMissionMode ||
      !state.windEnabled ||
      !state.map ||
      !state.windGrid ||
      !windCtx ||
      windPausedForMove ||
      (window.__drone3dActiveFlight && state.map.getZoom() >= 12)
    ) {
      return;
    }
    // Batasi 30 FPS agar hemat CPU/GPU di laptop VRAM 500 MB
    if (ts - windLastFrame < 33) return;
    windLastFrame = ts;

    const map = state.map;
    const zoom = map.getZoom();
    const camCenter = map.getCenter();
    const globeMode = zoom < 5.5;

    // Fade jejak angin perlahan (ekor halus & tenang seperti FireMap.live)
    windCtx.save();
    windCtx.globalCompositeOperation = "destination-out";
    windCtx.fillStyle = "rgba(0, 0, 0, 0.085)";
    windCtx.fillRect(0, 0, windW, windH);
    windCtx.restore();

    // Kecepatan visual tenang & konsisten di semua level zoom (dari Globe z=2 sampai jalan kota z=20)
    const degScale = (zoom >= 11 ? 0.14 : 0.085) / Math.pow(2, zoom);

    windCtx.lineCap = "round";
    windCtx.lineWidth = zoom < 5 ? 1.25 : zoom >= 14 ? 1.75 : 1.5;

    // Pada zoom kota (z>=10), gunakan data angin lokal pointWind jika tersedia agar arah & kecepatannya akurat lokal
    let localU = null, localV = null, localSpd = 0;
    if (zoom >= 10 && state.pointWind && Number.isFinite(state.pointWind.speed_ms) && Number.isFinite(state.pointWind.dir_deg)) {
      localSpd = state.pointWind.speed_ms;
      // Konvensi meteorologi: dir_deg = arah DARI mana angin bertiup -> aliran MENUJU dir_deg + 180
      const flowRad = ((state.pointWind.dir_deg + 180) * Math.PI) / 180;
      localU = localSpd * Math.sin(flowRad);
      localV = localSpd * Math.cos(flowRad);
    }

    for (let i = 0; i < WIND_PARTICLE_COUNT; i++) {
      pAge[i] += 1;
      if (pAge[i] > pMaxAge[i]) {
        respawnParticle(i, map);
        continue;
      }

      const lon = pLon[i];
      const lat = pLat[i];

      if (globeMode && !isOnFrontHemisphere(lon, lat, camCenter)) {
        respawnParticle(i, map);
        continue;
      }

      let vec;
      if (localU !== null) {
        vec = { u: localU, v: localV, speed: localSpd };
      } else {
        vec = sampleWindUV(lon, lat);
      }
      if (!vec || vec.speed < 0.02) {
        respawnParticle(i, map);
        continue;
      }

      const pt = map.project([lon, lat]);
      const sx = pt.x;
      const sy = pt.y;

      if (sx < -20 || sx > windW + 20 || sy < -20 || sy > windH + 20 || Number.isNaN(sx) || Number.isNaN(sy)) {
        respawnParticle(i, map);
        continue;
      }

      if (pHasPrev[i]) {
        const dx = sx - pPrevX[i];
        const dy = sy - pPrevY[i];
        const distSq = dx * dx + dy * dy;
        // Cegah garis melompat lintas antimeridian / tepi bola, tetap gambar angin pelan (1 m/s) dengan halus
        if (distSq > 0.004 && distSq < 3600) {
          const lifeFade = Math.sin((pAge[i] / pMaxAge[i]) * Math.PI);
          const spdNorm = Math.min(1, vec.speed / 14);
          const alpha = (0.34 + 0.52 * spdNorm) * lifeFade;
          if (state.isDark) {
            windCtx.strokeStyle =
              vec.speed > 10
                ? `rgba(125, 211, 252, ${alpha.toFixed(2)})`
                : `rgba(226, 238, 248, ${alpha.toFixed(2)})`;
          } else {
            windCtx.strokeStyle =
              vec.speed > 10
                ? `rgba(2, 132, 199, ${alpha.toFixed(2)})`
                : `rgba(30, 58, 95, ${(alpha * 0.85).toFixed(2)})`;
          }
          windCtx.beginPath();
          windCtx.moveTo(pPrevX[i], pPrevY[i]);
          windCtx.lineTo(sx, sy);
          windCtx.stroke();
        }
      }

      pPrevX[i] = sx;
      pPrevY[i] = sy;
      pHasPrev[i] = 1;

      // Pastikan angin pelan (~1 m/s) tetap tampak mengalir halus pada arah aslinya
      const visBoost = vec.speed < 3.0 ? 3.0 / Math.max(vec.speed, 0.2) : 1.0;
      const cosLat = Math.max(0.25, Math.cos((lat * Math.PI) / 180));
      let nextLon = lon + (vec.u * visBoost * degScale) / cosLat;
      let nextLat = lat + vec.v * visBoost * degScale;
      if (nextLon > 180) nextLon -= 360;
      if (nextLon < -180) nextLon += 360;
      if (nextLat > 78 || nextLat < -78) {
        respawnParticle(i, map);
      } else {
        pLon[i] = nextLon;
        pLat[i] = nextLat;
      }
    }
  }

  async function loadWindGrid() {
    try {
      const resp = await fetch("./api/wind/grid");
      if (!resp.ok) return;
      state.windGrid = await resp.json();
      if (state.map) {
        for (let i = 0; i < WIND_PARTICLE_COUNT; i++) {
          respawnParticle(i, state.map);
          pAge[i] = Math.random() * pMaxAge[i];
        }
      }
    } catch (err) {
      console.error("Gagal memuat wind grid:", err);
    }
  }

  function schedulePointWindFetch(map) {
    if (!map) return;
    if (state.windFetchTimer) clearTimeout(state.windFetchTimer);
    state.windFetchTimer = setTimeout(async () => {
      const c = map.getCenter();
      const key = `${c.lat.toFixed(2)},${c.lng.toFixed(2)}`;
      if (key === state.lastWindFetchKey) return;
      state.lastWindFetchKey = key;
      try {
        const resp = await fetch(`./api/wind/point?lat=${c.lat.toFixed(4)}&lon=${c.lng.toFixed(4)}`);
        if (!resp.ok) return;
        state.pointWind = await resp.json();
        updateLiveTelemetryPill();
      } catch (_) {}
    }, 650);
  }

  // =========================================================================
  // 2) LIVE GNSS SATELLITES & ORBIT TRACKS (SGP4 via local satellite.min.js)
  // =========================================================================
  function createSatelliteIconImage(colorHex) {
    const size = 36;
    const c = document.createElement("canvas");
    c.width = size;
    c.height = size;
    const ctx = c.getContext("2d");
    const cx = size / 2;
    const cy = size / 2;

    // Soft halo
    const g = ctx.createRadialGradient(cx, cy, 2, cx, cy, 16);
    g.addColorStop(0, colorHex + "88");
    g.addColorStop(1, colorHex + "00");
    ctx.fillStyle = g;
    ctx.beginPath();
    ctx.arc(cx, cy, 16, 0, Math.PI * 2);
    ctx.fill();

    // Rotated mini satellite (solar panels + core bus, gaya FireMap.live)
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-Math.PI / 6);

    // Left & right solar wings
    ctx.fillStyle = "#1d4ed8";
    ctx.strokeStyle = colorHex;
    ctx.lineWidth = 1.2;
    ctx.fillRect(-13, -3.5, 8, 7);
    ctx.strokeRect(-13, -3.5, 8, 7);
    ctx.fillRect(5, -3.5, 8, 7);
    ctx.strokeRect(5, -3.5, 8, 7);

    // Panel grid lines
    ctx.strokeStyle = "rgba(255,255,255,0.45)";
    ctx.lineWidth = 0.7;
    ctx.beginPath();
    ctx.moveTo(-9, -3.5); ctx.lineTo(-9, 3.5);
    ctx.moveTo(9, -3.5);  ctx.lineTo(9, 3.5);
    ctx.stroke();

    // Central satellite bus
    ctx.fillStyle = "#f8fafc";
    ctx.strokeStyle = "#0f172a";
    ctx.lineWidth = 1.1;
    ctx.fillRect(-4, -4, 8, 8);
    ctx.strokeRect(-4, -4, 8, 8);

    // Constellation color indicator core
    ctx.fillStyle = colorHex;
    ctx.beginPath();
    ctx.arc(0, 0, 2.2, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();
    return ctx.getImageData(0, 0, size, size);
  }

  function makeShortSatLabel(name, constellation) {
    const prnMatch = name.match(/\((PRN\s*\d+|C\d+|E\d+|R\d+|\d+)\)/i);
    if (prnMatch) {
      const code = prnMatch[1].replace(/\s+/g, "");
      if (constellation === "GPS") return code.toUpperCase();
      if (constellation === "BeiDou") return `BDS-${code}`;
      if (constellation === "GLONASS") return `GLO-${code}`;
    }
    if (constellation === "Galileo") {
      const m = name.match(/GSAT(\d+)/i);
      if (m) return `GAL-${m[1]}`;
    }
    return name.slice(0, 12);
  }

  function propagateSatPoint(satrec, date) {
    const pv = satellite.propagate(satrec, date);
    if (!pv || !pv.position || !pv.velocity) return null;
    const gmst = satellite.gstime(date);
    const gd = satellite.eciToGeodetic(pv.position, gmst);
    const lon = satellite.degreesLong(gd.longitude);
    const lat = satellite.degreesLat(gd.latitude);
    const altKm = gd.height;
    if (!Number.isFinite(lon) || !Number.isFinite(lat) || !Number.isFinite(altKm)) {
      return null;
    }
    const velKmS = Math.hypot(pv.velocity.x, pv.velocity.y, pv.velocity.z);
    return { lon, lat, altKm, velKmS, eciPos: pv.position, gmst };
  }

  function computeLookAngles(eciPos, gmst, obsLatDeg, obsLonDeg) {
    const obsGd = {
      longitude: satellite.degreesToRadians(obsLonDeg),
      latitude: satellite.degreesToRadians(obsLatDeg),
      height: 0.02,
    };
    const ecf = satellite.eciToEcf(eciPos, gmst);
    const look = satellite.ecfToLookAngles(obsGd, ecf);
    return {
      azDeg: (look.azimuth * 180) / Math.PI,
      elDeg: (look.elevation * 180) / Math.PI,
      rangeKm: look.rangeSat,
    };
  }

  function splitAntimeridian(coords) {
    if (coords.length < 2) return [];
    const segments = [];
    let current = [coords[0]];
    for (let i = 1; i < coords.length; i++) {
      const prev = coords[i - 1];
      const curr = coords[i];
      if (Math.abs(curr[0] - prev[0]) > 180) {
        if (current.length >= 2) segments.push(current);
        current = [curr];
      } else {
        current.push(curr);
      }
    }
    if (current.length >= 2) segments.push(current);
    return segments;
  }

  function buildTrackSegments(satrec, nowMs, halfSpanMin, stepMin) {
    const pts = [];
    for (let m = -halfSpanMin; m <= halfSpanMin; m += stepMin) {
      const d = new Date(nowMs + m * 60000);
      const res = propagateSatPoint(satrec, d);
      if (res) pts.push([res.lon, res.lat]);
    }
    return splitAntimeridian(pts);
  }

  function getFilteredSatRecords() {
    if (state.constellationFilter === "ALL") return state.satRecords;
    return state.satRecords.filter((s) => s.constellation === state.constellationFilter);
  }

  function attachGnssLayersToMap(map) {
    if (!map) return;

    // 1) Daftarkan 4 icon satelit GNSS custom
    for (const [constName, colorHex] of Object.entries(CONSTELLATION_COLORS)) {
      const iconId = `sat-icon-${constName}`;
      if (!map.hasImage(iconId)) {
        map.addImage(iconId, createSatelliteIconImage(colorHex), { pixelRatio: 2 });
      }
    }

    // 2) Source lintasan orbit GNSS
    if (!map.getSource("gnss-tracks")) {
      map.addSource("gnss-tracks", {
        type: "geojson",
        data: { type: "FeatureCollection", features: [] },
      });
    }
    if (!map.getLayer("gnss-tracks-line")) {
      map.addLayer({
        id: "gnss-tracks-line",
        type: "line",
        source: "gnss-tracks",
        filter: ["!=", ["get", "selected"], true],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 1.35,
          "line-opacity": state.isDark ? 0.52 : 0.62,
        },
      });
    }
    if (!map.getLayer("gnss-track-selected")) {
      map.addLayer({
        id: "gnss-track-selected",
        type: "line",
        source: "gnss-tracks",
        filter: ["==", ["get", "selected"], true],
        layout: {
          "line-cap": "round",
          "line-join": "round",
        },
        paint: {
          "line-color": ["get", "color"],
          "line-width": 2.4,
          "line-opacity": 0.95,
        },
      });
    }

    // 3) Source titik satelit GNSS real-time
    if (!map.getSource("gnss-sats")) {
      map.addSource("gnss-sats", {
        type: "geojson",
        data: { type: "FeatureCollection", features: [] },
      });
    }
    if (!map.getLayer("gnss-sat-selected-ring")) {
      map.addLayer({
        id: "gnss-sat-selected-ring",
        type: "circle",
        source: "gnss-sats",
        filter: ["==", ["get", "selected"], true],
        paint: {
          "circle-radius": 16,
          "circle-color": "rgba(34, 211, 238, 0.14)",
          "circle-stroke-color": ["get", "color"],
          "circle-stroke-width": 2,
        },
      });
    }
    if (!map.getLayer("gnss-sats-symbol")) {
      map.addLayer({
        id: "gnss-sats-symbol",
        type: "symbol",
        source: "gnss-sats",
        layout: {
          "icon-image": ["concat", "sat-icon-", ["get", "constellation"]],
          "icon-size": ["case", ["==", ["get", "selected"], true], 1.35, 0.95],
          "icon-allow-overlap": true,
          "icon-ignore-placement": true,
          "text-field": ["get", "shortName"],
          "text-font": ["Noto Sans Bold"],
          "text-size": 10,
          "text-offset": [0, 1.35],
          "text-anchor": "top",
          "text-optional": true,
        },
        paint: {
          "text-color": state.isDark ? "#e2e8f0" : "#0f172a",
          "text-halo-color": state.isDark ? "#0f172a" : "#ffffff",
          "text-halo-width": 1.2,
        },
      });
    }

    syncGnssVisibility(map);
    updateGnssPositions(true);
  }

  function syncGnssVisibility(map) {
    if (!map) return;
    const vis = !state.isMissionMode && state.gnssEnabled ? "visible" : "none";
    for (const id of [
      "gnss-tracks-line",
      "gnss-track-selected",
      "gnss-sat-selected-ring",
      "gnss-sats-symbol",
    ]) {
      if (map.getLayer(id)) {
        map.setLayoutProperty(id, "visibility", vis);
      }
    }
  }

  function updateGnssPositions(forceRebuildTracks = false) {
    const map = state.map;
    if (!map || state.isMissionMode || !state.satRecords.length) return;

    const satSrc = map.getSource("gnss-sats");
    const trkSrc = map.getSource("gnss-tracks");
    if (!satSrc || !trkSrc) return;

    if (!state.gnssEnabled) {
      updateLiveTelemetryPill();
      return;
    }

    const now = new Date();
    const nowMs = now.getTime();
    const filtered = getFilteredSatRecords();
    const camCenter = map.getCenter();

    const satFeatures = [];
    let selectedDetail = null;

    for (let i = 0; i < filtered.length; i++) {
      const s = filtered[i];
      const pos = propagateSatPoint(s.satrec, now);
      if (!pos) continue;

      const isSelected = state.selectedNorad === s.noradId;
      const color = CONSTELLATION_COLORS[s.constellation] || "#22d3ee";

      satFeatures.push({
        type: "Feature",
        properties: {
          noradId: s.noradId,
          name: s.name,
          shortName: s.shortName,
          constellation: s.constellation,
          color,
          selected: isSelected,
          lat: pos.lat,
          lon: pos.lon,
          altKm: pos.altKm,
          velKmS: pos.velKmS,
        },
        geometry: {
          type: "Point",
          coordinates: [pos.lon, pos.lat],
        },
      });

      if (isSelected) {
        const look = computeLookAngles(pos.eciPos, pos.gmst, camCenter.lat, camCenter.lng);
        selectedDetail = {
          ...s,
          color,
          ...pos,
          ...look,
          utcStr: now.toISOString().slice(11, 19) + " UTC",
        };
      }
    }

    satSrc.setData({ type: "FeatureCollection", features: satFeatures });

    // Bangun ulang lintasan orbit saat diminta atau tiap 30 detik (ringan & akurat)
    if (forceRebuildTracks || nowMs - state.lastTrackBuildMs > 30000) {
      state.lastTrackBuildMs = nowMs;
      const trackFeatures = [];

      if (state.trackMode !== "off") {
        const halfSpan = state.trackMode === "full" ? 360 : 55; // ±55 min busur / ±6 jam penuh
        const stepMin = state.trackMode === "full" ? 6 : 2.5;
        for (let i = 0; i < filtered.length; i++) {
          const s = filtered[i];
          if (s.noradId === state.selectedNorad) continue;
          const segs = buildTrackSegments(s.satrec, nowMs, halfSpan, stepMin);
          if (segs.length) {
            trackFeatures.push({
              type: "Feature",
              properties: {
                noradId: s.noradId,
                constellation: s.constellation,
                color: CONSTELLATION_COLORS[s.constellation] || "#22d3ee",
                selected: false,
              },
              geometry: {
                type: "MultiLineString",
                coordinates: segs,
              },
            });
          }
        }
      }

      // Satelit yang dipilih selalu menampilkan lintasan penuh 12 jam (±360 menit) terang
      if (state.selectedNorad) {
        const sel = state.satRecords.find((s) => s.noradId === state.selectedNorad);
        if (sel) {
          const segs = buildTrackSegments(sel.satrec, nowMs, 360, 6);
          if (segs.length) {
            trackFeatures.push({
              type: "Feature",
              properties: {
                noradId: sel.noradId,
                constellation: sel.constellation,
                color: CONSTELLATION_COLORS[sel.constellation] || "#22d3ee",
                selected: true,
              },
              geometry: {
                type: "MultiLineString",
                coordinates: segs,
              },
            });
          }
        }
      }

      trkSrc.setData({ type: "FeatureCollection", features: trackFeatures });
    }

    renderSelectedSatelliteCard(selectedDetail);
    updateLiveTelemetryPill();
  }

  async function loadGnssTles() {
    if (typeof satellite === "undefined") {
      console.error("satellite.js belum termuat!");
      return;
    }
    try {
      const resp = await fetch("./api/gnss");
      if (!resp.ok) return;
      const payload = await resp.json();
      state.satMeta = payload;

      const records = [];
      for (const s of payload.satellites || []) {
        try {
          const satrec = satellite.twoline2satrec(s.line1, s.line2);
          records.push({
            name: s.name,
            shortName: makeShortSatLabel(s.name, s.constellation),
            noradId: s.noradId,
            constellation: s.constellation,
            satrec,
          });
        } catch (_) {}
      }
      state.satRecords = records;
      updateGnssPositions(true);
    } catch (err) {
      console.error("Gagal memuat TLE GNSS:", err);
    }
  }

  // =========================================================================
  // 3) UI UPDATES (Top-Right Live Telemetry Pill & Bottom-Right Selected Sat)
  // =========================================================================
  function getWindSnapshot() {
    if (state.pointWind) return state.pointWind;
    if (state.windGrid && state.map) {
      const c = state.map.getCenter();
      const uv = sampleWindUV(c.lng, c.lat);
      if (uv) {
        const dirDeg = ((Math.atan2(-uv.u, -uv.v) * 180) / Math.PI + 360) % 360;
        const dirs = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
        return {
          speedMs: uv.speed,
          speedKmh: uv.speed * 3.6,
          gustMs: uv.speed,
          dirDeg,
          cardinal: dirs[Math.floor(((dirDeg + 22.5) % 360) / 45) % 8],
          source: "grid",
        };
      }
    }
    return null;
  }

  function updateLiveTelemetryPill() {
    const nowUtc = new Date().toISOString().slice(11, 19);
    const activeCount = state.gnssEnabled ? getFilteredSatRecords().length : 0;
    const w = getWindSnapshot();

    window.dispatchEvent(
      new CustomEvent("studio:telemetry", {
        detail: {
          wind: w,
          gnssActiveCount: activeCount,
          gnssTotal: state.satRecords.length,
          gnssCounts: state.satMeta ? state.satMeta.counts : null,
          constellation: state.constellationFilter,
          trackMode: state.trackMode,
          windEnabled: state.windEnabled,
          gnssEnabled: state.gnssEnabled,
          utc: nowUtc,
        },
      })
    );

    const el = document.getElementById("live-telemetry-pill");
    if (!el) return;

    let windHtml = `<span style="color:#94a3b8">Wind: loading...</span>`;
    if (w) {
      const rot = (w.dirDeg + 180) % 360;
      windHtml =
        `<span style="display:inline-flex;align-items:center;gap:5px">` +
        `<span style="display:inline-block;transform:rotate(${rot.toFixed(0)}deg);color:#38bdf8;font-weight:700">↑</span>` +
        `<strong style="color:#f8fafc">${w.speedMs.toFixed(1)} m/s</strong>` +
        `<span style="color:#94a3b8">(${w.speedKmh.toFixed(1)} km/h · ${w.dirDeg.toFixed(0)}° ${w.cardinal} · Gust ${w.gustMs.toFixed(1)})</span>` +
        `</span>`;
    }

    const gnssColor =
      state.constellationFilter === "ALL"
        ? "#22d3ee"
        : CONSTELLATION_COLORS[state.constellationFilter] || "#22d3ee";

    el.innerHTML =
      `<div style="display:flex;align-items:center;gap:10px;flex-wrap:wrap">` +
      `<span><span style="color:#38bdf8;font-weight:700">WIND</span> ${windHtml}</span>` +
      `<span style="color:#334155">|</span>` +
      `<span><span style="color:${gnssColor};font-weight:700">GNSS</span> ` +
      `<strong style="color:#f8fafc">${activeCount}</strong> ` +
      `<span style="color:#94a3b8">(${state.constellationFilter}) · ${nowUtc} UTC</span></span>` +
      `</div>`;
  }

  function renderSelectedSatelliteCard(detail) {
    const card = document.getElementById("sat-detail-card");
    if (!card) return;
    if (!detail) {
      card.style.display = "none";
      return;
    }
    const visibleBadge =
      detail.elDeg >= 10
        ? `<span style="color:#34d399;font-weight:700">VISIBLE (El ≥ 10°)</span>`
        : detail.elDeg >= 0
        ? `<span style="color:#fbbf24;font-weight:700">LOW HORIZON</span>`
        : `<span style="color:#94a3b8">BELOW HORIZON</span>`;

    card.style.display = "block";
    card.innerHTML =
      `<div style="display:flex;justify-content:space-between;align-items:center;gap:12px;margin-bottom:6px">` +
      `  <div style="display:flex;align-items:center;gap:6px">` +
      `    <span style="width:8px;height:8px;border-radius:50%;background:${detail.color};display:inline-block"></span>` +
      `    <strong style="color:#f8fafc;font-size:12px">${detail.name}</strong>` +
      `  </div>` +
      `  <button id="sat-card-close" type="button" style="background:none;border:none;color:#94a3b8;cursor:pointer;font-size:14px;line-height:1">×</button>` +
      `</div>` +
      `<div style="display:grid;grid-template-columns:auto 1fr;gap:3px 10px;font-size:11px;font-family:Consolas,monospace;color:#cbd5e1">` +
      `  <span style="color:#64748b">Constellation</span><span>${detail.constellation} (NORAD ${detail.noradId})</span>` +
      `  <span style="color:#64748b">Sub-Sat WGS84</span><span>${detail.lat.toFixed(4)}°, ${detail.lon.toFixed(4)}°</span>` +
      `  <span style="color:#64748b">Altitude</span><span>${detail.altKm.toFixed(1)} km · ${detail.velKmS.toFixed(2)} km/s</span>` +
      `  <span style="color:#64748b">From Map Center</span><span>Az ${detail.azDeg.toFixed(1)}° · El ${detail.elDeg.toFixed(1)}° (${detail.rangeKm.toFixed(0)} km)</span>` +
      `  <span style="color:#64748b">Status</span><span>${visibleBadge} · ${detail.utcStr}</span>` +
      `</div>`;

    const closeBtn = document.getElementById("sat-card-close");
    if (closeBtn) {
      closeBtn.onclick = () => {
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
        updateGnssPositions(true);
      };
    }
  }

  function wireControls() {
    const btnWind = document.getElementById("btn-wind");
    const btnGnss = document.getElementById("btn-gnss");
    const btnTrack = document.getElementById("btn-track");
    const filterBar = document.getElementById("gnss-filter-bar");

    if (btnWind) {
      btnWind.addEventListener("click", () => {
        state.windEnabled = !state.windEnabled;
        btnWind.classList.toggle("active", state.windEnabled);
        if (!state.windEnabled) clearWindCanvas();
      });
    }

    if (btnGnss) {
      btnGnss.addEventListener("click", () => {
        state.gnssEnabled = !state.gnssEnabled;
        btnGnss.classList.toggle("active", state.gnssEnabled);
        if (filterBar) filterBar.style.display = state.gnssEnabled ? "flex" : "none";
        if (!state.gnssEnabled) {
          state.selectedNorad = null;
          renderSelectedSatelliteCard(null);
        }
        syncGnssVisibility(state.map);
        updateGnssPositions(true);
      });
    }

    if (btnTrack) {
      const order = ["arc", "full", "off"];
      const labels = { arc: "Lintasan: Busur", full: "Lintasan: Penuh", off: "Lintasan: Off" };
      btnTrack.addEventListener("click", () => {
        const nextIdx = (order.indexOf(state.trackMode) + 1) % order.length;
        state.trackMode = order[nextIdx];
        btnTrack.textContent = labels[state.trackMode];
        btnTrack.classList.toggle("active", state.trackMode !== "off");
        updateGnssPositions(true);
      });
    }

    document.querySelectorAll("[data-constellation]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const val = btn.getAttribute("data-constellation") || "ALL";
        state.constellationFilter = val;
        document.querySelectorAll("[data-constellation]").forEach((b) => {
          b.classList.toggle("active", b.getAttribute("data-constellation") === val);
        });
        updateGnssPositions(true);
      });
    });
  }

  // =========================================================================
  // 4) PUBLIC INIT & STYLE-SWITCH HOOK
  // =========================================================================
  window.__liveLayers = {
    init(map) {
      state.map = map;
      windCanvas = document.getElementById("wind-canvas");
      windCtx = windCanvas ? windCanvas.getContext("2d") : null;
      resizeWindCanvas();
      window.addEventListener("resize", resizeWindCanvas);

      wireControls();

      // Pause & bersihkan garis angin sesaat saat drag/zoom agar tidak smear
      // (Hindari churn 60Hz saat kamera drone 3D aktif mengikuti penerbangan)
      let windClearedForFlight = false;
      map.on("movestart", () => {
        if (state.isMissionMode) return;
        if (window.__drone3dActiveFlight) {
          if (!windClearedForFlight) {
            windPausedForMove = true;
            clearWindCanvas();
            windClearedForFlight = true;
          }
          return;
        }
        windClearedForFlight = false;
        windPausedForMove = true;
        clearWindCanvas();
        if (windResumeTimer) clearTimeout(windResumeTimer);
      });
      map.on("moveend", () => {
        if (state.isMissionMode || window.__drone3dActiveFlight) return;
        windClearedForFlight = false;
        if (windResumeTimer) clearTimeout(windResumeTimer);
        windResumeTimer = setTimeout(() => {
          windPausedForMove = false;
          for (let i = 0; i < WIND_PARTICLE_COUNT; i++) {
            respawnParticle(i, map);
          }
        }, 120);
        schedulePointWindFetch(map);
      });

      // Klik satelit GNSS untuk melihat telemetri + sorot lintasan orbit penuh 12 jam
      map.on("click", "gnss-sats-symbol", (e) => {
        const f = e.features && e.features[0];
        if (!f) return;
        state.selectedNorad = f.properties.noradId;
        updateGnssPositions(true);
      });
      map.on("mouseenter", "gnss-sats-symbol", () => {
        map.getCanvas().style.cursor = "pointer";
      });
      map.on("mouseleave", "gnss-sats-symbol", () => {
        map.getCanvas().style.cursor = "";
      });

      // Muat data live GNSS & Wind paralel
      loadGnssTles();
      loadWindGrid();
      schedulePointWindFetch(map);

      // Update posisi satelit GNSS live setiap 1 detik (nonaktif di mode Mission & tunda saat terbang street-level)
      setInterval(() => {
        if (state.isMissionMode) return;
        if (window.__drone3dActiveFlight && state.map && state.map.getZoom() >= 12) return;
        updateGnssPositions(false);
      }, 1000);

      // Jalankan animasi partikel angin 30 FPS ringan
      windRafId = requestAnimationFrame(stepWindAnimation);
    },

    setMissionMode(isMission) {
      state.isMissionMode = !!isMission;
      if (state.isMissionMode) {
        clearWindCanvas();
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
        syncGnssVisibility(state.map);
      } else {
        requestAnimationFrame(() => resizeWindCanvas());
      }
    },

    onStyleLoaded(map, isDark, isMissionMode) {
      state.map = map;
      state.isDark = isDark;
      state.isMissionMode = !!isMissionMode;
      clearWindCanvas();
      if (state.isMissionMode) {
        // Di mode Mission 2D, fitur Satelit GNSS & Arah Angin dihapus agar peta perencanaan 100% bersih
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
        return;
      }
      requestAnimationFrame(() => resizeWindCanvas());
      attachGnssLayersToMap(map);
    },

    setWindEnabled(enabled) {
      state.windEnabled = !!enabled;
      if (!state.windEnabled) clearWindCanvas();
      updateLiveTelemetryPill();
    },

    setGnssEnabled(enabled) {
      state.gnssEnabled = !!enabled;
      if (!state.gnssEnabled) {
        state.selectedNorad = null;
        renderSelectedSatelliteCard(null);
      }
      syncGnssVisibility(state.map);
      updateGnssPositions(true);
    },

    setConstellation(val) {
      state.constellationFilter = val || "ALL";
      updateGnssPositions(true);
    },

    setTrackMode(mode) {
      if (mode === "arc" || mode === "full" || mode === "off") {
        state.trackMode = mode;
        updateGnssPositions(true);
      }
    },

    getWindSnapshot,

    getStatus() {
      return {
        windGridLoaded: !!state.windGrid,
        windPoints: state.windGrid ? state.windGrid.u.length : 0,
        pointWind: getWindSnapshot(),
        gnssTotal: state.satRecords.length,
        gnssCounts: state.satMeta ? state.satMeta.counts : null,
        constellation: state.constellationFilter,
        trackMode: state.trackMode,
        windEnabled: state.windEnabled,
        gnssEnabled: state.gnssEnabled,
        isMissionMode: state.isMissionMode,
      };
    },
  };
})();
