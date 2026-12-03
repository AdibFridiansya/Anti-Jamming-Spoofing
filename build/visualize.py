import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# =============================================================================
# KONFIGURASI PATH FILE (Default: di dalam folder build/)
# =============================================================================
TELEMETRY_CSV   = "E:/Tugas Akhir/New Firmware/build/jamming_telemetry_log.csv"
JAMMED_GPS_CSV  = "E:/Tugas Akhir/New Firmware/build/vehicle_gps_position_jammed.csv"

# Opsional (Otomatis diplot jika Anda sudah menjalankan EKF Normal vs Jammed)
TRAJ_NORMAL_CSV = "traj_normal.csv"
TRAJ_JAMMED_CSV = "traj_jammed.csv"
DIAG_NORMAL_CSV = "diag_normal.csv"
DIAG_JAMMED_CSV = "diag_jammed.csv"

R_EARTH = 6378137.0

def lla_to_local_ne(lat_deg, lon_deg, lat0_deg, lon0_deg):
    """Konversi Lat/Lon (deg) ke Local North-East (meter) relatif titik awal."""
    d_lat = np.deg2rad(lat_deg - lat0_deg)
    d_lon = np.deg2rad(lon_deg - lon0_deg)
    lat0_rad = np.deg2rad(lat0_deg)
    north_m = d_lat * R_EARTH
    east_m  = d_lon * R_EARTH * np.cos(lat0_rad)
    return north_m, east_m

def shade_jamming_zones(ax, t, active_jammers, lock_state):
    """Memberi arsiran latar: kuning saat jammer aktif (masih lock), merah saat LOST_LOCK."""
    is_active = active_jammers > 0
    is_lost   = lock_state == 3  # TrackingLockState::LOST_LOCK = 3

    ax.fill_between(t, 0, 1, where=is_active, color="orange", alpha=0.15,
                    transform=ax.get_xaxis_transform(), label="Jammer Aktif")
    ax.fill_between(t, 0, 1, where=is_lost, color="red", alpha=0.22,
                    transform=ax.get_xaxis_transform(), label="Loss of Lock (Outage)")

def extract_gps_lat_lon(df):
    """Mendukung format header PX4 baru (latitude_deg) maupun lama (lat * 1e7)."""
    if "latitude_deg" in df.columns and "longitude_deg" in df.columns:
        lat = df["latitude_deg"].to_numpy(dtype=float)
        lon = df["longitude_deg"].to_numpy(dtype=float)
    else:
        lat = df["lat"].to_numpy(dtype=float)
        lon = df["lon"].to_numpy(dtype=float)
        if np.nanmax(np.abs(lat)) > 90.0:
            lat *= 1e-7
        if np.nanmax(np.abs(lon)) > 180.0:
            lon *= 1e-7
    return lat, lon

# =============================================================================
# FIGURE 1: DASHBOARD FISIKA RF, KORELATOR, & TRACKING LOOP
# =============================================================================
def plot_rf_dashboard():
    if not os.path.exists(TELEMETRY_CSV):
        print(f"[ERROR] File {TELEMETRY_CSV} tidak ditemukan di folder ini!")
        return None

    df = pd.read_csv(TELEMETRY_CSV)
    t  = df["mission_time_s"].to_numpy()
    active = df["active_jammers"].to_numpy()
    state  = df["lock_state"].to_numpy()

    fig, axes = plt.subplots(2, 2, figsize=(14, 9))
    fig.suptitle("Dashboard Analisis Fisika Jamming RF & Tracking Loop (Kaplan Ch. 8 & Ch. 9)",
                 fontsize=13, fontweight="bold")

    # --- Panel 1: Effective (C/N0)_eff vs Unjammed C/N0 ---
    ax = axes[0, 0]
    ax.plot(t, df["unjammed_cn0_dBHz"], "--", color="gray", lw=1.3, label="Unjammed C/N0")
    ax.plot(t, df["eff_cn0_dBHz"], color="#1f77b4", lw=1.8, label="Effective (C/N0)_eff")
    ax.axhline(27.0, color="crimson", ls=":", lw=1.3, label="Ref. Threshold Costas L1 C/A (~27 dB-Hz)")
    shade_jamming_zones(ax, t, active, state)
    ax.set_title("1. Degradasi Effective C/N0 Output Korelator")
    ax.set_xlabel("Waktu Misi (detik)")
    ax.set_ylabel("C/N0 (dB-Hz)")
    ax.set_ylim(max(-10, df["eff_cn0_dBHz"].min() - 3), df["unjammed_cn0_dBHz"].max() + 4)
    ax.grid(True, alpha=0.35)
    ax.legend(loc="lower left", fontsize=8)

    # --- Panel 2: Rasio (J/S)_dB & Status Kunci Penerima ---
    ax = axes[0, 1]
    js_plot = np.where(df["js_dB"] > -500.0, df["js_dB"], np.nan)
    ax.plot(t, js_plot, color="darkorange", lw=1.8, label="(J/S)_dB di Input Antena")
    ax.set_title("2. Rasio Jammer-to-Signal (J/S) & Status Kunci Penerima")
    ax.set_xlabel("Waktu Misi (detik)")
    ax.set_ylabel("(J/S) (dB)", color="darkorange")
    ax.grid(True, alpha=0.35)

    ax2 = ax.twinx()
    ax2.step(t, state, where="post", color="purple", lw=1.6, label="Lock State")
    ax2.set_yticks([0, 1, 2, 3])
    ax2.set_yticklabels(["0: FULL_PLL", "1: FLL_BKUP", "2: OPEN_DLL", "3: LOST_LOCK"], fontsize=8)
    ax2.set_ylim(-0.3, 3.5)
    ax2.set_ylabel("Tracking State", color="purple")

    # Gabungkan legend 2 sumbu
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8)

    # --- Panel 3: Jitter Tracking Loop (PLL deg & DLL Excess Pos m) ---
    ax = axes[1, 0]
    pll_clipped = np.clip(df["pll_1sig_deg"], 0, 60.0)
    ax.plot(t, pll_clipped, color="teal", lw=1.6, label="Total PLL 1-sigma (deg, clipped 60°)")
    ax.axhline(15.0, color="red", ls="--", lw=1.2, label="Ambang Batas PLL Data (15°)")
    shade_jamming_zones(ax, t, active, state)
    ax.set_title("3. Respon Carrier Loop (PLL 1-sigma Error)")
    ax.set_xlabel("Waktu Misi (detik)")
    ax.set_ylabel("Phase Error 1-sigma (deg)")
    ax.grid(True, alpha=0.35)
    ax.legend(loc="upper left", fontsize=8)

    # --- Panel 4: Realisasi Noise Posisi yang Disuntikkan & Peta GPS Jammed ---
    ax = axes[1, 1]
    if os.path.exists(JAMMED_GPS_CSV):
        df_gps = pd.read_csv(JAMMED_GPS_CSV)
        lat, lon = extract_gps_lat_lon(df_gps)
        n_m, e_m = lla_to_local_ne(lat, lon, lat[0], lon[0])
        fix = df_gps["fix_type"].to_numpy() if "fix_type" in df_gps.columns else np.full(len(df_gps), 3)

        valid_mask = fix >= 3
        lost_mask  = fix < 3
        ax.plot(e_m[valid_mask], n_m[valid_mask], ".", ms=3.5, color="#1f77b4", label="GPS Locked (fix>=3)")
        if np.any(lost_mask):
            ax.plot(e_m[lost_mask], n_m[lost_mask], "x", ms=4.5, color="red", alpha=0.6, label="Zona Loss of Lock (fix=0)")
        ax.set_title("4. Peta 2D Observasi GPS (Local East-North)")
        ax.set_xlabel("East (m)")
        ax.set_ylabel("North (m)")
        ax.axis("equal")
        ax.grid(True, alpha=0.35)
        ax.legend(loc="best", fontsize=8)
    else:
        ax.plot(t, df["inj_dN_m"], lw=1.0, label="Noise Injeksi North (m)")
        ax.plot(t, df["inj_dD_m"], lw=1.0, alpha=0.8, label="Noise Injeksi Down (m)")
        ax.set_title("4. Realisasi Noise Posisi NED yang Disuntikkan")
        ax.set_xlabel("Waktu Misi (detik)")
        ax.set_ylabel("Noise Posisi (m)")
        ax.grid(True, alpha=0.35)
        ax.legend(loc="best", fontsize=8)

    plt.tight_layout(rect=[0, 0.02, 1, 0.95])
    fig.savefig("insight_1_rf_jamming.png", dpi=200)
    print("[OK] Grafik 1 tersimpan: insight_1_rf_jamming.png")
    return df

# =============================================================================
# FIGURE 2: DASHBOARD DAMPAK JAMMING PADA 15-STATE ESKF (NORMAL VS JAMMED)
# =============================================================================
def plot_ekf_comparison(df_tel):
    if not (os.path.exists(TRAJ_NORMAL_CSV) and os.path.exists(TRAJ_JAMMED_CSV)):
        print("[INFO] traj_normal.csv & traj_jammed.csv belum ditemukan.")
        print("       Jalankan EKF Anda untuk Normal vs Jammed agar Grafik 2 otomatis muncul!")
        return

    df_n = pd.read_csv(TRAJ_NORMAL_CSV)
    df_j = pd.read_csv(TRAJ_JAMMED_CSV)

    min_len = min(len(df_n), len(df_j))
    df_n = df_n.iloc[:min_len].reset_index(drop=True)
    df_j = df_j.iloc[:min_len].reset_index(drop=True)

    t = df_n["timestamp"].to_numpy() - df_n["timestamp"].iloc[0]
    lat0, lon0 = df_n["latitude_deg"].iloc[0], df_n["longitude_deg"].iloc[0]

    n_norm, e_norm = lla_to_local_ne(df_n["latitude_deg"].to_numpy(), df_n["longitude_deg"].to_numpy(), lat0, lon0)
    n_jam,  e_jam  = lla_to_local_ne(df_j["latitude_deg"].to_numpy(), df_j["longitude_deg"].to_numpy(), lat0, lon0)
    h_norm = df_n["height_m"].to_numpy()
    h_jam  = df_j["height_m"].to_numpy()

    err_N = n_jam - n_norm
    err_E = e_jam - e_norm
    err_D = -(h_jam - h_norm)
    err_3d = np.sqrt(err_N**2 + err_E**2 + err_D**2)

    fig, axes = plt.subplots(2, 2, figsize=(14, 9))
    fig.suptitle("Dashboard Dampak Jamming pada 15-State ESKF (Normal vs Jammed)",
                 fontsize=13, fontweight="bold")

    # --- Panel 1: Trajektori 2D Normal vs Jammed ---
    ax = axes[0, 0]
    ax.plot(e_norm, n_norm, color="green", lw=2.0, label="EKF Normal (Baseline)")
    ax.plot(e_jam, n_jam, "--", color="red", lw=1.6, label="EKF Terkena Jamming")
    ax.set_title("1. Perbandingan Trajektori 2D (INS Drift & Recovery)")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.axis("equal")
    ax.grid(True, alpha=0.35)
    ax.legend(loc="best", fontsize=8)

    # --- Panel 2: Error Posisi North-East-Down & Batas 3-sigma EKF ---
    ax = axes[0, 1]
    ax.plot(t, err_N, lw=1.4, label="Error North (m)")
    ax.plot(t, err_E, lw=1.4, label="Error East (m)")
    ax.plot(t, err_D, lw=1.4, label="Error Down (m)")
    if "sig_pN" in df_j.columns:
        ax.plot(t,  3.0 * df_j["sig_pN"], "k:", lw=1.0, label="+/- 3*sigma_pN (EKF)")
        ax.plot(t, -3.0 * df_j["sig_pN"], "k:", lw=1.0)
    if df_tel is not None:
        shade_jamming_zones(ax, df_tel["mission_time_s"].to_numpy(),
                            df_tel["active_jammers"].to_numpy(), df_tel["lock_state"].to_numpy())
    ax.set_title(f"2. Error Posisi NED akibat Jamming (Max 3D Drift = {np.max(err_3d):.2f} m)")
    ax.set_xlabel("Waktu Misi (detik)")
    ax.set_ylabel("Error Posisi (m)")
    ax.grid(True, alpha=0.35)
    ax.legend(loc="best", fontsize=8)

    # --- Panel 3: Pertumbuhan Ketidakpastian Posisi EKF (Covariance Growth) ---
    ax = axes[1, 0]
    if "sig_pN" in df_j.columns:
        ax.plot(t, df_n["sig_pN"], "--", color="green", lw=1.3, label="sigma_pN Normal")
        ax.plot(t, df_j["sig_pN"], color="red", lw=1.8, label="sigma_pN Jammed (Coasting Growth)")
        ax.plot(t, df_j["sig_pD"], color="purple", lw=1.5, label="sigma_pD Jammed")
    ax.set_title("3. Pertumbuhan Ketidakpastian Posisi EKF (1-sigma)")
    ax.set_xlabel("Waktu Misi (detik)")
    ax.set_ylabel("1-sigma Posisi (m)")
    ax.grid(True, alpha=0.35)
    ax.legend(loc="best", fontsize=8)

    # --- Panel 4: Diagnostik Inovasi Chi-Square (NIS) — Sinyal Awal AIME ---
    ax = axes[1, 1]
    if os.path.exists(DIAG_NORMAL_CSV) and os.path.exists(DIAG_JAMMED_CSV):
        dn = pd.read_csv(DIAG_NORMAL_CSV)
        dj = pd.read_csv(DIAG_JAMMED_CSV)
        tn = dn["timestamp"].to_numpy() - df_n["timestamp"].iloc[0]
        tj = dj["timestamp"].to_numpy() - df_n["timestamp"].iloc[0]
        ax.plot(tn, dn["nis_chi2"], color="green", lw=1.2, alpha=0.8, label="NIS Chi-Square (Normal)")
        ax.plot(tj, dj["nis_chi2"], color="red", lw=1.5, label="NIS Chi-Square (Jammed)")
        ax.axhline(16.81, color="black", ls="--", lw=1.2, label="Batas Chi2 6-DOF (p=0.01 -> 16.81)")
        ax.set_yscale("log")
        ax.set_title("4. Normalized Innovation Squared (NIS) — Persiapan AIME")
        ax.set_xlabel("Waktu Misi (detik)")
        ax.set_ylabel("NIS Chi-Square (log scale)")
        ax.grid(True, alpha=0.35)
        ax.legend(loc="best", fontsize=8)
    else:
        ax.text(0.5, 0.5, "Salin diag_normal.csv & diag_jammed.csv\nuntuk melihat grafik NIS Chi-Square",
                ha="center", va="center", transform=ax.transAxes)

    plt.tight_layout(rect=[0, 0.02, 1, 0.95])
    fig.savefig("insight_2_ekf_impact.png", dpi=200)
    print("[OK] Grafik 2 tersimpan: insight_2_ekf_impact.png")

if __name__ == "__main__":
    df_tel = plot_rf_dashboard()
    plot_ekf_comparison(df_tel)
    plt.show()