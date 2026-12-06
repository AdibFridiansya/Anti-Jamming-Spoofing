#ifndef GNSS_CONSTELLATION_H
#define GNSS_CONSTELLATION_H

#include "Jam/JammingPropagation.h"
#include "Jam/JammingCorrelator.h"
#include "Jam/JammingTrackingLoop.h"

#include <Eigen/Dense>
#include <string>
#include <vector>

// Konstelasi yang didukung (sesuai JSON CelesTrak Anda & Groves Ch. 8 Section 8.2-8.3)
enum class ConstellationSystem {
    GPS,
    GLONASS,
    GALILEO,
    BEIDOU
};

// Status Visual Satelit untuk Rendering Sine Wave & Warna di Antigravity
enum class SatelliteVisualState {
    BELOW_MASK,         // Abu-abu gelap / sembunyikan (elevasi < mask angle)
    OBSTRUCTED_NLOS,    // Abu-abu (terhalang gedung / raycast Antigravity / badan drone)
    LOCKED_HEALTHY,     // Hijau (terkunci PLL normal, C/N0 sehat)
    LOCKED_DEGRADED,    // Kuning/Oranye (terkena jamming, jitter meningkat / FLL / Open DLL)
    JAMMED_LOST_LOCK    // Merah (terlihat di langit tetapi putus kunci akibat jamming)
};

// Input Jalur A: Data TLE Mentah langsung dari JSON CelesTrak
struct SatelliteTLE {
    std::string name;
    std::string noradId;
    ConstellationSystem constellation;
    std::string line1;
    std::string line2;
};

// Input Jalur B: Posisi ECEF Satelit (bila Antigravity sudah propagasi pakai SGP4 / satellite.js)
struct SatelliteECEFInput {
    std::string name;
    std::string noradId;
    ConstellationSystem constellation;
    Eigen::Vector3d r_es_e_m;       // Posisi satelit di ECEF [x, y, z]^T (m)
    bool isBlockedByObstacle;       // Diisi true oleh raycast 3D gedung Antigravity jika NLOS
};

// Konfigurasi Modul Konstelasi & Pemilihan Sinyal pada Penerima Drone
struct ConstellationConfig {
    bool enableGPS;
    bool enableGLONASS;
    bool enableGalileo;
    bool enableBeiDou;

    float elevationMask_deg;        // Groves Section 8.1.4, p. 310: 5 deg to 15 deg (default 10 deg PX4/MP)
    bool enableBodyMasking;         // true = blokir satelit di bawah horison badan drone (elev_body < -5 deg)
    bool solveInterSystemBias;      // true = tambah kolom bias jam per konstelasi (Groves Section 8.4.5, p. 330)
    bool useWeightedLeastSquares;   // true = gunakan WLS P_ned = (H_G^T * W * H_G)^(-1) sesuai flowchart
    float nominalUERE_m;            // 1-sigma UERE nominal zenit (ephemeris+iono+tropo, default 2.0 m)
    int maxTrackedChannels;         // Batas kanal aktif solusi receiver (misal 16 SV seperti u-blox M8/M9/PX4; 0 = tak terbatas)
};

// Status Lengkap Per-Satelit (Untuk Visualisasi Sine Wave di Antigravity & Diagnostik)
struct SatelliteChannelStatus {
    std::string name;
    std::string noradId;
    ConstellationSystem constellation;
    GNSSSignalType signalType;

    Eigen::Vector3d r_es_e_m;       // Posisi satelit di ECEF (m)
    Eigen::Vector3f u_as_n;         // Eq. (8.39) & (8.41) - Unit LOS vector di Local NED (drone -> satelit)
    Eigen::Vector3f u_as_b;         // Eq. (2.12) - Unit LOS vector di Body Frame wahana

    float elev_ned_deg;             // Eq. (8.57) - Sudut elevasi terhadap horison lokal NED (deg)
    float azim_ned_deg;             // Eq. (8.57) - Sudut azimuth terhadap Utara NED (deg)
    float elev_body_deg;            // Sudut elevasi relatif bidang antena drone (efek Antenna Tilt)
    float slantRange_m;             // Jarak geometris drone ke satelit (m)
    float footprintRadius_km;       // Radius jangkauan pancaran satelit di permukaan Bumi utk elev >= mask (km)

    bool isAboveMask;
    bool isVisible;
    bool isUsedInFix;               // true jika satelit dipakai dalam matriks geometri H_G^n

    float antennaGain_Gsv_dBic;     // Gain antena drone ke arah satelit ini (Kaplan p. 562)
    float eff_CN0_dBHz;             // Effective C/N0 kanal satelit ini
    float sigma_rho_total_m;        // Total 1-sigma range error (nominal elevasi + tracking/jamming, m)
    float sigma_rho_excess_m;       // Excess range error kanal satelit ini akibat jamming (m)
    float sigma_rhodot_total_m_s;   // Total 1-sigma range-rate error (m/s)
    float sigma_rhodot_excess_m_s;  // Excess range-rate error kanal satelit ini akibat jamming (m/s)
    TrackingLockState lockState;
    SatelliteVisualState visualState;
};

// Keluaran Global Epoch Konstelasi (DOP Real-Time + Kovariansi Terbobot untuk JammingEngine/EKF)
struct ConstellationEpochResult {
    int totalTrackedCandidates;
    int visibleCount;               // Jumlah satelit lolos masking & obstacle
    int obstructedCount;            // Jumlah satelit di atas mask namun terblokir gedung NLOS / body drone
    int lockedCount;                // Jumlah satelit terkunci (satellites_used)
    int activeConstellationCount;   // Jumlah konstelasi aktif pada solusi

    bool hasValid3DFix;             // true jika lockedCount >= (3 + numClockCols) dan geometri tidak singular
    int px4_fix_type;               // 3 jika 3D fix valid, 0 jika gagal
    bool px4_vel_ned_valid;         // true jika cukup kanal Doppler valid

    // Real-Time Dilution of Precision - Groves Eq. (7.50)-(7.57) & Section 9.4.3
    float ndop;                     // D_N
    float edop;                     // D_E
    float vdop;                     // D_D (VDOP)
    float hdop;                     // Eq. (7.53): D_H = sqrt(D_N^2 + D_E^2)
    float pdop;                     // sqrt(D_N^2 + D_E^2 + D_D^2)
    float tdop;                     // D_T
    float gdop;                     // sqrt(PDOP^2 + TDOP^2)

    // Kovariansi Total WLS (Nominal + Jamming) & Kovariansi Excess Jamming (Local NED)
    Eigen::Vector3f sigma_pos_total_ned_m;
    float eph_total_m;
    float epv_total_m;
    Eigen::Vector3f sigma_pos_excess_ned_m;
    Eigen::Vector3f sigma_vel_excess_ned_m_s;
    float eph_excess_m;
    float epv_excess_m;
    float s_var_excess_m_s;

    // Rincian per-satelit (dipakai Antigravity untuk render sine wave & skyplot)
    std::vector<SatelliteChannelStatus> channels;
};

class GNSSConstellation {
public:
    GNSSConstellation();

    static ConstellationConfig createDefaultConfig();

    // [Jalur A] Propagasi satu TLE CelesTrak pada waktu Unix UTC (detik) -> posisi ECEF (m)
    // Groves Eq. (8.6)-(8.14), (8.18)-(8.19) + J2 secular perturbation & GMST
    bool propagateTLEToECEF(const SatelliteTLE& tle,
                            double unixTime_s,
                            Eigen::Vector3d& out_r_es_e_m) const;

    // [Jalur A - Evaluasi Penuh] Langsung dari daftar TLE JSON CelesTrak
    ConstellationEpochResult evaluateFromTLE(double unixTime_s,
                                             double L_b, double lambda_b, double h_b,
                                             const Eigen::Matrix3f& cn_b,
                                             const std::vector<SatelliteTLE>& tleList,
                                             const ReceiverFrontEndConfig& baseRxCfg,
                                             const TrackingLoopConfig& baseTrkCfg,
                                             const std::vector<ActiveJammerInput>& activeJammers,
                                             const ConstellationConfig& constCfg,
                                             float losAccel_m_s2 = 0.0f,
                                             float losJerk_m_s3  = 0.0f,
                                             const Eigen::Vector3f* accel_ned_m_s2 = nullptr,
                                             const Eigen::Vector3f* jerk_ned_m_s3  = nullptr) const;

    // [Jalur B - Evaluasi Penuh] Langsung dari posisi ECEF (hasil SGP4/satellite.js Antigravity + raycast NLOS)
    ConstellationEpochResult evaluateFromECEF(double L_b, double lambda_b, double h_b,
                                              const Eigen::Matrix3f& cn_b,
                                              const std::vector<SatelliteECEFInput>& satList,
                                              const ReceiverFrontEndConfig& baseRxCfg,
                                              const TrackingLoopConfig& baseTrkCfg,
                                              const std::vector<ActiveJammerInput>& activeJammers,
                                              const ConstellationConfig& constCfg,
                                              float losAccel_m_s2 = 0.0f,
                                              float losJerk_m_s3  = 0.0f,
                                              const Eigen::Vector3f* accel_ned_m_s2 = nullptr,
                                              const Eigen::Vector3f* jerk_ned_m_s3  = nullptr) const;

private:
    // Konstanta WGS-84 & Gravitasi - Groves Ch. 2 Table 2.1 (p. 56) & Ch. 8 Section 8.5.2 (p. 333)
    static constexpr double R_0     = 6378137.0;                // Equatorial radius (m)
    static constexpr double E_SQR   = 0.00669437999014;         // Eccentricity squared (e^2)
    static constexpr double MU_E    = 3.986004418e14;           // Earth's gravitational constant mu (m^3/s^2)
    static constexpr double J2_E    = 1.08262668e-3;            // Earth oblateness J2 harmonic
    static constexpr double PI_VAL  = 3.14159265358979323846;
    static constexpr double TWO_PI  = 6.28318530717958647692;
    static constexpr double DEG2RAD = PI_VAL / 180.0;
    static constexpr double RAD2DEG = 180.0 / PI_VAL;

    JammingCorrelator   corrModule;
    JammingTrackingLoop trkModule;

    // Groves Eq. (2.112) - Curvilinear (L_b, lambda_b, h_b) to ECEF Cartesian Position
    Eigen::Vector3d curvilinearToECEF(double L_b, double lambda_b, double h_b) const;

    // Groves Eq. (2.150) - ECEF-to-Local NED Coordinate Transformation Matrix C^n_e
    Eigen::Matrix3d computeCen(double L_b, double lambda_b) const;

    // Pemetaan konstelasi ke sinyal L1/E1/B1 utama (Groves Table 8.5, 8.7, 8.10, 8.12)
    static GNSSSignalType mapConstellationToSignal(ConstellationSystem sys);

    // Helper Julian Date & GMST (rad) untuk rotasi ECI -> ECEF pada propagasi TLE
    static double unixTimeToJD(double unixTime_s);
    static double tleEpochToJD(int epochYear2Digit, double epochDayOfYear);
    static double computeGMST_rad(double jd_utc);
};

#endif // GNSS_CONSTELLATION_H