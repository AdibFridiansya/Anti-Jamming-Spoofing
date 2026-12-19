#include "GNSSConstellation.h"
#include <algorithm>
#include <cmath>
#include <set>

GNSSConstellation::GNSSConstellation() {}

ConstellationConfig GNSSConstellation::createDefaultConfig() {
    ConstellationConfig cfg = {};
    cfg.enableGPS               = true;
    cfg.enableGLONASS           = true;
    cfg.enableGalileo           = true;
    cfg.enableBeiDou            = true;
    cfg.elevationMask_deg       = 10.0f;   // Standar drone PX4/Mission Planner (Groves Section 8.1.4: 5-15 deg)
    cfg.enableBodyMasking       = true;
    cfg.solveInterSystemBias    = false;   // false = broadcast time offset diketahui (Groves Section 8.4.5, p. 330)
    cfg.useWeightedLeastSquares = true;    // true = WLS P_ned = (H_G^T * W * H_G)^(-1)
    cfg.nominalUERE_m           = 2.0f;    // 1-sigma nominal UERE pada zenit (m)
    cfg.maxTrackedChannels      = 16;      // Realistis modul GNSS drone (u-blox M8/M9: ~12-16 SV aktif di fix)
    return cfg;
}

GNSSSignalType GNSSConstellation::mapConstellationToSignal(ConstellationSystem sys) {
    switch (sys) {
        case ConstellationSystem::GPS:     return GNSSSignalType::GPS_L1_CA;      // Groves Table 8.5 (p. 321)
        case ConstellationSystem::GLONASS: return GNSSSignalType::GLONASS_L1OF;   // Groves Table 8.7 (p. 323)
        case ConstellationSystem::GALILEO: return GNSSSignalType::GALILEO_E1_OS;  // Groves Table 8.10 (p. 324)
        case ConstellationSystem::BEIDOU:  return GNSSSignalType::BEIDOU_B1I;     // Groves Table 8.12 (p. 326)
        default:                           return GNSSSignalType::GPS_L1_CA;
    }
}

// Eq. (2.112) - Curvilinear Position to ECEF Cartesian Position (Groves Ch. 2)
Eigen::Vector3d GNSSConstellation::curvilinearToECEF(double L_b, double lambda_b, double h_b) const {
    const double sin_L = std::sin(L_b);
    const double cos_L = std::cos(L_b);
    const double RE_Lb = R_0 / std::sqrt(1.0 - E_SQR * sin_L * sin_L);

    const double x = (RE_Lb + h_b) * cos_L * std::cos(lambda_b);
    const double y = (RE_Lb + h_b) * cos_L * std::sin(lambda_b);
    const double z = ((1.0 - E_SQR) * RE_Lb + h_b) * sin_L;
    return Eigen::Vector3d(x, y, z);
}

// Eq. (2.150) - ECEF-to-Local Navigation Frame Transformation Matrix C^n_e (Groves Ch. 2, ref. p. 345)
Eigen::Matrix3d GNSSConstellation::computeCen(double L_b, double lambda_b) const {
    const double sin_L = std::sin(L_b);
    const double cos_L = std::cos(L_b);
    const double sin_l = std::sin(lambda_b);
    const double cos_l = std::cos(lambda_b);

    Eigen::Matrix3d Ce_n;
    Ce_n << -sin_L * cos_l, -sin_L * sin_l,  cos_L,
            -sin_l,          cos_l,          0.0,
            -cos_L * cos_l, -cos_L * sin_l, -sin_L;
    return Ce_n;
}

double GNSSConstellation::unixTimeToJD(double unixTime_s) {
    return 2440587.5 + (unixTime_s / 86400.0);
}

double GNSSConstellation::tleEpochToJD(int epochYear2Digit, double epochDayOfYear) {
    const int fullYear = (epochYear2Digit >= 57) ? (1900 + epochYear2Digit) : (2000 + epochYear2Digit);
    const int y = fullYear - 1;
    const int A = y / 100;
    const int B = 2 - A + (A / 4);
    const double jdJan0 = std::floor(365.25 * (y + 4716)) + std::floor(30.6001 * 14.0) + B - 1524.5;
    return jdJan0 + epochDayOfYear;
}

// IAU 1982 Greenwich Mean Sidereal Time (rad) untuk rotasi ECI -> ECEF
double GNSSConstellation::computeGMST_rad(double jd_utc) {
    const double d_ut = jd_utc - 2451545.0;
    const double T_u  = d_ut / 36525.0;
    double gmst_deg = 280.46061837 + 360.98564736629 * d_ut +
                      0.000387933 * T_u * T_u - (T_u * T_u * T_u) / 38710000.0;
    gmst_deg = std::fmod(gmst_deg, 360.0);
    if (gmst_deg < 0.0) gmst_deg += 360.0;
    return gmst_deg * DEG2RAD;
}

// =========================================================================================
// Eq. (8.6)-(8.14) & Eq. (8.18)-(8.19) - Keplerian Orbit Propagation & ECEF Position (Groves)
// Sumber Elemen: NORAD TLE (CelesTrak) + Perturbasi Sekuler J2 & Rotasi GMST (Vallado)
// =========================================================================================
bool GNSSConstellation::propagateTLEToECEF(const SatelliteTLE& tle,
                                           double unixTime_s,
                                           Eigen::Vector3d& out_r_es_e_m) const {
    if (tle.line1.size() < 32 || tle.line2.size() < 63) {
        return false;
    }

    try {
        // Parse Epoch dari TLE Line 1 (kolom 18-31)
        const int epochYr      = std::stoi(tle.line1.substr(18, 2));
        const double epochDay  = std::stod(tle.line1.substr(20, 12));

        // Parse 6 Elemen Keplerian dari TLE Line 2
        const double i_rad     = std::stod(tle.line2.substr(8, 8))  * DEG2RAD;   // Inclination i
        const double raan0_rad = std::stod(tle.line2.substr(17, 8)) * DEG2RAD;   // RAAN Omega_0 (ECI)
        const double e_o       = std::stod("0." + tle.line2.substr(26, 7));      // Eccentricity e_o
        const double argp0_rad = std::stod(tle.line2.substr(34, 8)) * DEG2RAD;   // Argument of perigee omega_0
        const double M0_rad    = std::stod(tle.line2.substr(43, 8)) * DEG2RAD;   // Mean anomaly M_0
        const double revPerDay = std::stod(tle.line2.substr(52, 11));            // Mean motion (rev/day)

        if (revPerDay <= 0.0 || e_o >= 1.0) return false;

        // Eq. (8.6) - Elapsed time from epoch (Groves p. 335)
        const double jd_utc   = unixTimeToJD(unixTime_s);
        const double jd_epoch = tleEpochToJD(epochYr, epochDay);
        const double dt_s     = (jd_utc - jd_epoch) * 86400.0;

        // Eq. (8.8) - Mean angular rate & semi-major axis a = (mu / n^2)^(1/3) (Groves p. 336)
        const double n_rad_s  = revPerDay * (TWO_PI / 86400.0);
        const double a_m      = std::cbrt(MU_E / (n_rad_s * n_rad_s));

        // Perturbasi sekuler J2 akibat kepepatan Bumi pada Omega_dot & omega_dot (Vallado)
        const double p_m       = a_m * (1.0 - e_o * e_o);
        const double j2_factor = 1.5 * n_rad_s * J2_E * (R_0 / p_m) * (R_0 / p_m);
        const double cos_i     = std::cos(i_rad);
        const double raan_dot  = -j2_factor * cos_i;
        const double argp_dot  =  0.5 * j2_factor * (5.0 * cos_i * cos_i - 1.0);

        // Eq. (8.7) - Mean Anomaly propagation (Groves p. 336)
        double M = std::fmod(M0_rad + n_rad_s * dt_s, TWO_PI);
        if (M < 0.0) M += TWO_PI;

        // Eq. (8.9) & Eq. (8.10) - Iterative solution of Kepler's equation (Groves p. 336)
        const double denom_E0 = 1.0 - std::sin(M + e_o) + std::sin(M);
        double E = M + (e_o * std::sin(M)) / (std::abs(denom_E0) > 1.0e-9 ? denom_E0 : 1.0);
        for (int iter = 0; iter < 20; ++iter) {
            E = M + e_o * std::sin(E);
        }

        // Eq. (8.11) - True Anomaly nu (Groves p. 336)
        const double one_minus_e_cosE = 1.0 - e_o * std::cos(E);
        const double sin_nu = (std::sqrt(1.0 - e_o * e_o) * std::sin(E)) / one_minus_e_cosE;
        const double cos_nu = (std::cos(E) - e_o) / one_minus_e_cosE;
        const double nu     = std::atan2(sin_nu, cos_nu);

        // Eq. (8.12) & (8.13) - Argument of latitude & orbital radius (Groves p. 336)
        const double omega_t = argp0_rad + argp_dot * dt_s;
        const double u_os    = omega_t + nu;
        const double r_os    = a_m * one_minus_e_cosE;

        // Eq. (8.14) - Satellite position in orbital frame (Groves p. 337)
        const double x_os = r_os * std::cos(u_os);
        const double y_os = r_os * std::sin(u_os);

        // Konversi RAAN (ECI) -> Longitude of Ascending Node (ECEF) via GMST
        const double gmst_rad = computeGMST_rad(jd_utc);
        const double Omega_e  = raan0_rad + raan_dot * dt_s - gmst_rad;

        // Eq. (8.18) & Eq. (8.19) - ECEF-frame satellite position r^e_es (Groves p. 337)
        const double cos_O = std::cos(Omega_e);
        const double sin_O = std::sin(Omega_e);
        const double sin_i = std::sin(i_rad);

        out_r_es_e_m(0) = x_os * cos_O - y_os * cos_i * sin_O;
        out_r_es_e_m(1) = x_os * sin_O + y_os * cos_i * cos_O;
        out_r_es_e_m(2) = y_os * sin_i;
        return true;
    } catch (...) {
        return false;
    }
}

// Jalur A: Propagasi seluruh TLE terlebih dahulu lalu evaluasi konstelasi
ConstellationEpochResult GNSSConstellation::evaluateFromTLE(double unixTime_s,
                                                            double L_b, double lambda_b, double h_b,
                                                            const Eigen::Matrix3f& cn_b,
                                                            const std::vector<SatelliteTLE>& tleList,
                                                            const ReceiverFrontEndConfig& baseRxCfg,
                                                            const TrackingLoopConfig& baseTrkCfg,
                                                            const std::vector<ActiveJammerInput>& activeJammers,
                                                            const ConstellationConfig& constCfg,
                                                            float losAccel_m_s2,
                                                            float losJerk_m_s3,
                                                            const Eigen::Vector3f* accel_ned_m_s2,
                                                            const Eigen::Vector3f* jerk_ned_m_s3) const {
    std::vector<SatelliteECEFInput> satList;
    satList.reserve(tleList.size());

    for (size_t i = 0; i < tleList.size(); ++i) {
        Eigen::Vector3d r_es_e;
        if (propagateTLEToECEF(tleList[i], unixTime_s, r_es_e)) {
            SatelliteECEFInput item;
            item.name                = tleList[i].name;
            item.noradId             = tleList[i].noradId;
            item.constellation       = tleList[i].constellation;
            item.r_es_e_m            = r_es_e;
            item.isBlockedByObstacle = false;
            satList.push_back(item);
        }
    }

    return evaluateFromECEF(L_b, lambda_b, h_b, cn_b, satList, baseRxCfg, baseTrkCfg,
                            activeJammers, constCfg, losAccel_m_s2, losJerk_m_s3,
                            accel_ned_m_s2, jerk_ned_m_s3);
}

// =========================================================================================
// Jalur B (Core): Evaluasi Visibilitas, Per-SV Jamming, Matriks Geometri H_G^n & Real-Time DOP
// Rujukan: Groves Eq. (8.39), (8.41), (8.57), Eq. (7.47)-(7.57), & Kaplan Ch. 8-9
// =========================================================================================
ConstellationEpochResult GNSSConstellation::evaluateFromECEF(double L_b, double lambda_b, double h_b,
                                                             const Eigen::Matrix3f& cn_b,
                                                             const std::vector<SatelliteECEFInput>& satList,
                                                             const ReceiverFrontEndConfig& baseRxCfg,
                                                             const TrackingLoopConfig& baseTrkCfg,
                                                             const std::vector<ActiveJammerInput>& activeJammers,
                                                             const ConstellationConfig& constCfg,
                                                             float losAccel_m_s2,
                                                             float losJerk_m_s3,
                                                             const Eigen::Vector3f* accel_ned_m_s2,
                                                             const Eigen::Vector3f* jerk_ned_m_s3) const {
    ConstellationEpochResult res = {};
    res.hdop = 99.9f; res.vdop = 99.9f; res.pdop = 99.9f; res.gdop = 99.9f;
    res.ndop = 99.9f; res.edop = 99.9f; res.tdop = 99.9f;
    res.sigma_pos_total_ned_m.setZero();
    res.sigma_pos_excess_ned_m.setZero();
    res.sigma_vel_excess_ned_m_s.setZero();

    const Eigen::Vector3d r_eb_e = curvilinearToECEF(L_b, lambda_b, h_b);
    const Eigen::Matrix3d Ce_n   = computeCen(L_b, lambda_b);
    const double mask_rad        = static_cast<double>(std::max(0.0f, constCfg.elevationMask_deg)) * DEG2RAD;
    const float safeUere_m       = std::max(constCfg.nominalUERE_m, 0.25f);

    res.channels.reserve(satList.size());

    // Penampung indeks kanal yang terkunci untuk menyusun Matriks Geometri H_G^n
    std::vector<size_t> lockedPosIndices;
    std::vector<size_t> lockedVelIndices;
    std::set<int> activeConstSet;

    for (size_t i = 0; i < satList.size(); ++i) {
        const SatelliteECEFInput& sat = satList[i];

        // Filter konstelasi aktif sesuai pilihan user di Mission Planner
        if (sat.constellation == ConstellationSystem::GPS     && !constCfg.enableGPS)     continue;
        if (sat.constellation == ConstellationSystem::GLONASS && !constCfg.enableGLONASS) continue;
        if (sat.constellation == ConstellationSystem::GALILEO && !constCfg.enableGalileo) continue;
        if (sat.constellation == ConstellationSystem::BEIDOU  && !constCfg.enableBeiDou)  continue;

        res.totalTrackedCandidates++;

        SatelliteChannelStatus ch = {};
        ch.name          = sat.name;
        ch.noradId       = sat.noradId;
        ch.constellation = sat.constellation;
        ch.signalType    = mapConstellationToSignal(sat.constellation);
        ch.r_es_e_m      = sat.r_es_e_m;

        // Eq. (8.41) - ECEF Line-of-Sight Unit Vector u^e_as (Groves p. 341)
        const Eigen::Vector3d dr_e = sat.r_es_e_m - r_eb_e;
        const double range_m       = std::max(dr_e.norm(), 1.0);
        const Eigen::Vector3d u_e  = dr_e / range_m;

        // Eq. (8.39) & (2.150) - Transformasi LOS ECEF -> Local NED (Groves p. 341 & 345)
        const Eigen::Vector3d u_n_d = Ce_n * u_e;
        ch.u_as_n       = u_n_d.cast<float>();
        ch.slantRange_m = static_cast<float>(range_m);

        // Radius jangkauan pancaran satelit (surface visibility footprint utk elev >= mask_rad)
        const double r_sat_norm = std::max(sat.r_es_e_m.norm(), R_0 + 1000.0);
        const double cos_arg    = std::max(-1.0, std::min(1.0, (R_0 / r_sat_norm) * std::cos(mask_rad)));
        const double psi_rad    = std::max(0.0, std::acos(cos_arg) - mask_rad);
        ch.footprintRadius_km   = static_cast<float>((psi_rad * R_0) / 1000.0);

        // Eq. (8.57) - Satellite Elevation & Azimuth in Local NED (Groves p. 344)
        const double elev_ned_rad = -std::asin(std::max(-1.0, std::min(u_n_d(2), 1.0)));
        const double azim_ned_rad =  std::atan2(u_n_d(1), u_n_d(0));
        ch.elev_ned_deg = static_cast<float>(elev_ned_rad * RAD2DEG);
        ch.azim_ned_deg = static_cast<float>(azim_ned_rad * RAD2DEG);

        // Eq. (2.12) & (2.14) - Transformasi LOS ke Body Frame untuk efek Antenna Tilt (Groves p. 36)
        ch.u_as_b = cn_b.transpose() * ch.u_as_n;
        const float elev_body_rad = -std::asin(std::max(-1.0f, std::min(ch.u_as_b(2), 1.0f)));
        ch.elev_body_deg = elev_body_rad * static_cast<float>(RAD2DEG);

        // Gerbang Visibilitas 1: Elevation Masking Angle (Groves Section 8.1.4, p. 310)
        ch.isAboveMask = (ch.elev_ned_deg >= constCfg.elevationMask_deg);
        if (!ch.isAboveMask) {
            ch.isVisible   = false;
            ch.lockState   = TrackingLockState::LOST_LOCK;
            ch.visualState = SatelliteVisualState::BELOW_MASK;
            res.channels.push_back(ch);
            continue;
        }

        // Gerbang Visibilitas 2: Raycast Gedung 3D Antigravity atau Body Masking Drone
        const bool bodyBlocked = constCfg.enableBodyMasking && (ch.elev_body_deg < -5.0f);
        if (sat.isBlockedByObstacle || bodyBlocked) {
            ch.isVisible   = false;
            ch.lockState   = TrackingLockState::LOST_LOCK;
            ch.visualState = SatelliteVisualState::OBSTRUCTED_NLOS;
            res.obstructedCount++;
            res.channels.push_back(ch);
            continue;
        }

        ch.isVisible = true;
        res.visibleCount++;

        // Evaluasi Jamming PER-SATELIT (Tahap 2 & Tahap 3) dengan Gain Antena Elevasi Tiap Satelit!
        // Kaplan (PDF 1) Section 9.2.2.2, p. 562: Gain FRPA bergantung pada elevasi satelit
        ReceiverFrontEndConfig svRxCfg = baseRxCfg;
        svRxCfg.signalType = ch.signalType;
        ch.antennaGain_Gsv_dBic   = corrModule.computeReceiverAntennaGain(elev_body_rad, JammerPolarization::RHCP);
        svRxCfg.gainTowardSV_dBic = ch.antennaGain_Gsv_dBic;

        TrackingLoopConfig svTrkCfg = baseTrkCfg;
        svTrkCfg.usePilotChannel = (ch.signalType == GNSSSignalType::GALILEO_E1_OS ||
                                    ch.signalType == GNSSSignalType::GPS_L5_Q5 ||
                                    ch.signalType == GNSSSignalType::GPS_L1C_PILOT);

        // Proyeksi dinamika wahana per-satelit sepanjang vektor LOS jika vektor 3D diberikan
        const float svLosAccel = (accel_ned_m_s2 != nullptr)
                                     ? std::abs(accel_ned_m_s2->dot(ch.u_as_n))
                                     : losAccel_m_s2;
        const float svLosJerk  = (jerk_ned_m_s3 != nullptr)
                                     ? std::abs(jerk_ned_m_s3->dot(ch.u_as_n))
                                     : losJerk_m_s3;

        const CorrelatorResult cRes   = corrModule.evaluateCorrelator(svRxCfg, activeJammers);
        const TrackingLoopResult tRes = trkModule.evaluateTrackingLoop(svRxCfg, cRes, svTrkCfg,
                                                                       svLosAccel, svLosJerk);

        // Model UERE nominal bergantung elevasi (iono/tropo/multipath ~ 1/sin(E)) + noise tracking
        const float sinElevClamp   = std::max(static_cast<float>(std::sin(elev_ned_rad)), 0.15f);
        const float sigma_env_m    = safeUere_m / sinElevClamp;
        const float sigma_tot_m    = std::sqrt(sigma_env_m * sigma_env_m +
                                               tRes.sigma_rho_total_m * tRes.sigma_rho_total_m);

        ch.eff_CN0_dBHz            = cRes.effective_CN0_dBHz;
        ch.sigma_rho_total_m       = sigma_tot_m;
        ch.sigma_rho_excess_m      = tRes.sigma_rho_excess_m;
        ch.sigma_rhodot_total_m_s  = std::max(tRes.sigma_rhodot_total_m_s, 0.02f);
        ch.sigma_rhodot_excess_m_s = tRes.sigma_rhodot_excess_m_s;
        ch.lockState               = tRes.lockState;

        if (tRes.lockState == TrackingLockState::LOST_LOCK) {
            ch.isUsedInFix = false;
            ch.visualState = SatelliteVisualState::JAMMED_LOST_LOCK;
        } else {
            ch.isUsedInFix = true;
            lockedPosIndices.push_back(res.channels.size());
            if (tRes.px4_vel_ned_valid) {
                lockedVelIndices.push_back(res.channels.size());
            }
            activeConstSet.insert(static_cast<int>(ch.constellation));

            // Warna status visual Antigravity: Hijau jika penurunan C/N0 < 3 dB & PLL lock, selain itu Kuning
            const float cn0Drop_dB = cRes.unjammed_CN0_dBHz - cRes.effective_CN0_dBHz;
            ch.visualState = (tRes.lockState == TrackingLockState::FULL_LOCK_PLL && cn0Drop_dB < 3.0f)
                                 ? SatelliteVisualState::LOCKED_HEALTHY
                                 : SatelliteVisualState::LOCKED_DEGRADED;
        }

        res.channels.push_back(ch);
    }

    // Seleksi kanal aktif realistis receiver GNSS (seperti u-blox M8/M9/PX4: batas maxTrackedChannels)
    // Menjaga keseimbangan antar-konstelasi (ambil minimal 2 satelit terbaik per konstelasi lalu isi sisa terbaik)
    if (constCfg.maxTrackedChannels > 0 &&
        static_cast<int>(lockedPosIndices.size()) > constCfg.maxTrackedChannels) {
        const int maxCh = constCfg.maxTrackedChannels;
        auto scoreChannel = [&](size_t idx) -> float {
            const SatelliteChannelStatus& c = res.channels[idx];
            return c.elev_ned_deg * 0.65f + c.eff_CN0_dBHz;
        };

        std::vector<size_t> sortedAll = lockedPosIndices;
        std::sort(sortedAll.begin(), sortedAll.end(), [&](size_t a, size_t b) {
            return scoreChannel(a) > scoreChannel(b);
        });

        std::vector<size_t> selected;
        selected.reserve(static_cast<size_t>(maxCh));
        std::vector<bool> picked(res.channels.size(), false);
        int perConstCount[4] = {0, 0, 0, 0};

        // Pass 1: ambil hingga 3 satelit kualitas tertinggi dari tiap konstelasi agar multi-GNSS seimbang
        for (size_t k = 0; k < sortedAll.size() && static_cast<int>(selected.size()) < maxCh; ++k) {
            const size_t idx = sortedAll[k];
            const int ci = static_cast<int>(res.channels[idx].constellation);
            if (ci >= 0 && ci < 4 && perConstCount[ci] < 3) {
                selected.push_back(idx);
                picked[idx] = true;
                perConstCount[ci]++;
            }
        }
        // Pass 2: isi sisa slot kanal dengan satelit skor tertinggi berikutnya
        for (size_t k = 0; k < sortedAll.size() && static_cast<int>(selected.size()) < maxCh; ++k) {
            const size_t idx = sortedAll[k];
            if (!picked[idx]) {
                selected.push_back(idx);
                picked[idx] = true;
            }
        }

        // Tandai hanya kanal terpilih sebagai isUsedInFix = true dan bangun ulang lockedVelIndices & activeConstSet
        std::set<size_t> velSet(lockedVelIndices.begin(), lockedVelIndices.end());
        for (size_t k = 0; k < lockedPosIndices.size(); ++k) {
            const size_t idx = lockedPosIndices[k];
            res.channels[idx].isUsedInFix = picked[idx];
        }
        lockedPosIndices = selected;
        lockedVelIndices.clear();
        activeConstSet.clear();
        for (size_t k = 0; k < lockedPosIndices.size(); ++k) {
            const size_t idx = lockedPosIndices[k];
            activeConstSet.insert(static_cast<int>(res.channels[idx].constellation));
            if (velSet.count(idx) > 0) {
                lockedVelIndices.push_back(idx);
            }
        }
    }

    res.lockedCount              = static_cast<int>(lockedPosIndices.size());
    res.activeConstellationCount = static_cast<int>(activeConstSet.size());

    // Jumlah parameter tidak diketahui: 3 posisi NED + (1 clock bias atau K clock bias per konstelasi)
    // Groves Ch. 7 Section 7.1.4.1 (p. 263-264) & Ch. 8 Section 8.4.5 (p. 330)
    const int numClockCols = (constCfg.solveInterSystemBias && res.activeConstellationCount > 0)
                                 ? res.activeConstellationCount
                                 : 1;
    const int numParams = 3 + numClockCols;

    if (res.lockedCount < numParams) {
        res.hasValid3DFix     = false;
        res.px4_fix_type      = 0;
        res.px4_vel_ned_valid = false;
        return res;
    }

    // Petakan tiap konstelasi aktif ke indeks kolom bias jam (0 .. numClockCols - 1)
    std::vector<int> constOrder(activeConstSet.begin(), activeConstSet.end());
    auto getClockColIndex = [&](ConstellationSystem sys) -> int {
        if (!constCfg.solveInterSystemBias) return 0;
        for (size_t k = 0; k < constOrder.size(); ++k) {
            if (constOrder[k] == static_cast<int>(sys)) return static_cast<int>(k);
        }
        return 0;
    };

    // =====================================================================================
    // Susun Matriks Geometri H_G^n (m x numParams) - Groves Eq. (7.40), (7.52), & (7.58)
    // =====================================================================================
    const int m = res.lockedCount;
    Eigen::MatrixXd H_G = Eigen::MatrixXd::Zero(m, numParams);
    Eigen::VectorXd var_rho_tot = Eigen::VectorXd::Zero(m);
    Eigen::VectorXd var_rho_ex  = Eigen::VectorXd::Zero(m);
    Eigen::VectorXd w_pos       = Eigen::VectorXd::Ones(m);

    for (int r = 0; r < m; ++r) {
        const SatelliteChannelStatus& ch = res.channels[lockedPosIndices[static_cast<size_t>(r)]];
        H_G(r, 0) = -static_cast<double>(ch.u_as_n(0));
        H_G(r, 1) = -static_cast<double>(ch.u_as_n(1));
        H_G(r, 2) = -static_cast<double>(ch.u_as_n(2));
        H_G(r, 3 + getClockColIndex(ch.constellation)) = 1.0;

        const double sigTot = std::max(static_cast<double>(ch.sigma_rho_total_m), 0.1);
        var_rho_tot(r) = sigTot * sigTot;
        var_rho_ex(r)  = static_cast<double>(ch.sigma_rho_excess_m) * static_cast<double>(ch.sigma_rho_excess_m);
        w_pos(r)       = constCfg.useWeightedLeastSquares ? (1.0 / var_rho_tot(r)) : 1.0;
    }

    // Eq. (7.50)-(7.57) - Cofactor Matrix Pi = (H_G^T * H_G)^(-1) untuk Real-Time DOP (Groves p. 295-296)
    const Eigen::MatrixXd HtH = H_G.transpose() * H_G;
    Eigen::FullPivLU<Eigen::MatrixXd> lu(HtH);
    if (!lu.isInvertible() || std::abs(lu.determinant()) < 1.0e-12) {
        res.hasValid3DFix     = false;
        res.px4_fix_type      = 0;
        res.px4_vel_ned_valid = false;
        return res;
    }

    const Eigen::MatrixXd Pi = lu.inverse();
    const double D_N2 = std::max(Pi(0, 0), 0.0);
    const double D_E2 = std::max(Pi(1, 1), 0.0);
    const double D_D2 = std::max(Pi(2, 2), 0.0);
    const double D_T2 = std::max(Pi(3, 3), 0.0);

    res.hasValid3DFix = true;
    res.px4_fix_type  = 3;
    res.ndop          = static_cast<float>(std::sqrt(D_N2));
    res.edop          = static_cast<float>(std::sqrt(D_E2));
    res.vdop          = static_cast<float>(std::sqrt(D_D2));
    res.hdop          = static_cast<float>(std::sqrt(D_N2 + D_E2));             // Groves Eq. (7.53), p. 295
    res.pdop          = static_cast<float>(std::sqrt(D_N2 + D_E2 + D_D2));
    res.tdop          = static_cast<float>(std::sqrt(D_T2));
    res.gdop          = static_cast<float>(std::sqrt(D_N2 + D_E2 + D_D2 + D_T2));

    // WLS Covariance P_pos_tot = (H_G^T * W * H_G)^(-1) & WLS Excess Covariance (Groves Eq. 7.47 / Flowchart)
    const Eigen::MatrixXd HtWH = H_G.transpose() * w_pos.asDiagonal() * H_G;
    Eigen::FullPivLU<Eigen::MatrixXd> luW(HtWH);
    Eigen::MatrixXd K_est;
    Eigen::MatrixXd P_pos_tot;

    if (constCfg.useWeightedLeastSquares && luW.isInvertible() && std::abs(luW.determinant()) >= 1.0e-18) {
        P_pos_tot = luW.inverse();
        K_est     = P_pos_tot * H_G.transpose() * w_pos.asDiagonal();
    } else {
        K_est     = Pi * H_G.transpose();
        P_pos_tot = K_est * var_rho_tot.asDiagonal() * K_est.transpose();
    }
    const Eigen::MatrixXd P_pos_ex = K_est * var_rho_ex.asDiagonal() * K_est.transpose();

    const float sig_tN = static_cast<float>(std::sqrt(std::max(P_pos_tot(0, 0), 0.0)));
    const float sig_tE = static_cast<float>(std::sqrt(std::max(P_pos_tot(1, 1), 0.0)));
    const float sig_tD = static_cast<float>(std::sqrt(std::max(P_pos_tot(2, 2), 0.0)));
    res.sigma_pos_total_ned_m = Eigen::Vector3f(sig_tN, sig_tE, sig_tD);
    res.eph_total_m           = std::sqrt(sig_tN * sig_tN + sig_tE * sig_tE);
    res.epv_total_m           = sig_tD;

    const float sig_pN = static_cast<float>(std::sqrt(std::max(P_pos_ex(0, 0), 0.0)));
    const float sig_pE = static_cast<float>(std::sqrt(std::max(P_pos_ex(1, 1), 0.0)));
    const float sig_pD = static_cast<float>(std::sqrt(std::max(P_pos_ex(2, 2), 0.0)));

    res.sigma_pos_excess_ned_m = Eigen::Vector3f(sig_pN, sig_pE, sig_pD);
    res.eph_excess_m           = std::sqrt(sig_pN * sig_pN + sig_pE * sig_pE);
    res.epv_excess_m           = sig_pD;

    // Kovariansi Kecepatan NED jika cukup satelit memiliki kunci Doppler/FLL valid
    const int mv = static_cast<int>(lockedVelIndices.size());
    if (mv >= numParams) {
        Eigen::MatrixXd H_v = Eigen::MatrixXd::Zero(mv, numParams);
        Eigen::VectorXd var_vel_ex = Eigen::VectorXd::Zero(mv);
        Eigen::VectorXd w_vel      = Eigen::VectorXd::Ones(mv);

        for (int r = 0; r < mv; ++r) {
            const SatelliteChannelStatus& ch = res.channels[lockedVelIndices[static_cast<size_t>(r)]];
            H_v(r, 0) = -static_cast<double>(ch.u_as_n(0));
            H_v(r, 1) = -static_cast<double>(ch.u_as_n(1));
            H_v(r, 2) = -static_cast<double>(ch.u_as_n(2));
            H_v(r, 3 + getClockColIndex(ch.constellation)) = 1.0;

            const double sigVTot = std::max(static_cast<double>(ch.sigma_rhodot_total_m_s), 0.01);
            var_vel_ex(r) = static_cast<double>(ch.sigma_rhodot_excess_m_s) *
                            static_cast<double>(ch.sigma_rhodot_excess_m_s);
            w_vel(r)      = constCfg.useWeightedLeastSquares ? (1.0 / (sigVTot * sigVTot)) : 1.0;
        }

        const Eigen::MatrixXd HvWHv = H_v.transpose() * w_vel.asDiagonal() * H_v;
        Eigen::FullPivLU<Eigen::MatrixXd> luv(HvWHv);
        if (luv.isInvertible() && std::abs(luv.determinant()) >= 1.0e-18) {
            const Eigen::MatrixXd Piv   = luv.inverse();
            const Eigen::MatrixXd Kv_ls = Piv * H_v.transpose() * w_vel.asDiagonal();
            const Eigen::MatrixXd P_vel = Kv_ls * var_vel_ex.asDiagonal() * Kv_ls.transpose();

            const float sig_vN = static_cast<float>(std::sqrt(std::max(P_vel(0, 0), 0.0)));
            const float sig_vE = static_cast<float>(std::sqrt(std::max(P_vel(1, 1), 0.0)));
            const float sig_vD = static_cast<float>(std::sqrt(std::max(P_vel(2, 2), 0.0)));

            res.px4_vel_ned_valid        = true;
            res.sigma_vel_excess_ned_m_s = Eigen::Vector3f(sig_vN, sig_vE, sig_vD);
            res.s_var_excess_m_s         = std::sqrt(sig_vN * sig_vN + sig_vE * sig_vE);
        }
    }

    return res;
}