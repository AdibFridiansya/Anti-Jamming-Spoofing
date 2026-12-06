#ifndef JAMMING_PROPAGATION_H
#define JAMMING_PROPAGATION_H

#include <Eigen/Dense>
#include <cmath>

// Model lingkungan propagasi sesuai Kaplan (PDF 1) Ch. 9, Section 9.2.2.4 & Section 9.4.2
enum class PropagationModelType {
    FREE_SPACE,                 // Kaplan Eq. (9.27), p. 571
    HATA_URBAN_SMALL_MED_CITY,  // Kaplan Eq. (9.28)-(9.30), p. 574
    HATA_URBAN_LARGE_CITY,      // Kaplan Eq. (9.28)-(9.29) & (9.31), p. 574
    HATA_SUBURBAN,              // Kaplan Eq. (9.32), p. 575
    HATA_OPEN_AREA,             // Kaplan Eq. (9.33), p. 575
    ERCEG_HILLY_MOD_HEAVY_TREE, // Kaplan Eq. (9.55) & Table 9.12 Col 1, p. 594-595
    ERCEG_HILLY_LIGHT_TREE,     // Kaplan Eq. (9.55) & Table 9.12 Col 2, p. 594-595
    ERCEG_FLAT_LIGHT_TREE       // Kaplan Eq. (9.55) & Table 9.12 Col 3, p. 594-595
};

// Struktur Konfigurasi Titik Jammer (Ditempatkan User pada Peta Mission Planner)
struct JammerNodeConfig {
    bool isEnabled;
    double startTime_s;         // Waktu mulai jammer menyala (detik)
    double endTime_s;           // Waktu selesai jammer menyala (detik)

    // Posisi Geodetik Jammer
    double L_j;                 // Latitude jammer (rad)
    double lambda_j;            // Longitude jammer (rad)
    double h_j;                 // Altitude ellipsoid jammer (m)

    // Parameter Pemancar RF - Kaplan Section 9.2.2.4, p. 571
    float freq_MHz;             // f [MHz]: Frekuensi pembawa jammer (misal L1 = 1575.42 MHz)
    float transmitPower_W;      // J_t: Daya pancar jammer ke antena (W)
    float antennaGain_dBic;     // (G_t)_dB: Gain antena pemancar jammer (dBic)
    float baseHeightAGL_m;      // h_base [m]: Tinggi antena jammer di atas tanah (m)

    // Parameter Lingkungan & Penghalang - Kaplan Section 9.4, p. 591-599
    PropagationModelType propModel;

    // Section 9.4.1 - Vegetation, Eq. (9.54), p. 593
    float vegetationDepth_m;    // d [m]: Tebal lintasan menembus vegetasi (m)
    bool isVegetationInLeaf;    // true = pohon berdaun (+30% atenuasi dB)

    // Section 9.4.3 - Man-Made Structures, Eq. (9.57) & (9.58), p. 598
    float roofLoss_dB;          // L_roof: Roof penetration loss (dB)
    int numFloorsPenetrated;    // n_floor: Jumlah lantai ditembus
    float floorLoss_dB;         // L_floor: Loss per lantai (dB)
    float exteriorWallLoss_dB;  // L_ext: Exterior wall penetration loss (dB), Table 9.13
    int numInteriorWalls;       // n_int: Jumlah dinding dalam ditembus
    float interiorWallLoss_dB;  // L_int: Loss per dinding dalam (dB)
};

// Struktur Keluaran Tahap 1 (Geometri 3D & Daya Jammer Tiba di Input Antena Wahana)
struct PropagationResult {
    bool isJammerActive;        // Status aktif jammer pada timestamp saat ini
    bool isBeyondHorizon;       // Groves Eq. (7.45) & Kaplan Section 9.2.3
    float jammerFreq_MHz;       // Frekuensi pembawa jammer (MHz) untuk cek in-band multi-konstelasi

    Eigen::Vector3f r_bj_n;     // Vektor posisi relatif wahana-ke-jammer di Local NED [d_N, d_E, d_D]^T (m)
    float slantRange_m;         // d: Range to jammer (m) - Kaplan Eq. (9.27)

    float elevAngle_ned_rad;    // Groves Eq. (8.57) - Sudut elevasi terhadap horison NED (rad)
    float azimAngle_ned_rad;    // Groves Eq. (8.57) - Sudut azimuth terhadap Utara NED (rad)

    float elevAngle_body_rad;   // Sudut elevasi jammer relatif bidang antena wahana (rad) - Antenna Tilt
    float azimAngle_body_rad;   // Sudut azimuth jammer relatif sumbu X body wahana (rad)

    float eirp_dBW;             // (EIRP)_dB: Effective isotropic radiated power of jammer (dBW)
    float pathLoss_dB;          // (L_p)_dB: Jammer power propagation loss (dB)
    float blockageLoss_dB;      // Excess loss akibat vegetasi (Eq. 9.54) + gedung (Eq. 9.57-9.58) (dB)
    float incidentPower_Jr_dBW; // (J_r)_dB: Incident jammer power at antenna input (dBW)
};

class JammingPropagation {
public:
    JammingPropagation();

    // Eq. (9.26) - Incident Jammer Power Computation (Kaplan)
    PropagationResult computePropagation(double currentTime_s,
                                         double L_b, double lambda_b, double h_b,
                                         float mobileHeightAGL_m,
                                         const Eigen::Matrix3f& cn_b,
                                         const JammerNodeConfig& jammer) const;

private:
    // Konstanta WGS-84 & Fisika - Groves Ch. 2 Table 2.1 (p. 56)
    static constexpr double R_0      = 6378137.0;
    static constexpr double E_SQR    = 0.00669437999014;
    static constexpr double C_LIGHT  = 299792458.0;
    static constexpr double PI_VAL   = 3.14159265358979323846;

    // Eq. (2.105) & (2.106) - Earth Radii of Curvature (Groves)
    void computeEarth(double L_b, double& RN_Lb, double& RE_Lb) const;

    // Eq. (9.27) - Free-Space Propagation Loss (Kaplan)
    float computeFreeSpaceLoss(float d_m, float freq_MHz) const;

    // Eq. (9.28) - (9.33) - Hata & Modified Hata Path Loss (Kaplan)
    float computeHataLoss(float d_km, float freq_MHz,
                          float h_base_m, float h_mobile_m,
                          PropagationModelType modelType) const;

    // Eq. (9.55) & Table 9.12 - Erceg Propagation Loss Model (Kaplan)
    float computeErcegLoss(float d_m, float freq_MHz,
                           float h_base_m,
                           PropagationModelType modelType) const;

    // Eq. (9.54), (9.57), & (9.58) - Vegetation and Building Penetration Loss (Kaplan)
    float computeBlockageLoss(const JammerNodeConfig& jammer) const;
};

#endif // JAMMING_PROPAGATION_H