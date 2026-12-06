#ifndef JAMMING_CORRELATOR_H
#define JAMMING_CORRELATOR_H

#include "JammingPropagation.h"
#include <vector>
#include <cmath>

// Jenis Sinyal GNSS Target - Groves Ch. 8 Tables 8.5, 8.7, 8.10, 8.12 & Kaplan Tables 9.3-9.5
enum class GNSSSignalType {
    GPS_L1_CA,          // 1575.42 MHz,  BPSK-R(1),   Rc = 1.023e6, (C_Ri)_dB = -158.5 dBW
    GPS_L1_PY,          // 1575.42 MHz,  BPSK-R(10),  Rc = 10.23e6, (C_Ri)_dB = -161.5 dBW
    GPS_L2_CL,          // 1227.60 MHz,  BPSK-R(1),   Rc = 1.023e6, (C_Ri)_dB = -163.0 dBW
    GPS_L5_Q5,          // 1176.45 MHz,  BPSK-R(10),  Rc = 10.23e6, (C_Ri)_dB = -157.9 dBW
    GPS_L1_M_TDDM,      // 1575.42 MHz,  BOCs(10,5),  Rc = 5.115e6, (C_Ri)_dB = -161.0 dBW
    GPS_L1C_PILOT,      // 1575.42 MHz,  MBOC,        Rc = 1.023e6, (C_Ri)_dB = -158.25 dBW
    GALILEO_E1_OS,      // 1575.42 MHz,  CBOC/MBOC,   Rc = 1.023e6, (C_Ri)_dB = -160.0 dBW
    BEIDOU_B1I,         // 1561.098 MHz, BPSK-R(2),   Rc = 2.046e6, (C_Ri)_dB = -166.0 dBW
    GLONASS_L1OF        // 1602.0 MHz,   BPSK-R(0.5), Rc = 0.511e6, (C_Ri)_dB = -161.0 dBW
};

// Jenis Spektrum Sinyal Jammer - Kaplan (PDF 1) Table 9.1 & Table 9.3, p. 550 & 560
enum class JammerWaveformType {
    NARROWBAND_CW,          // Case 1: Eq. (9.10) - Single tone / CW at spectral peak
    MATCHED_SPECTRUM,       // Case 2: Eq. (9.11)-(9.12) - Spectrum matched to GNSS signal
    WIDEBAND_BLWN_NULL,     // Case 3: Eq. (9.17) - Bandlimited white noise spanning null-to-null
    WIDEBAND_BLWN_CUSTOM,   // Case 3: Eq. (9.15) - Flat noise with custom bandwidth beta_i (Hz)
    WIDEBAND_PULSED         // Burst/Pulse jammer with duty cycle - Section 9.2.3.1, p. 586
};

// Polarisasi Antena Jammer - Kaplan Section 9.2.2.2, p. 563
enum class JammerPolarization {
    RHCP,                   // Right-Hand Circularly Polarized
    LINEAR                  // Linearly Polarized (~3 dB mismatch loss)
};

// Parameter Tambahan Sinyal untuk Setiap Node Jammer
struct JammerSignalConfig {
    JammerWaveformType waveform;
    JammerPolarization polarization;
    float customBandwidth_Hz;   // beta_i: Dipakai jika WIDEBAND_BLWN_CUSTOM (Eq. 9.15)
    float pulseDutyCycle;       // d_c in (0, 1]: Dipakai jika WIDEBAND_PULSED (Section 9.2.3.1)
};

// Konfigurasi Antena & RF Front-End Penerima GNSS - Kaplan Table 9.6, p. 565
struct ReceiverFrontEndConfig {
    GNSSSignalType signalType;

    float gainTowardSV_dBic;        // (G_SVi)_dB: Default = 1.5 dBic
    float antennaNoiseTemp_K;       // T_ant: Default = 100.0 K
    float noiseFigure_dB;           // (N_f)_dB: Default = 2.0 dB at 290 K
    float implLoss_dB;              // L_dB: Receiver implementation + A/D loss, Default = 2.0 dB
    float frontEndBandwidth_Hz;     // B_fe: Receiver front-end bandwidth (Hz) (Eq. 9.35)
    float lnaSaturationPower_dBW;   // Batas daya input RF saturasi LNA (dBW), misal -40.0 dBW

    bool enableCRPA;                // true = gunakan CRPA, false = FRPA standar
    int crpaNumElements;            // N: Jumlah elemen CRPA (max N - 1 nulls)
    float crpaNullDepth_dB;         // Kedalaman null-steering CRPA (-30 s/d -45 dB)
    bool enablePulseBlanking;       // true = pulse blanking aktif (Section 9.2.3.1)
    bool enableNarrowbandExcision;  // true = OFFT/ATF narrowband filter aktif (Section 9.2.3.1)
};

// Pasangan Input per Jammer untuk Evaluasi Korelator
struct ActiveJammerInput {
    PropagationResult prop;
    JammerSignalConfig sig;
};

// Struktur Keluaran Tahap 2
struct CorrelatorResult {
    float T_receiver_K;
    float N0_dBW_Hz;
    float Nt_dBW;
    float unjammed_Cs_dBW;
    float unjammed_CN0_dBHz;

    int activeJammerCount;
    int crpaNulledCount;
    bool isFrontEndSaturated;
    bool isCWLeakthroughRisk;

    float total_JS_dB;
    float total_Ci_Cs_dB;
    float effective_CN0_dBHz;
    float effective_CN0_linear_Hz;
    float chipRate_Rc;
    float minReceivedPower_CRi_dBW;
};

class JammingCorrelator {
public:
    JammingCorrelator();

    // Table 9.6 - Default Receiver Front-End Parameters (Kaplan p. 565)
    static ReceiverFrontEndConfig createDefaultReceiverConfig(GNSSSignalType sigType = GNSSSignalType::GPS_L1_CA);

    // Section 9.2.2.2 & Section 9.2.3 - FRPA Gain Pattern vs Body Elevation (Kaplan p. 562-563 & 585)
    // (Publik agar GNSSConstellation dapat menghitung G_SV per satelit sesuai elevasi body!)
    float computeReceiverAntennaGain(float elevAngle_body_rad,
                                     JammerPolarization jamPol) const;

    // Eq. (9.18), (9.21), (9.24) - Effective C/N0 Evaluation (Kaplan)
    CorrelatorResult evaluateCorrelator(const ReceiverFrontEndConfig& rxCfg,
                                        const std::vector<ActiveJammerInput>& jammers) const;

private:
    static constexpr double K_BOLTZMANN = 1.38e-23;
    static constexpr double T_REF_K     = 290.0;
    static constexpr float  RAD_TO_DEG  = 57.295779513f;

    // Groves Tables 8.5, 8.7, 8.10, 8.12 & Kaplan Tables 9.4-9.5
    void getSignalProperties(GNSSSignalType sigType, float& Rc_chips_s, float& CRi_dBW, float& freq_MHz) const;

    // Kaplan Eq. (9.10)-(9.17) & Table 9.3
    float computeQualityFactorQ(GNSSSignalType sigType,
                                const JammerSignalConfig& jamSig,
                                float Rc_chips_s) const;

    // Kaplan Eq. (9.20) & Eq. (9.35)
    void computeUnjammedFrontEnd(const ReceiverFrontEndConfig& rxCfg,
                                 float CRi_dBW,
                                 CorrelatorResult& out) const;
};

#endif // JAMMING_CORRELATOR_H