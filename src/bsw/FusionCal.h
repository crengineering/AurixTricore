/**********************************************************************************************************************
 * \file FusionCal.h
 * \brief Live-tunable parameters for the attitude and navigation filters.
 *
 * Every constant the estimator is tuned by, in one XCP-writable block, so a
 * tuning pass does not need a rebuild and a reflash.
 *
 * WHY THIS EXISTS. The filters are tuned against measured sensor behaviour, and
 * the measurements that matter most cannot be taken on a bench: `sigmaAccD` was
 * set from a board sitting on a desk, and motors turning will change it by more
 * than any other single factor. Re-flashing between every attempt makes that a
 * bad afternoon; a calibration block makes it a slider. The same already
 * applies to the diagnostics thresholds in `Xcp_Cal` — this is that pattern,
 * applied to the estimator.
 *
 * ⚠️ **RAM ONLY.** Like `Xcp_Cal`, and deliberately: a tuning experiment must
 * never be able to leave the vehicle in a state it cannot be reset out of.
 * Power-cycle and you are back to the compiled defaults in `FusionCal_init()`,
 * which are the values documented in `docs/FUSION.md` §2. When a value has
 * earned its place, change the default in code — do not rely on the block.
 *
 * ⚠️ **Read every tick, not latched.** Writes take effect on the next filter
 * update, which is the point. It also means a nonsense value takes effect just
 * as fast, so the consumers clamp what would break the arithmetic (a variance
 * must stay positive) rather than trusting the master.
 *
 * A separate block rather than more of `Xcp_Cal` because ownership follows the
 * code: `Diagnostics.c` owns its thresholds, the estimator owns these. Mixing
 * them would mean two modules writing defaults into one struct.
 *********************************************************************************************************************/
#ifndef FUSIONCAL_H
#define FUSIONCAL_H

#include "Ifx_Types.h"

/* Next free 256-byte slot after Xcp_Fusion (0x70030500). */
/* XCP_FUSIONCAL_ADDR deleted, T5 (docs/MEMORY_PLACEMENT.md): Xcp.c's
 * whitelist now uses (uint32)&g_fusionCal, so Lcf_Tasking_Tricore_Tc.lsl
 * (LCF_XCP_FUSIONCAL_START) is the only place 0x70030600 is written down. */
#define XCP_FUSIONCAL_MAGIC  0x4C414346u        /* "FCAL" */
#define XCP_FUSIONCAL_SIZE   116u
#define XCP_FUSIONCAL_SLOT   256u        /* the slot between two XCP blocks */

/* Layout (little-endian, all 4-byte aligned; verify against
 * FusionCal.src after any edit — TASKING aligns uint32 to 2 bytes):
 *
 *   0x00  uint32  magic         0x4C414346, firmware-written, not writable
 *   --- attitude (Ahrs.c) ---
 *   0x04  float32 twoKpAcc      accelerometer correction gain [1/s]
 *   0x08  float32 twoKpMag      magnetometer correction gain [1/s]
 *   0x0C  float32 twoKi         gyro-bias integral gain [1/s^2]
 *   --- vertical channel (fusion.c) ---
 *   0x10  float32 sigmaAccD     accel process noise PSD, down [m/s^2/sqrt(Hz)]
 *                               ⚠️ was a per-tick sigma [m/s^2] before the
 *                               PSD reparametrisation (docs/NAV_TUNING.md);
 *                               A2L characteristic renamed so a stale saved
 *                               tuning file cannot write the old 32x value
 *   0x14  float32 sigmaBaro     barometer noise [m] (R is this SQUARED)
 *   0x18  float32 sigmaBaroRw   barometer bias random walk [m/sqrt(s)]
 *   0x1C  float32 tauBaroBias   barometer bias mean-reversion [s]
 *   --- horizontal channels (fusion.c) ---
 *   0x20  float32 sigmaAccH     accel process noise PSD, horizontal
 *                               [m/s^2/sqrt(Hz)] -- same ⚠️ as sigmaAccD
 *   0x24  float32 sigmaGnssVel  GNSS velocity noise [m/s]
 *   0x28  float32 gnssPosRScale multiplies the GNSS position R. >1 tells the
 *                               filter its position fixes are less independent
 *                               than hAcc implies — see docs/FUSION.md section 7
 *   --- gates (both) ---
 *   0x2C  float32 gateSigmaSq   outlier gate, in sigma squared
 *   0x30  float32 gateMinM      absolute floor on the barometer gate [m]
 *   --- accelerometer bias (fusion.c), taken from reserved[0] -- no offset
 *       change, no field movement ---
 *   0x34  float32 sigmaAccRw    accel bias random walk [m/s^2/sqrt(s)],
 *                               shared by all three channels. Already
 *                               rate-invariant, unlike sigmaAccD/sigmaAccH
 *                               above, so this is only a live-tuning wire-up
 *   --- vertical plausibility limits (fusion.c), taken from reserved[0..1] --
 *       no offset change, no field movement ---
 *   0x38  float32 velDMax       |vertical speed| above which the estimate is
 *                               re-acquired and verticalOk drops [m/s]
 *   0x3C  float32 accBiasDMax   |down accelerometer bias| above which verticalOk
 *                               drops [m/s^2]
 *
 *   --- magnetometer calibration, moved here from Xcp_Nvm in v1.19.28
 *       (Chris, 2026-10-19: "no NVM, flash defaults with a calibration
 *       possibility"). The measured set of THIS board is the compiled
 *       default (FCAL_MAG_* in FusionCal.c = calibration/board.json), so a
 *       reflash comes up calibrated; the block lets tools/mag_cal.py try a
 *       new fit live before it is committed to code. SENSOR frame. ---
 *   0x40  float32 magOff[3]     hard-iron offset X/Y/Z [gauss], subtracted first
 *   0x4C  float32 magScale[3]   soft-iron scale X/Y/Z, dimensionless (1.0 = none)
 *   0x58  float32 magDeclDeg    magnetic declination [deg], east positive;
 *                               applied at the AHRS output, not in the filter
 *
 *   --- rotor-vibration notch (ImuFilter.c, CPU1, in front of the AHRS) ---
 *   0x5C  float32 notchQ        quality of every notch stage, width = f0 / Q;
 *                               read every tick, clamped to > 0.5 by the reader
 *   0x60  uint32  notchEnable   bit 0: 1/rev stages, bit 1: 2/rev (blade pass)
 *                               stages; 0 = IMU raw into the AHRS (for the
 *                               before/after comparison on the frame)
 *   0x64  float32 accLpfHz      corner of the 2nd-order low-pass on the
 *                               accelerometer BEHIND the notches, in front of
 *                               the AHRS gate [Hz]; 0 (or anything outside
 *                               1 … 400) = off. Gyro is not low-passed here.
 *
 *   --- rotor-dependent barometer noise and GNSS-altitude slew (fusion.c,
 *       stage 2 of the vertical fix), appended at the END: nothing above moved ---
 *   0x68  float32 sigmaBaroSpin barometer noise while the rotors spin [m],
 *                               replaces sigmaBaro in R; default 0.6
 *   0x6C  float32 gnssAltSlewMps  largest rate GNSS altitude may move the
 *                               position [m/s]; 0 = GNSS-altitude update off;
 *                               NaN / absurd -> 0.001
 *   0x70  float32 rotorOnRpm    rotors count as spinning above this rpm on any
 *                               motor [rpm]; default 2000
 *   (struct ends at 0x74, the slot is 0x100)
 */
typedef struct
{
    uint32  magic;

    float32 twoKpAcc;
    float32 twoKpMag;
    float32 twoKi;

    float32 sigmaAccD;
    float32 sigmaBaro;
    float32 sigmaBaroRw;
    float32 tauBaroBias;

    float32 sigmaAccH;
    float32 sigmaGnssVel;
    float32 gnssPosRScale;

    float32 gateSigmaSq;
    float32 gateMinM;

    float32 sigmaAccRw;
    float32 velDMax;
    float32 accBiasDMax;

    float32 magOff[3];
    float32 magScale[3];
    float32 magDeclDeg;

    float32 notchQ;
    uint32  notchEnable;
    float32 accLpfHz;

    float32 sigmaBaroSpin;
    float32 gnssAltSlewMps;
    float32 rotorOnRpm;
} Xcp_FusionCal;

/* Compile-time invariants Xcp.c's write whitelist depends on (negative-array-size
 * idiom: TASKING rejects _Static_assert under this project's flags). The whitelist
 * itself bounds on sizeof(Xcp_FusionCal); these two say the claimed size has not
 * drifted below the struct and the struct still fits the 256-byte slot -- a field
 * past the slot would land in the next XCP block. */
/* cppcheck-suppress misra-c2012-2.3 ; deviation: the type itself is the check
 * (negative-array-size assertion), same as the generated LayoutAssert_gen.h. */
typedef char fusioncal_slot_covers_struct[
    (XCP_FUSIONCAL_SIZE >= sizeof(Xcp_FusionCal)) ? 1 : -1];
/* cppcheck-suppress misra-c2012-2.3 ; deviation: as above. */
typedef char fusioncal_struct_fits_slot[
    (sizeof(Xcp_FusionCal) <= XCP_FUSIONCAL_SLOT) ? 1 : -1];

/* Vertical plausibility limits -- public (like FCAL_NOTCH_Q) because fusion.c
 * uses them as the fallback of its FusionCal_positive() clamp. Aircraft numbers,
 * not filter constants. 5 m/s: well above anything this airframe flies in the
 * vertical, far below the +57 m/s the 2026-11-28 flight-2 filter ran to.
 * 0.5 m/s^2: the measured on-board down bias before take-off was -0.14. */
#define FCAL_VEL_D_MAX         (5.0f)
#define FCAL_ACC_BIAS_D_MAX    (0.5f)

/* Stage 2 defaults, public like the others above: fusion.c / NavTask.c use them
 * as the fallback of their sanitising reads. Aircraft numbers (measured
 * 2026-11-28: barometer sd 0.40-0.73 m with the rotors on).
 * Slew 0.001 m/s: the GNSS altitude may pull the position by 1 mm/s at most. */
#define FCAL_SIGMA_BARO_SPIN   (0.6f)
#define FCAL_GNSS_ALT_SLEW     (0.001f)
#define FCAL_ROTOR_ON_RPM      (2000.0f)

/* Accepted range of velDMax is 1..50 m/s and of accBiasDMax 0.1..5 m/s^2
 * (fusion.c); anything outside, NaN included, uses the default above. */

/* notchEnable bits (ImuFilter.c) */
#define FCAL_NOTCH_ENABLE_H1   (0x1u)   /* 1/rev stages (unbalance)   */
#define FCAL_NOTCH_ENABLE_H2   (0x2u)   /* 2/rev stages (blade pass)  */

/* Notch defaults -- public (unlike the other FCAL_* in FusionCal.c) because the
 * reader uses FCAL_NOTCH_Q as the fallback of its FusionCal_positive() clamp.
 * Q 5 per stage = 16 Hz wide at 80 Hz; four stages per harmonic stacked near the
 * same frequency widen the skirt (-1.9 dB at 60 Hz, -3.4 dB at 100 Hz on the host
 * probe, 2026-11-09), so a higher Q is the candidate once the 1 kHz spectrum is
 * in. Both harmonics on by default; 0 puts the raw IMU into the AHRS. */
#define FCAL_NOTCH_Q           (5.0f)
#define FCAL_NOTCH_ENABLE      (FCAL_NOTCH_ENABLE_H1 | FCAL_NOTCH_ENABLE_H2)

/* Accelerometer low-pass behind the notches (frame run 8c, 2026-11-09: with both
 * harmonic sets on, the residual |a| scatter of 0,15 g is broadband -- Q 3 … 8 made
 * no difference -- so the AHRS gate still sees only 20 … 25 % of the ticks inside its
 * ±5 % full-weight window). 15 Hz: ~-30 dB at 80 Hz, phase irrelevant on the gravity
 * reference, ~15 ms extra lag on accNed for the vertical fusion. 0 = off. */
#define FCAL_ACC_LPF_HZ        (15.0f)
#define FCAL_ACC_LPF_HZ_MIN    (1.0f)       /* below: off; also catches 0, negatives, NaN */
#define FCAL_ACC_LPF_HZ_MAX    (400.0f)     /* above: off; keeps the biquad clear of Nyquist */

extern volatile Xcp_FusionCal g_fusionCal;

/** Load the compiled defaults. Call once at start-up, before Fusion_init(). */
void FusionCal_init(void);

/** Upper bound on any accepted tuning value.
 *
 *  Exists because "reject the bad values" is not the same as "accept only the
 *  good ones". An earlier version tested only the lower side and +INFINITY
 *  sailed straight through, because inf > lo is perfectly true — a master can
 *  write that from the GUI, and it reached the estimator and turned a
 *  covariance into NaN.
 *
 *  The bound only has to exclude infinity and the absurd -- it is not a
 *  plausibility check on the tuning, which is the operator's business. Every
 *  real value here is under 1e3, so 1e9 rejects what it must without
 *  second-guessing a deliberate experiment. */
#define FUSIONCAL_MAX   (1.0e9f)

/** \return \p v when it is a usable tuning value, else \p def.
 *
 *  Usable means strictly above \p lo AND below FUSIONCAL_MAX, which rejects
 *  zero, negatives, NaN and both infinities. Called on every read, because
 *  these values arrive from an XCP master and can be anything at all. */
float32 FusionCal_positive(float32 v, float32 lo, float32 def);

#endif /* FUSIONCAL_H */
