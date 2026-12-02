/**********************************************************************************************************************
 * \file fusion.c
 * \brief Navigation filter — see fusion.h.
 *********************************************************************************************************************/
#include "fusion.h"
#include "FusionCal.h"
#include "FusionLatch.h"
#include "SharedRam.h"
#include <math.h>

/* --- tuning: vertical channel -------------------------------------------- */

/* Accelerometer process noise driving the DOWN prediction, as a POWER
 * SPECTRAL DENSITY [m/s^2/sqrt(Hz)] -- NOT a per-tick sigma. This used to be
 * "the acceleration error held over one interval", which made the effective
 * noise inversely proportional to the update rate: raising the estimator
 * from 50 Hz to 1014 Hz (PR #15) silently divided it by 20.3 and stretched
 * the velocity correction time constant from 1.5 s to 6 s. See
 * docs/NAV_TUNING.md. The continuous white-noise-acceleration model used
 * below (fusion_chanPredict) integrates this PSD exactly, so the same value
 * now gives the same covariance growth at any tick rate.
 *
 * 0.0424 = 0.3 * sqrt(0.02): the old 50 Hz-tuned per-tick sigma (0.3 m/s^2 at
 * dt = 0.02 s) converted to the PSD it was equivalent to, which is well above
 * the measured noise floor (0.0144 m/s^2 over a 30 s bench record) because
 * the dominant error is not the sensor: it is attitude error feeding into the
 * projection, plus whatever the airframe does that a constant-acceleration
 * model does not describe. Raise it if the estimate lags, lower it if the
 * output is as noisy as the raw barometer. */
#define FUSION_SIGMA_A_D        (0.0424f)

/* Accelerometer bias random walk [m/s^2 per sqrt(s)]. Already rate-invariant
 * (applied as *dt below), unlike FUSION_SIGMA_A_D/A_H above -- untouched by
 * the PSD reparametrisation. Measured: the down-axis bias moved 0.0003 m/s^2
 * across 60 s at constant temperature, i.e. about 4e-5. Set higher so the
 * state can also follow thermal drift, which the bench record was too short
 * and too isothermal to show. Fallback for g_fusionCal.sigmaAccRw, which
 * makes this live-tunable (docs/NAV_TUNING.md section 4.3). */
#define FUSION_SIGMA_ACC_RW     (1.0e-4f)

/* Barometer noise [m], MEASURED on this board: 30 s at rest gave a standard
 * deviation of 0.0197 m, and the innovation of the running filter later
 * confirmed it at 0.0181 m. R is a VARIANCE, so it is that value squared — the
 * covariance algebra only adds up in squared units. */
#define FUSION_SIGMA_BARO       (0.0197f)

/* Barometer bias random walk [m per sqrt(s)]. This is the WEATHER, not the
 * sensor: the board sat still on the desk and the reported altitude walked
 * 0.19 m in 60 s. sqrt(60) * 0.025 reproduces that, so 0.025 it is.
 *
 * This is the reason the barometer gets a bias state at all. Its short-term
 * noise is 2 cm and its long-term wander is metres, and no single R describes
 * both — inflating R to cover the drift would throw away the 2 cm precision
 * that makes the barometer worth having. */
#define FUSION_SIGMA_BARO_RW    (0.025f)

/* ...and the time constant it reverts over [s].
 *
 * The barometer bias is NOT a free random walk, and modelling it as one has a
 * sting in the tail. Only the SUM (d + bias) is observable from a barometer;
 * split individually the two are free to wander in opposite directions
 * forever, so var(d) grows without bound even though the filter is tracking
 * altitude perfectly. Measured on the bench: var(d) reached 0.51 m^2 in 25 s
 * and was still climbing, which would eventually have hit FUSION_P_MAX and
 * tripped the health check for no real reason.
 *
 * Weather pressure does not actually wander to infinity, so the honest model
 * is mean-reverting: the bias decays toward zero over this time constant,
 * which gives var(bias) a steady state of sigma^2*tau/2 (about 0.43 m of
 * standard deviation here) and bounds var(d) with it. 600 s is the order of
 * time over which barometric pressure genuinely moves. */
#define FUSION_TAU_BARO_BIAS_S  (600.0f)

/* --- tuning: horizontal channels ----------------------------------------- */

/* Accelerometer process noise driving the NORTH/EAST prediction, as a PSD
 * [m/s^2/sqrt(Hz)] -- see FUSION_SIGMA_A_D above for why this is a PSD and
 * not a per-tick sigma. 0.0707 = 0.5 * sqrt(0.02), the same 50 Hz-equivalent
 * conversion. Larger than the vertical because the error source is
 * different: horizontal acceleration is contaminated by ATTITUDE error, and
 * one degree of roll or pitch error tips 0.17 m/s^2 of gravity straight into
 * the horizontal plane. This number is really a statement about how well the
 * AHRS is doing. */
#define FUSION_SIGMA_A_H        (0.0707f)

/* GNSS velocity noise [m/s]. UBX-NAV-PVT carries an sAcc field that this
 * driver does not decode; until it does, a fixed value covers a NEO-M9N with a
 * clear view. Pessimistic on purpose — velocity is the measurement that makes
 * the horizontal accelerometer bias observable, and over-trusting it would let
 * GNSS noise be absorbed as bias. */
#define FUSION_SIGMA_GNSS_VEL   (0.3f)

/* Floor on the reported horizontal accuracy [m]. The receiver is optimistic
 * about hAcc under a clear sky, and a too-small R makes the filter chase
 * multipath. */
#define FUSION_GNSS_HACC_MIN    (1.0f)

/* --- outlier gates -------------------------------------------------------- */

/* Reject a sample further than this many sigma from what the filter expected.
 * One corrupt reading otherwise yanks the estimate AND shrinks P as though it
 * were good information, after which the filter rejects the next genuine one. */
#define FUSION_GATE_SIGMA_SQ    (25.0f)

/* ...but never gate tighter than this, in metres.
 *
 * Measured 2026-08-26, and the reason this floor exists: with p00 converged to
 * 4.06e-05 the 5-sigma gate was only +/-0.104 m, and an ordinary 30 cm hand
 * lift already produced a 0.064 m innovation — 62 percent of the way to being
 * rejected. A gate that fires on real motion is worse than no gate: it drops
 * the barometer exactly when the filter needs it most.
 *
 * The gate is there to catch a CORRUPT reading, which is wrong by tens of
 * metres, not to police dynamics. A floor of 2 m separates the two cleanly. */
#define FUSION_GATE_MIN_M       (2.0f)

/* Same idea for GNSS, in units of the receiver-reported accuracy. */
#define FUSION_GNSS_GATE_K      (5.0f)
#define FUSION_GNSS_GATE_MIN_M  (10.0f)

/* ESCAPE HATCH for the barometer gate, and it is not optional.
 *
 * Rejecting a sample also skips the covariance update, so a filter whose state
 * has been thrown far off rejects every subsequent measurement — and because
 * the innovation grows with the diverging state faster than the gate threshold
 * grows with P, it never recovers on its own. Observed 2026-08-25: a knock
 * against the board (-8.2 g) left the estimate at 293 m and climbing, with
 * 4282 consecutive rejections at the full 50 Hz.
 *
 * ONE layer for the vertical channel: after FUSION_REJECT_MAX consecutive
 * BAROMETER rejects (0.5 s at 50 Hz) the state is simply wrong, so re-acquire
 * from the barometer rather than defend a fiction -- regardless of GNSS (the
 * run is the barometer's alone, see fusion_chanUpdate).
 *
 * The earlier second layer, doubling P on every reject so the gate reopened by
 * itself, is GONE for the vertical channel. Against a barometer that is wrong
 * for good (flight 2: +1.75 m offset, 0.7 m noise) it did the opposite of
 * helping: 2^n growth of the whole matrix, rounding it indefinite within 44 s,
 * and the re-acquisition it was meant to back up never ran. The horizontal
 * channels keep the inflation (GNSS position is not a relative sensor with a
 * bias state and no flight showed the failure there). */
#define FUSION_REJECT_INFLATE   (2.0f)
#define FUSION_REJECT_MAX       (25u)

/* Sanity bound on the acceleration input [m/s^2]. NOT a manoeuvre limit — real
 * flight accelerations must pass through untouched, that is what the
 * accelerometer is for. This catches only physically impossible values, i.e. a
 * corrupted SPI transfer, at roughly 10 g. */
#define FUSION_ACC_MAX          (100.0f)

/* Admissible bands for values arriving from outside, used by fusion_usable().
 * Deliberately generous -- these reject garbage, they do not police physics.
 * FUSION_ALT_MAX is well above any altitude this airframe reaches and well
 * below the point where float32 loses metre resolution. */
/* Bound on the relative sensor's offset [m]. METEOROLOGICAL, not numerical:
 * a barometer's zero drifts with the weather, and the weather does not move
 * the apparent altitude by more than a few tens of metres over a flight.
 *
 * This is the safety net for the one direction the filter cannot see. Only the
 * SUM (position + measBias) is observable from a barometer, so corrupt input
 * can drive the two apart without the innovation noticing -- measured at 438 m
 * after a 30 s corrupt burst, with the sum still correct to 0.2 mm and the
 * filter therefore looking perfectly healthy. Re-acquisition alone does not
 * fix it, because the split is driven again after the last reset, and mean
 * reversion at 600 s is far too slow to matter inside a flight. */
#define FUSION_MEASB_MAX        (50.0f)

#define FUSION_INPUT_MAX        (1.0e6f)
#define FUSION_ALT_MAX          (1.0e6f)

/* Sanity bounds on dt [s]. The IMU task measures ~1014 Hz on this board (was
 * 50 Hz before PR #15 -- this comment was stale). The lower bound keeps a
 * double call from dividing by nothing; the upper bound matters at boot, where
 * the first measured interval is whatever the STM counter happened to hold. */
#define FUSION_DT_MIN           (0.0001f)
#define FUSION_DT_MAX           (0.2f)

/* Initial covariance. Position and velocity within ~1 m and ~1 m/s; the
 * accelerometer bias within 0.1 m/s^2 (the measured value was 0.018). The
 * measurement-bias state starts at zero variance and gains it only when a
 * relative sensor is actually attached to the channel — see Fusion_init. */
#define FUSION_P_POS_INIT       (1.0f)
#define FUSION_P_VEL_INIT       (1.0f)
#define FUSION_P_ACCB_INIT      (0.01f)
#define FUSION_P_MEASB_INIT     (1.0f)

/* Ceiling on a variance before it is treated as divergence rather than
 * uncertainty. 1e6 m^2 is a kilometre of standard deviation — far past any
 * honest doubt about where this board is. */
#define FUSION_P_MAX            (1.0e6f)

/* Tangent plane. Metres per degree of latitude, and the equatorial value for
 * longitude which is then scaled by cos(lat). Good to a few parts in a
 * thousand over the few km this ever has to cover — the error is a slow scale
 * factor on the distance from the origin, not a position jump. */
#define FUSION_M_PER_DEG_LAT    (111132.0f)
#define FUSION_M_PER_DEG_LON    (111320.0f)
#define FUSION_DEG_TO_RAD       (0.017453293f)
#define FUSION_1E7_TO_DEG       (1.0e-7f)

/* maxStep sentinel of fusion_chanUpdate: no rate limit, the full Kalman step.
 * Every caller except the GNSS-altitude one passes it. */
#define FUSION_NO_SLEW          (-1.0f)

/* s_dtSinceGnssAlt is capped here [s]: 10x the receiver's 10 Hz fix interval, so
 * normal operation never touches it; it only binds during a total GNSS outage,
 * where it would otherwise grow without bound and let the first fix back make a
 * big step (SWE1-FW-010). */
#define FUSION_DT_SINCE_GNSS_ALT_MAX_S (1.0f)

/* Outcome of one scalar measurement update (fusion_chanUpdate). A FAULT is not a
 * rejection: it means the filter's own numbers are unusable (S not positive,
 * NaN innovation), so no measurement can be judged against them -- the caller
 * must re-acquire, never carry on. */
#define FUSION_UPD_REJECTED     (0u)
#define FUSION_UPD_ACCEPTED     (1u)
#define FUSION_UPD_FAULT        (2u)

/* A covariance element or state outside +/- this is treated as not finite. It
 * is a detection limit, not a physical bound: real elements stay below
 * FUSION_P_MAX (1e6) times a small factor, and float32 overflows at 3.4e38, so
 * 1e30 catches NaN, both infinities and any element on its way there. */
#define FUSION_FINITE_LIM       (1.0e30f)

/* Reasons the vertical channel is not usable -- the bits of
 * FusionValues.vertFault (NavVertFault), documented in docs/FUSION.md. */
#define FUSION_VF_NOT_ANCHORED  (0x01u)     /* no barometer / GNSS fix yet          */
#define FUSION_VF_COV           (0x02u)     /* covariance not finite or indefinite  */
#define FUSION_VF_POS_VAR       (0x04u)     /* p00 above the gate floor squared     */
#define FUSION_VF_BARO_RUN      (0x08u)     /* barometer reject run                 */
#define FUSION_VF_VEL           (0x10u)     /* |velD| above FusionCal velDMax       */
#define FUSION_VF_ACC_BIAS      (0x20u)     /* |accBiasD| above FusionCal accBiasDMax */
#define FUSION_VF_NO_TICK       (0x40u)     /* no valid IMU tick for FUSION_INVALID_HOLD_S */
/* Bit 7 is INFORMATION, not a reason: the rotors-on flag as the filter sees it,
 * set or cleared live every call. It is never part of s_vertReasons, so it can
 * affect neither verticalOk, the hysteresis nor the accumulate/clear rule. */
#define FUSION_VF_ROTORS_ON     (0x80u)

/* Settling phase after a vertical re-acquisition [s]. Right after one the state
 * is a guess and the covariance is the uncorrelated prior; the first barometer
 * update (h = [1 0 0 1]) then pins var(pos + measB) to R = sigmaBaro^2 = 4e-4
 * m^2 while p01 + p13 are still ~0.009, so the next update has gain K_vel ~
 * 11 /s and an ordinary 0.43 m rotor-noise innovation moves velD by ~5 m/s --
 * which breaches velDMax and re-acquires again, one reset every 40 ms. For this
 * long the barometer is therefore fused with R_eff = max(sigmaBaro^2,
 * (gateMinM / 2)^2) [m^2] (gateMinM is the gate-floor cal value, 2 m -> 1 m^2),
 * so it cannot pin a guess to centimetres within one sample; the normal R
 * applies afterwards. */
#define FUSION_REACQ_SETTLE_S   (1.0f)
#define FUSION_P_VEL_REACQ      (0.01f)

/* Velocity prior after a re-acquisition WITH the rotors on [m^2/s^2] =
 * (1.5 m/s)^2: in flight the aircraft really moves vertically (a normal climb or
 * descent is 1-2 m/s; velDMax = 5 m/s is the implausibility limit), and the
 * tight (0.1 m/s) prior needed 8-9 s to find a 1.5-2 m/s climb, overshooting to
 * 2.2-3 m/s and swinging accBiasD past 0.5 (bit 5 held verticalOk at 0 for
 * 1.2-3.3 s). It cannot re-open the loop the tight prior was introduced for:
 * the loop needs a high velocity gain K_vel = p01 / S, and with the rotors on
 * R = sigmaBaroSpin^2 = 0.36 m^2, so S >= 0.36 and K_vel stays about 0.1 /s per
 * sample at this prior (it was ~11 /s at R = 4e-4). Proven by the rotors-on loop
 * tests in test_fusion_faults.c. Rotors off and at start-up the aircraft stands:
 * the tight FUSION_P_VEL_REACQ applies. */
#define FUSION_P_VEL_REACQ_FLIGHT (2.25f)

/* A KEPT barometer bias is held to this band [m]. With the GNSS-altitude slew
 * clamp (1 mm/s) the learned split can only move 3.6 m per hour; its legitimate
 * sources are weather (0.19 m/min measured) and the rotor-wash offset (up to
 * ~2 m), so +/-10 m has a factor of 5 margin. A bias outside it is corruption
 * and is zeroed on re-acquisition. (fusion_boundMeasBias keeps its own, wider
 * +/-FUSION_MEASB_MAX clamp on the live state.) */
#define FUSION_MEASB_KEEP_MAX   (10.0f)

/* Cap on the barometer-bias variance after a re-acquisition that KEPT the bias
 * mean [m^2] = (0.3 m)^2. The kept bias is the learned barometer-vs-GNSS split,
 * not a fresh guess, so its variance must not go back to the 1 m^2 position
 * prior: with equal variances a later barometer step is split 50/50 between
 * position and bias, a lasting posD error of half the step (measured: +2.5 m
 * held 1.0 s left bias +1.14 m and posD -1.1 m for good). The pre-fault variance
 * is kept when it is finite and below this cap, else this value; 0.3 m is the
 * order of the converged bias sigma (docs/FUSION.md: sqrt(0.19) = 0.43 m without
 * GNSS, less with it). A bias that had to be zeroed takes the normal prior. */
#define FUSION_P_MEASB_KEPT_MAX (0.09f)

/* No valid IMU tick for this long [s] drops verticalOk (reason bit 6): the
 * status is only evaluated on valid ticks, so without it verticalOk would stay
 * frozen at its last value through an IMU outage. */
#define FUSION_INVALID_HOLD_S   (0.2f)

/* Sane ranges of the two plausibility cal values; outside -> compiled default.
 * FusionCal_positive() alone accepts anything up to 1e9, which would let an XCP
 * write switch the check off. */
#define FUSION_VEL_D_MAX_LO     (1.0f)      /* [m/s]   */
#define FUSION_VEL_D_MAX_HI     (50.0f)
#define FUSION_ACC_BIAS_MAX_LO  (0.1f)      /* [m/s^2] */
#define FUSION_ACC_BIAS_MAX_HI  (5.0f)

/* A barometer reject run of this many samples (0.2 s at 50 Hz) already drops
 * verticalOk -- well before the FUSION_REJECT_MAX re-acquisition (0.5 s), so a
 * consumer is warned while the filter is still defending a state the barometer
 * disagrees with. */
#define FUSION_VERT_RUN_FLAG    (10u)

/* verticalOk returns to 1 only after this long without ANY reason [s], so a
 * consumer never sees it flap at the 50 Hz of the barometer. */
#define FUSION_VERT_HOLD_S      (1.0f)

/* State indices, shared by all three channels. */
#define FS_POS      (0u)
#define FS_VEL      (1u)
#define FS_ACCB     (2u)
#define FS_MEASB    (3u)
#define FS_N        (4u)

/* --- one channel ---------------------------------------------------------- */

typedef struct
{
    float32 x[FS_N];            /* pos [m], vel [m/s], accBias, measBias   */
    float32 p[FS_N][FS_N];      /* covariance, kept symmetric              */
    /* Pointers INTO the calibration block, not copies: the filter must see a
     * tuning write on the next tick, and a copy taken at init never would. */
    volatile const float32 *sigmaA;       /* process noise on acceleration    */
    volatile const float32 *sigmaMeasRw;  /* NULL when the channel has no
                                           * relative sensor (north/east)     */
    float32 sigmaADefault;      /* fallback if the calibration value is bad.
                                 * Per channel: the horizontal channels carry
                                 * more process noise than the vertical one,
                                 * so falling back to the vertical default
                                 * would quietly mistune them.               */
    float32 pMeasBInit;         /* initial variance of the measBias state  */
    uint32  rejectRun;
    boolean anchored;           /* an absolute or relative fix has arrived */
    boolean joseph;             /* covariance update in Joseph form (vertical) */
} Fusion_Chan;

/* Covariance re-initialisations forced by the health check in
 * fusion_chanPredict. Published: a non-zero value means the filter hit a
 * numerical problem, which is something to investigate rather than tune. */
static uint32 s_covResets;

/* Vertical status (fusion_vertStatus). s_vertEvents collects the reasons raised
 * by an EVENT during this tick -- a re-acquisition wipes its own cause (the
 * covariance is fresh again, the reject run is back to 0), so a state check
 * alone would never see it. s_vertReasons is the OR of every reason seen since
 * the current fault episode began; s_vertCleanS is the time since the last one. */
static uint8   s_vertEvents;
static float32 s_vertSettleS;   /* remaining settling time after a re-acquisition [s] */
static float32 s_dtSinceGnssAlt;   /* time since the last GNSS fix was offered [s] */
static boolean s_rotorsOn;     /* rotors spinning, latched at the entry of Fusion_update */
static float32 s_invalidS;      /* time spent in invalid ticks since the last valid one [s] */
static uint8   s_vertReasons;
static float32 s_vertCleanS;

static Fusion_Chan s_chD;       /* down  */
static Fusion_Chan s_chN;       /* north */
static Fusion_Chan s_chE;       /* east  */

/* s_navState, not s_state -- see the note in Ahrs.c (MISRA 5.9). */
static FusionValues s_navState;

/* CPU1-side cache of the last CONSUMED barometer/GNSS sample, refreshed from
 * g_baroLatch/g_gnssLatch (FusionLatch.h) inside Fusion_update(). The setters
 * (Fusion_setBaroAlt/Fusion_setGnss, called from CPU0) no longer write these
 * directly -- see baroLatch_get()/gnssLatch_get() below and
 * docs/REFACTORING_PLAN.md 2.4/T12. s_baroLastGen/s_gnssLastGen are the
 * consumer's OWN bookkeeping of "have I fused this generation yet"; they are
 * never shared and never written by the producer, which is what fixes the
 * old s_baroNew/s_gnssNew two-writer bug (the producer set it, the consumer
 * cleared it -- two cores writing the same word). */
static float32 s_baroAlt;
static float32 s_baroRef;
static uint32  s_baroLastGen;

static sint32  s_gnssLat;
static sint32  s_gnssLon;
static float32 s_gnssAlt;
static float32 s_gnssSpeed;
static float32 s_gnssHeading;
static float32 s_gnssHAcc;
static uint32  s_gnssLastGen;

/* GNSS duplicate-of-the-last-fix guard. Read and written ONLY by
 * Fusion_setGnss() (CPU0), never by the consumer, so -- unlike the fields
 * above -- these carry no cross-core visibility requirement and stay plain
 * statics rather than moving into g_gnssLatch (FusionLatch.h). */
static uint32  s_lastITow;
static boolean s_haveITow;

/* tangent-plane origin */
static sint32  s_originLat;
static sint32  s_originLon;
static float32 s_originAlt;
static float32 s_originAltOffset;   /* d at the instant the origin was set */
static float32 s_mPerDegLon;
static boolean s_originOk;

/* Put the covariance back to its initial value, off-diagonals included.
 *
 * The off-diagonals matter as much as the diagonal here. An earlier version of
 * the re-acquisition path reset only p00/p11/p22 and left the cross terms
 * holding whatever they had diverged to; the very next predict step mixed them
 * straight back into the diagonal and the filter was poisoned again inside one
 * tick. If the covariance is being thrown away, throw all of it away. */
static void fusion_chanResetCov(Fusion_Chan *ch)
{
    uint8 i;
    uint8 j;

    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j < FS_N; j++)
        {
            ch->p[i][j] = 0.0f;
        }
    }

    ch->p[FS_POS][FS_POS]     = FUSION_P_POS_INIT;
    ch->p[FS_VEL][FS_VEL]     = FUSION_P_VEL_INIT;
    ch->p[FS_ACCB][FS_ACCB]   = FUSION_P_ACCB_INIT;
    ch->p[FS_MEASB][FS_MEASB] = ch->pMeasBInit;
}

/* The largest of the four variances. Every term counts: the clamp used to look
 * at position and velocity only, so a bias variance running away was never
 * held. */
static float32 fusion_chanWorstVar(const Fusion_Chan *ch)
{
    float32 worst = ch->p[FS_POS][FS_POS];
    uint8   i;

    for (i = FS_VEL; i < FS_N; i++)
    {
        if (ch->p[i][i] > worst)
        {
            worst = ch->p[i][i];
        }
    }

    return worst;
}

/* Hold the covariance at "maximally uncertain" without discarding it. Scaling
 * the whole matrix by one positive factor keeps it a valid covariance and
 * preserves every correlation the filter has learned. */
static void fusion_chanClampCov(Fusion_Chan *ch)
{
    const float32 worst = fusion_chanWorstVar(ch);
    uint8   i;
    uint8   j;

    if (worst > FUSION_P_MAX)
    {
        const float32 scale = FUSION_P_MAX / worst;

        for (i = 0u; i < FS_N; i++)
        {
            for (j = 0u; j < FS_N; j++)
            {
                ch->p[i][j] *= scale;
            }
        }
    }
    else
    {
        /* nothing to do */
    }
}

/* Is every number of this channel usable? TRUE only when all four states and
 * all sixteen covariance elements are finite and the four variances are
 * positive. Every test is a POSITIVE one -- "is it inside the band" -- so NaN,
 * which compares false against everything, fails it; written as "<= 0" it
 * would pass, which is exactly how a NaN in the barometer-bias row survived
 * for 12 s of flight 2 (2026-11-28) with every counter at zero.
 *
 * The measurement-bias variance of a channel WITHOUT a relative sensor (north,
 * east) is a permanent exact zero, so for those the test is ">= 0".
 *
 * Cost: 4 + 16 range tests (two compares each) and 4 sign tests per channel
 * and tick, no divide, no branch worth mispredicting -- about 100 compares,
 * well under 1 us at 200 MHz. */
static boolean fusion_chanHealthy(const Fusion_Chan *ch)
{
    boolean ok = TRUE;
    uint8   i;
    uint8   j;

    for (i = 0u; i < FS_N; i++)
    {
        if (!((ch->x[i] > -FUSION_FINITE_LIM) && (ch->x[i] < FUSION_FINITE_LIM)))
        {
            ok = FALSE;
        }

        for (j = 0u; j < FS_N; j++)
        {
            if (!((ch->p[i][j] > -FUSION_FINITE_LIM) && (ch->p[i][j] < FUSION_FINITE_LIM)))
            {
                ok = FALSE;
            }
        }
    }

    if (!((ch->p[FS_POS][FS_POS] > 0.0f) && (ch->p[FS_VEL][FS_VEL] > 0.0f)
          && (ch->p[FS_ACCB][FS_ACCB] > 0.0f)))
    {
        ok = FALSE;
    }

    if (ch->sigmaMeasRw != NULL_PTR)
    {
        if (!(ch->p[FS_MEASB][FS_MEASB] > 0.0f))
        {
            ok = FALSE;
        }
    }
    else if (!(ch->p[FS_MEASB][FS_MEASB] >= 0.0f))
    {
        ok = FALSE;
    }
    else
    {
        /* north/east: the bias variance is exactly zero by design */
    }

    return ok;
}

/* Throw the whole channel away and start again from one position: the state is
 * [pos, 0, 0, 0] and the covariance is the prior. A Kalman state is (mean,
 * covariance) together -- resetting one without the other leaves it incoherent
 * (see the long note in fusion_correctBaro for what that cost once). */
static void fusion_chanReacquire(Fusion_Chan *ch, float32 pos)
{
    ch->x[FS_POS]   = pos;
    ch->x[FS_VEL]   = 0.0f;
    ch->x[FS_ACCB]  = 0.0f;
    ch->x[FS_MEASB] = 0.0f;
    fusion_chanResetCov(ch);
    ch->rejectRun   = 0u;
}

static void fusion_chanInit(Fusion_Chan *ch, volatile const float32 *sigmaA,
                            float32 sigmaADefault,
                            volatile const float32 *sigmaMeasRw, float32 pMeasB)
{
    uint8 i;

    for (i = 0u; i < FS_N; i++)
    {
        ch->x[i] = 0.0f;
    }

    ch->sigmaA        = sigmaA;
    ch->sigmaADefault = sigmaADefault;
    ch->sigmaMeasRw   = sigmaMeasRw;
    ch->pMeasBInit  = pMeasB;
    ch->rejectRun   = 0u;
    ch->anchored    = FALSE;
    ch->joseph      = FALSE;

    fusion_chanResetCov(ch);
}

/* Predict: move the state forward, then grow the covariance.
 *
 * \return FALSE when the channel failed the numerical health check; the caller
 * re-acquires it and counts a covariance reset (this routine cannot: it does
 * not know where the channel's reference position is).
 *
 * The model is constant acceleration with an unknown constant offset:
 *   pos' = pos + vel*dt + (a - accBias)*dt^2/2
 *   vel' = vel        + (a - accBias)*dt
 * so the state-transition matrix carries the bias into both, with a minus
 * sign. That coupling is the whole point — it is what lets a position sensor
 * that never sees acceleration nevertheless work out the accelerometer offset. */
static boolean fusion_chanPredict(Fusion_Chan *ch, float32 a, float32 dt)
{
    const float32 dt2  = dt * dt;
    /* Process noise is read from the calibration block every tick. ch->sigmaA
     * selects WHICH parameter this channel uses; the value itself is live.
     * sa is a PSD [m/s^2/sqrt(Hz)], not a per-tick sigma -- see
     * FUSION_SIGMA_A_D/A_H. qa = sa^2 is therefore the PSD proper,
     * [m^2/s^3], and the Q terms below (qa*dt^3/3, qa*dt^2/2, qa*dt) are the
     * exact continuous-time white-noise-acceleration integral, rate-invariant
     * by construction. */
    const float32 sa   = FusionCal_positive(*ch->sigmaA, 0.0f, ch->sigmaADefault);
    const float32 sm   = (ch->sigmaMeasRw != NULL_PTR)
                       ? FusionCal_positive(*ch->sigmaMeasRw, 0.0f,
                                            FUSION_SIGMA_BARO_RW)
                       : 0.0f;
    /* Accelerometer bias random walk. One cal field shared by all three
     * channels (unlike sigmaA above) because it is a statement about the
     * SENSOR, not about which axis is being predicted. */
    const float32 rw   = FusionCal_positive(g_fusionCal.sigmaAccRw, 0.0f,
                                            FUSION_SIGMA_ACC_RW);
    const float32 qa   = sa * sa;
    const float32 qm   = sm * sm;
    const float32 f01  = dt;
    const float32 f02  = -0.5f * dt2;
    const float32 f12  = -dt;
    const float32 tau  = (ch->sigmaMeasRw != NULL_PTR)
                       ? FusionCal_positive(g_fusionCal.tauBaroBias, 1.0f,
                                            FUSION_TAU_BARO_BIAS_S)
                       : 0.0f;
    const float32 f33  = (tau > 0.0f) ? (1.0f - (dt / tau)) : 1.0f;
    const float32 aEff = a - ch->x[FS_ACCB];
    boolean healthy = TRUE;
    float32 t[FS_N][FS_N];
    uint8   i;
    uint8   j;

    ch->x[FS_POS] += (ch->x[FS_VEL] * dt) + (0.5f * aEff * dt2);
    ch->x[FS_VEL] += aEff * dt;
    ch->x[FS_MEASB] *= f33;
    /* accBias is a constant plus random walk; measBias reverts to zero */

    /* T = F * P. F is the identity plus three off-diagonal terms, so only the
     * first two rows change. */
    for (j = 0u; j < FS_N; j++)
    {
        t[FS_POS][j]   = ch->p[FS_POS][j] + (f01 * ch->p[FS_VEL][j])
                       + (f02 * ch->p[FS_ACCB][j]);
        t[FS_VEL][j]   = ch->p[FS_VEL][j] + (f12 * ch->p[FS_ACCB][j]);
        t[FS_ACCB][j]  = ch->p[FS_ACCB][j];
        t[FS_MEASB][j] = f33 * ch->p[FS_MEASB][j];
    }

    /* P = T * F'. Transposing F turns its ROWS into the combination applied to
     * each output COLUMN, so column POS collects the whole of F row 0 and
     * column VEL collects F row 1 — the same coefficients as above, but
     * gathered differently. Getting this the wrong way round is not a subtle
     * error: it drove p00 to -inf on the bench, after which S went negative,
     * the gate stopped meaning anything and the estimate free-integrated to
     * 166 m. */
    for (i = 0u; i < FS_N; i++)
    {
        const float32 tPos  = t[i][FS_POS];
        const float32 tVel  = t[i][FS_VEL];
        const float32 tAccb = t[i][FS_ACCB];

        ch->p[i][FS_POS]   = tPos + (f01 * tVel) + (f02 * tAccb);
        ch->p[i][FS_VEL]   = tVel + (f12 * tAccb);
        ch->p[i][FS_ACCB]  = tAccb;
        ch->p[i][FS_MEASB] = f33 * t[i][FS_MEASB];
    }

    /* Q, continuous white-noise-acceleration model: acceleration is white
     * noise with PSD qa, and pos/vel are its first two integrals, so their
     * covariance growth over one tick is the exact integral of that PSD
     * through the state-transition matrix --
     *   p[pos][pos] += qa*dt^3/3, p[pos][vel] += qa*dt^2/2, p[vel][vel] += qa*dt
     * -- rate-invariant by construction: half the tick at twice the rate
     * gives the same total over one second, unlike the old piecewise-
     * constant-acceleration form this replaces (qa*dt2*dt2/4 etc., which
     * silently divided the effective PSD by the tick rate -- see
     * docs/NAV_TUNING.md and FUSION_SIGMA_A_D/A_H above). The two bias states
     * still get random walks, which grow linearly in dt regardless of this
     * change. */
    ch->p[FS_POS][FS_POS]     += (qa * dt2 * dt) / 3.0f;
    ch->p[FS_POS][FS_VEL]     += (qa * dt2) / 2.0f;
    ch->p[FS_VEL][FS_POS]      = ch->p[FS_POS][FS_VEL];
    ch->p[FS_VEL][FS_VEL]     += qa * dt;
    ch->p[FS_ACCB][FS_ACCB]   += rw * rw * dt;
    ch->p[FS_MEASB][FS_MEASB] += qm * dt;

    /* Numerical health check, and it earns its keep: a variance that has gone
     * negative, infinite or NaN is not a filter that is merely mistuned, it is
     * one whose gate and gain have stopped meaning anything. Worse, NaN
     * poisons the escape hatch too — every comparison against NaN is false, so
     * the rejection counter never advances and the re-acquisition that would
     * have saved the filter never fires. Catch it here, at the one place every
     * channel passes through on every tick.
     *
     * The checks are written as "not greater than zero" / "not inside the
     * band" on purpose: that is TRUE for NaN, where "less than or equal" would
     * be false. See fusion_chanHealthy for what is tested -- all four states,
     * all 16 covariance elements and all four variances; this used to look at
     * p00 and p11 only. */
    if (fusion_chanHealthy(ch) == FALSE)
    {
        /* Negative, NaN or infinite. Not saturation -- corruption. */
        healthy = FALSE;
    }
    else if (fusion_chanWorstVar(ch) > FUSION_P_MAX)
    {
        /* Honest saturation, NOT a fault, so it deliberately does not count as
         * a health-check trip. A channel with no absolute reference — north
         * and east indoors, where GNSS never gets a fix — has a position
         * variance that grows without bound, because that is the truth: after
         * long enough the filter genuinely has no idea where it is. Clamping
         * says "maximally uncertain" and keeps the arithmetic finite; resetting
         * would falsely claim the estimate had improved. */
        fusion_chanClampCov(ch);
    }
    else
    {
        /* covariance is finite and positive */
    }

    return healthy;
}

/* Is this a number the filter can safely use?
 *
 * TRUE only for a finite value inside a physically sensible band. Written as a
 * positive test on both sides on purpose: every comparison against NaN is
 * FALSE, so NaN fails it, and the bounds reject both infinities.
 *
 * This exists because a NaN measurement is invisible to every other guard.
 * The outlier gate cannot catch it -- "is this innovation too large" is false
 * for NaN, so it is not an outlier. The covariance health check does not catch
 * it either, because P stays perfectly finite while the STATE goes NaN.
 * Measured: 2000 NaN barometer samples left every state NaN with zero
 * rejections, zero resets and zero health-check trips. Nothing noticed.
 *
 * So bad measurements have to be stopped at the door, before they reach any
 * arithmetic. */
static boolean fusion_usable(float32 v, float32 limit)
{
    return ((v > -limit) && (v < limit)) ? TRUE : FALSE;
}

/* Joseph-form covariance update for the gain k = P h' / S:
 *   P' = (I - k h') P (I - k h')' + k R k'
 * where P is the 4x4 covariance [m^2, ...], h the measurement row, k the Kalman
 * gain (4x1) and R the measurement variance [m^2 or (m/s)^2]. The shortcut
 * P -= k (h P) is algebraically the same but is a DIFFERENCE of nearly equal
 * numbers once the measurement is much better than the prior, and rounds to a
 * matrix that is not positive definite (the test with a 1e-4 m barometer does
 * it on 127 of 60000 ticks). The Joseph form is a sum of two positive
 * semi-definite terms, so it cannot. The result is then symmetrised, because
 * the two products round differently on the two sides of the diagonal.
 *
 * Cost: two 4x4 x 4x4 contractions = 128 multiply-adds plus 16 for the rank-1
 * term, about 200 float ops = roughly 1-2 us at 200 MHz. It runs once per
 * accepted vertical measurement (barometer 50 Hz, GNSS altitude 10 Hz), never
 * on every tick. The strand branch feat/nav-filter-strand has the same routine
 * for a scaled gain; this is the ported version for the optimal gain. */
static void fusion_chanJosephUpdate(Fusion_Chan *ch, const float32 h[FS_N],
                                    const float32 k[FS_N], float32 r)
{
    float32 m[FS_N][FS_N];      /* M = I - k h' */
    float32 mp[FS_N][FS_N];     /* M * P */
    uint8   i;
    uint8   j;
    uint8   l;

    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j < FS_N; j++)
        {
            m[i][j] = ((i == j) ? 1.0f : 0.0f) - (k[i] * h[j]);
        }
    }

    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j < FS_N; j++)
        {
            float32 acc = 0.0f;

            for (l = 0u; l < FS_N; l++)
            {
                acc += m[i][l] * ch->p[l][j];
            }

            mp[i][j] = acc;
        }
    }

    /* P' = (M P) * M'. M' column j is M ROW j, so the second contraction runs
     * over M[j][l], not M[l][j] -- same care fusion_chanPredict takes with F'. */
    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j < FS_N; j++)
        {
            float32 acc = 0.0f;

            for (l = 0u; l < FS_N; l++)
            {
                acc += mp[i][l] * m[j][l];
            }

            ch->p[i][j] = acc + ((k[i] * r) * k[j]);
        }
    }

    /* Symmetrise: P = (P + P') / 2, the six off-diagonal pairs. */
    for (i = 0u; i < FS_N; i++)
    {
        for (j = (uint8)(i + 1u); j < FS_N; j++)
        {
            const float32 avg = 0.5f * (ch->p[i][j] + ch->p[j][i]);

            ch->p[i][j] = avg;
            ch->p[j][i] = avg;
        }
    }
}

/* One scalar measurement update. h selects which linear combination of the
 * state the sensor sees, so the same routine serves an absolute position fix
 * (h = [1,0,0,0]), a relative one carrying a bias (h = [1,0,0,1]) and a
 * velocity fix (h = [0,1,0,0]).
 *
 * \param maxStep  largest |change| of the POSITION state this update may make
 * [m], or FUSION_NO_SLEW for the full step. When the Kalman step K0*y exceeds it
 * the whole gain is scaled by scale = maxStep / |K0*y| (0 when maxStep is 0:
 * the update is off); x += scale*K*y and the covariance uses the Joseph form
 * with the SCALED gain, because a scaled gain is no longer optimal and the
 * P -= K(HP) shortcut is only valid for the optimal one. Only the vertical
 * channel (joseph) is ever called with a limit. The reject run is not touched.
 *
 * \return FUSION_UPD_ACCEPTED if the sample passed the gate and was fused,
 * FUSION_UPD_REJECTED if the gate turned it away, FUSION_UPD_FAULT if the
 * filter's own numbers are unusable (S not positive -- true for NaN -- or an
 * innovation that is not finite, i.e. a NaN or absurd state): nothing was
 * fused and the caller must re-acquire. A fault used to fall through a branch
 * that fused nothing and counted nothing, for ever. */
static uint8 fusion_chanUpdate(Fusion_Chan *ch, const float32 h[FS_N],
                                 float32 z, float32 r, float32 gateSq,
                                 float32 gateMinSq, float32 maxStep, float32 *innovOut)
{
    float32 ph[FS_N];
    float32 hx = 0.0f;
    float32 s  = r;
    float32 y;
    float32 threshold;
    uint8   result = FUSION_UPD_REJECTED;
    uint8   i;
    uint8   j;

    for (i = 0u; i < FS_N; i++)
    {
        float32 acc = 0.0f;

        for (j = 0u; j < FS_N; j++)
        {
            acc += ch->p[i][j] * h[j];
        }

        ph[i] = acc;
        hx   += h[i] * ch->x[i];
        s    += h[i] * acc;
    }

    y = z - hx;
    *innovOut = y;

    /* Fault first, before the gate: with S <= 0 or a non-finite y the gate
     * threshold is meaningless (NaN compares false, so it would wave the
     * sample through; a negative S makes it the floor and "rejects" it). The
     * innovation is published as 0 -- a NaN there would poison every logger. */
    if ((!(s > 0.0f)) || (fusion_usable(y, FUSION_INPUT_MAX) == FALSE))
    {
        *innovOut = 0.0f;
        result    = FUSION_UPD_FAULT;
    }
    else
    {
        threshold = gateSq * s;

        if (threshold < gateMinSq)
        {
            /* The statistical gate has closed tighter than physical sense
             * allows — see FUSION_GATE_MIN_M. Use the floor instead. */
            threshold = gateMinSq;
        }
        else
        {
            /* the covariance-derived gate is the wider of the two */
        }

        if ((y * y) > threshold)
        {
            /* Rejected. NOT counted here: a reject run is only meaningful per
             * SENSOR, and this routine serves several on one channel (the
             * barometer and GNSS altitude on DOWN; GNSS position and velocity
             * on NORTH/EAST). The old shared counter was zeroed by every
             * accepted GNSS fix, so a barometer that was wrong for good never
             * reached FUSION_REJECT_MAX -- flight 2, 2026-11-28. The callers
             * count. */
        }
        else
        {
            const float32 recipS = 1.0f / s;     /* s > 0 was tested above */
            float32 scale = 1.0f;

            if (maxStep >= 0.0f)
            {
                const float32 stepPos = fabsf((ph[FS_POS] * recipS) * y);

                if (maxStep <= 0.0f)
                {
                    scale = 0.0f;                /* update off */
                }
                else if (stepPos > maxStep)
                {
                    scale = maxStep / stepPos;   /* stepPos > maxStep > 0 */
                }
                else
                {
                    /* inside the bound: full step */
                }
            }

            if (scale >= 1.0f)
            {
                for (i = 0u; i < FS_N; i++)
                {
                    ch->x[i] += (ph[i] * recipS) * y;
                }
            }
            else
            {
                for (i = 0u; i < FS_N; i++)
                {
                    ch->x[i] += scale * ((ph[i] * recipS) * y);
                }
            }

            if (ch->joseph != FALSE)
            {
                float32 k[FS_N];

                for (i = 0u; i < FS_N; i++)
                {
                    k[i] = (scale >= 1.0f) ? (ph[i] * recipS) : (scale * (ph[i] * recipS));
                }

                fusion_chanJosephUpdate(ch, h, k, r);
            }
            else
            {
                /* P -= K * (H*P). Written as an outer product of ph with
                 * itself over s, which is symmetric by construction — so the
                 * covariance cannot drift out of symmetry however long this
                 * runs. Horizontal channels keep this form: their updates are
                 * 10 Hz and the tests show no loss of definiteness there. */
                for (i = 0u; i < FS_N; i++)
                {
                    for (j = 0u; j < FS_N; j++)
                    {
                        ch->p[i][j] -= (ph[i] * ph[j]) * recipS;
                    }
                }
            }

            result       = FUSION_UPD_ACCEPTED;
        }
    }

    return result;
}

/* Hold the unobservable split inside physical bounds.
 *
 * The excess is moved INTO the position rather than discarded, so the
 * observable sum is untouched -- this constrains only the direction the
 * measurement cannot see, and never contradicts the measurement itself. */
static void fusion_boundMeasBias(Fusion_Chan *ch)
{
    if (ch->x[FS_MEASB] > FUSION_MEASB_MAX)
    {
        const float32 excess = ch->x[FS_MEASB] - FUSION_MEASB_MAX;
        ch->x[FS_MEASB] = FUSION_MEASB_MAX;
        ch->x[FS_POS]  += excess;
    }
    else if (ch->x[FS_MEASB] < -FUSION_MEASB_MAX)
    {
        const float32 excess = ch->x[FS_MEASB] + FUSION_MEASB_MAX;
        ch->x[FS_MEASB] = -FUSION_MEASB_MAX;
        ch->x[FS_POS]  += excess;
    }
    else
    {
        /* inside the physical range */
    }
}

/* Widen the covariance after a rejection so the gate reopens on its own.
 * HORIZONTAL channels only -- the vertical one re-acquires instead. */
static void fusion_chanInflate(Fusion_Chan *ch)
{
    uint8 i;
    uint8 j;

    /* Scaling the whole matrix by a positive constant keeps it a valid
     * covariance while widening the gate for the next sample. */
    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j < FS_N; j++)
        {
            ch->p[i][j] *= FUSION_REJECT_INFLATE;
        }
    }
}

void Fusion_init(void)
{
    /* Only the DOWN channel has a relative sensor (the barometer) sitting
     * alongside an absolute one, so it is the only channel whose measurement
     * bias is observable. North and east get zero initial variance and zero
     * random walk, which pins that state at exactly zero for good. */
    fusion_chanInit(&s_chD, &g_fusionCal.sigmaAccD, FUSION_SIGMA_A_D,
                    &g_fusionCal.sigmaBaroRw, FUSION_P_MEASB_INIT);
    /* Joseph-form covariance update on the vertical channel only: it carries
     * the barometer bias state and the very quiet (2 cm) barometer, which is
     * where the shortcut loses definiteness. */
    s_chD.joseph = TRUE;
    s_chD.p[FS_VEL][FS_VEL] = FUSION_P_VEL_REACQ;
    fusion_chanInit(&s_chN, &g_fusionCal.sigmaAccH, FUSION_SIGMA_A_H,
                    NULL_PTR, 0.0f);
    fusion_chanInit(&s_chE, &g_fusionCal.sigmaAccH, FUSION_SIGMA_A_H,
                    NULL_PTR, 0.0f);

    s_baroAlt     = 0.0f;
    s_baroRef     = 0.0f;
    s_baroLastGen = 0u;

    s_gnssLat     = 0;
    s_gnssLon     = 0;
    s_gnssAlt     = 0.0f;
    s_gnssSpeed   = 0.0f;
    s_gnssHeading = 0.0f;
    s_gnssHAcc    = 0.0f;
    s_gnssLastGen = 0u;

    /* g_baroLatch/g_gnssLatch (FusionLatch.h): the PRODUCER's state, zeroed
     * here even though Fusion_init() itself runs on CPU1 (via NavTask_init,
     * T12). Safe by construction, not by synchronisation: SensorTask_baro/
     * SensorTask_gnss (the only writers) do not run until CPU0's own
     * Scheduler_run() loop starts, which is the LAST thing core0_main() does
     * -- strictly after CPU1 has already reached this point in its own,
     * much shorter boot sequence. There is no concurrent access at boot,
     * just two sequential writes in real time, so no barrier is needed for
     * THIS store; Ifx__dsync() still guards every ONGOING publish below. */
    g_baroLatch.gen          = 0u;
    g_baroLatch.altM         = 0.0f;
    g_baroLatch.refM         = 0.0f;
    g_baroLatch.refOk        = 0u;
    g_baroLatch.droppedCount = 0u;
    g_baroLatch.reserved     = 0u;

    g_gnssLatch.gen          = 0u;
    g_gnssLatch.lat          = 0;
    g_gnssLatch.lon          = 0;
    g_gnssLatch.altM         = 0.0f;
    g_gnssLatch.speedMps     = 0.0f;
    g_gnssLatch.headingDeg   = 0.0f;
    g_gnssLatch.hAccM        = 0.0f;
    g_gnssLatch.iTOW         = 0u;
    g_gnssLatch.droppedCount = 0u;
    g_gnssLatch.dupesCount   = 0u;

    s_originLat       = 0;
    s_originLon       = 0;
    s_originAlt       = 0.0f;
    s_originAltOffset = 0.0f;
    s_mPerDegLon      = FUSION_M_PER_DEG_LON;
    s_originOk        = FALSE;
    s_lastITow        = 0u;
    s_haveITow        = FALSE;
    s_covResets       = 0u;
    s_vertEvents      = 0u;
    s_vertSettleS     = 0.0f;
    s_invalidS        = 0.0f;
    s_rotorsOn        = FALSE;
    s_dtSinceGnssAlt  = 0.0f;
    s_vertReasons     = FUSION_VF_NOT_ANCHORED;
    s_vertCleanS      = 0.0f;

    s_navState.a_D          = 0.0f;
    s_navState.a_d          = 0.0f;
    s_navState.a_v_d        = 0.0f;
    s_navState.accBiasD     = 0.0f;
    s_navState.baroBias     = 0.0f;
    s_navState.innov        = 0.0f;
    s_navState.p00          = FUSION_P_POS_INIT;
    s_navState.a_N          = 0.0f;
    s_navState.a_E          = 0.0f;
    s_navState.posN         = 0.0f;
    s_navState.posE         = 0.0f;
    s_navState.velN         = 0.0f;
    s_navState.velE         = 0.0f;
    s_navState.accBiasN     = 0.0f;
    s_navState.accBiasE     = 0.0f;
    s_navState.innovN       = 0.0f;
    s_navState.innovE       = 0.0f;
    s_navState.innovVelN    = 0.0f;
    s_navState.innovVelE    = 0.0f;
    s_navState.pNN          = FUSION_P_POS_INIT;
    s_navState.originLatDeg = 0.0f;
    s_navState.originLonDeg = 0.0f;
    s_navState.originAltM   = 0.0f;
    s_navState.rejects      = 0u;
    s_navState.resets       = 0u;
    s_navState.gnssRejects  = 0u;
    s_navState.gnssUpdates  = 0u;
    s_navState.covResets    = 0u;
    s_navState.gnssITow     = 0u;
    s_navState.gnssDupes    = 0u;
    s_navState.dropped      = 0u;
    s_navState.verticalOk   = 0u;
    s_navState.horizontalOk = 0u;
    s_navState.originSet    = 0u;
    s_navState.vertFault    = FUSION_VF_NOT_ANCHORED;
}

/* Clamp an acceleration input to the physically possible. */
static float32 fusion_clampAcc(float32 a)
{
    float32 v = a;

    if (v > FUSION_ACC_MAX)
    {
        v = FUSION_ACC_MAX;
    }
    else if (v < -FUSION_ACC_MAX)
    {
        v = -FUSION_ACC_MAX;
    }
    else
    {
        /* in range */
    }

    return v;
}

/* Read one consistent snapshot of g_baroLatch/g_gnssLatch. CPU1 (the
 * consumer) ONLY -- mirrors NavState_get()'s protocol exactly (NavState.c):
 * read gen, copy the payload, re-read gen; one retry on a mismatch, then
 * give up and report FALSE so the caller keeps consuming its last-known-good
 * cache (s_baroAlt/s_baroRef, s_gnssLat/.../s_gnssHAcc) rather than a torn
 * mix of old and new fields. Never writes g_baroLatch/g_gnssLatch -- that is
 * what keeps this side of the crossing free of the old two-writer bug. */
static boolean baroLatch_get(BaroLatch_t *out)
{
    uint8   attempt;
    boolean ok = FALSE;

    for (attempt = 0u; (attempt < 2u) && (ok == FALSE); attempt++)
    {
        uint32 genBefore = g_baroLatch.gen;

        out->gen   = genBefore;
        out->altM  = g_baroLatch.altM;
        out->refM  = g_baroLatch.refM;
        out->refOk = g_baroLatch.refOk;

        if (g_baroLatch.gen == genBefore)
        {
            ok = TRUE;
        }
    }

    return ok;
}

static boolean gnssLatch_get(GnssLatch_t *out)
{
    uint8   attempt;
    boolean ok = FALSE;

    for (attempt = 0u; (attempt < 2u) && (ok == FALSE); attempt++)
    {
        uint32 genBefore = g_gnssLatch.gen;

        out->gen        = genBefore;
        out->lat        = g_gnssLatch.lat;
        out->lon        = g_gnssLatch.lon;
        out->altM       = g_gnssLatch.altM;
        out->speedMps   = g_gnssLatch.speedMps;
        out->headingDeg = g_gnssLatch.headingDeg;
        out->hAccM      = g_gnssLatch.hAccM;
        out->iTOW       = g_gnssLatch.iTOW;

        if (g_gnssLatch.gen == genBefore)
        {
            ok = TRUE;
        }
    }

    return ok;
}

/* d [m] straight from the last consumed barometer sample: NED, so the
 * barometer, which counts UP, enters with a minus sign. */
static float32 fusion_baroDown(void)
{
    return -(s_baroAlt - s_baroRef);
}

/* The vertical channel is numerically unusable (health check or a failed
 * update). Re-acquire all of it from the raw barometer and COUNT it: a fault
 * that is repaired silently is a fault nobody ever looks at. */
static void fusion_reacquireD(float32 z)
{
    /* The barometer measures pos + measB (h = [1 0 0 1]), so with measB kept the
     * position that satisfies the barometer equation is pos = z - measB. The
     * measB MEAN is the GNSS-learned split and has nothing to do with the fault
     * that forced this, so it is kept when it is inside its physical band (NaN
     * and out-of-band -> 0); only its variance goes back to the prior with the
     * rest of P. Resetting it to 0 stepped posD by that bias (4.3 m in the
     * flight-2 replay). */
    float32 mb = s_chD.x[FS_MEASB];
    const float32 pbOld = s_chD.p[FS_MEASB][FS_MEASB];
    boolean kept = TRUE;

    /* band: see FUSION_MEASB_KEEP_MAX */
    if (!((mb > -FUSION_MEASB_KEEP_MAX) && (mb < FUSION_MEASB_KEEP_MAX)))
    {
        mb   = 0.0f;
        kept = FALSE;
    }

    fusion_chanReacquire(&s_chD, z - mb);
    s_chD.x[FS_MEASB] = mb;
    if (kept != FALSE)
    {
        /* NaN-safe: NaN, <= 0 and >= cap all fall to the cap */
        s_chD.p[FS_MEASB][FS_MEASB] = ((pbOld > 0.0f) && (pbOld < FUSION_P_MEASB_KEPT_MAX))
                                    ? pbOld : FUSION_P_MEASB_KEPT_MAX;
    }
    s_chD.p[FS_VEL][FS_VEL] = (s_rotorsOn != FALSE) ? FUSION_P_VEL_REACQ_FLIGHT
                                                    : FUSION_P_VEL_REACQ;
    s_vertSettleS     = FUSION_REACQ_SETTLE_S;
}

static void fusion_faultD(void)
{
    fusion_reacquireD(fusion_baroDown());
    s_covResets++;
    s_vertEvents |= FUSION_VF_COV;
}

/* Metres north/east of the tangent-plane origin for the last consumed fix, or
 * zero before an origin exists. The difference is taken in the receiver's
 * native 1e-7 degree integers before anything becomes a float: float32 holds
 * only about seven digits, so converting first would quantise the latitude to
 * roughly 0.4 m and throw away most of what the receiver is telling us. */
static void fusion_gnssNE(float32 *zN, float32 *zE)
{
    if (s_originOk != FALSE)
    {
        /* The differences are named rather than cast in place: MISRA 10.8
         * forbids casting a composite expression to a wider type, and naming
         * them also makes it obvious that the subtraction happens in the
         * receiver's integers, which is the whole point. */
        const sint32 dLat = s_gnssLat - s_originLat;
        const sint32 dLon = s_gnssLon - s_originLon;

        *zN = (float32)dLat * FUSION_1E7_TO_DEG * FUSION_M_PER_DEG_LAT;
        *zE = (float32)dLon * FUSION_1E7_TO_DEG * s_mPerDegLon;
    }
    else
    {
        *zN = 0.0f;
        *zE = 0.0f;
    }
}

/* A horizontal channel is numerically unusable: re-acquire it from the last
 * GNSS position and count it. north selects the channel. */
static void fusion_faultH(Fusion_Chan *ch, boolean north)
{
    float32 zN;
    float32 zE;

    fusion_gnssNE(&zN, &zE);
    fusion_chanReacquire(ch, (north != FALSE) ? zN : zE);
    s_covResets++;
}

/* Correct the DOWN channel with the latched barometer sample. */
static void fusion_correctBaro(void)
{
    /* The barometer is a RELATIVE sensor here: it measures d plus whatever the
     * weather has done to the reference since boot, which is the measBias
     * state. h therefore has a 1 in both slots. */
    static const float32 h[FS_N] = { 1.0f, 0.0f, 0.0f, 1.0f };
    const float32 z = fusion_baroDown();
    /* Barometer noise: with the rotors spinning the rotor wash dominates it
     * (measured 2026-11-28: sd 0.64-0.73 m with the rotors on the ground,
     * 0.40-0.70 m airborne, 0.05 m in free air, 0.02 m motors off), so R uses
     * sigmaBaroSpin [m] while s_rotorsOn and sigmaBaro otherwise. The gate, its
     * floor, the reject run and the settling phase below are unchanged (R_eff
     * is the larger of the two). Cost: one branch per barometer sample. */
    const float32 sb = (s_rotorsOn != FALSE)
                     ? FusionCal_positive(g_fusionCal.sigmaBaroSpin, 0.0f,
                                          FCAL_SIGMA_BARO_SPIN)
                     : FusionCal_positive(g_fusionCal.sigmaBaro, 0.0f,
                                          FUSION_SIGMA_BARO);
    const float32 gm = FusionCal_positive(g_fusionCal.gateMinM, 0.0f,
                                          FUSION_GATE_MIN_M);
    const float32 gs = FusionCal_positive(g_fusionCal.gateSigmaSq, 0.0f,
                                          FUSION_GATE_SIGMA_SQ);
    float32 y = 0.0f;
    float32 r = sb * sb;
    uint8   result;

    float32 gsEff = gs;

    if (s_vertSettleS > 0.0f)
    {
        /* settling phase, see FUSION_REACQ_SETTLE_S. The larger R applies to
         * the UPDATE only; the gate must not widen with it (a gate of
         * gateSigmaSq * S grows with R_eff and with the fresh prior, 5 m and more,
         * and let a real 2.5 m barometer step in unrejected and uncounted). With
         * gateSigmaSq = 0 the threshold is the gateMinM floor, i.e. the
         * narrowest gate there is. */
        const float32 rSettle = (0.5f * gm) * (0.5f * gm);

        gsEff = 0.0f;

        if (rSettle > r)
        {
            r = rSettle;
        }
    }

    result = fusion_chanUpdate(&s_chD, h, z, r, gsEff, gm * gm, FUSION_NO_SLEW, &y);

    if (result == FUSION_UPD_ACCEPTED)
    {
        s_navState.innov = y;
        s_chD.rejectRun  = 0u;
        /* Anchoring of the vertical channel requires a FUSED BAROMETER sample;
         * a GNSS-altitude update must not clear "not anchored" by itself. */
        s_chD.anchored   = TRUE;
    }
    else if (result == FUSION_UPD_FAULT)
    {
        s_navState.innov = 0.0f;
        fusion_faultD();
    }
    else
    {
        s_navState.innov = y;
        s_navState.rejects++;
        s_chD.rejectRun++;

        if (s_chD.rejectRun >= FUSION_REJECT_MAX)
        {
            /* Half a second of unbroken disagreement. The barometer is not the
             * one that is wrong: re-acquire from it and start over.
             *
             * The WHOLE state is re-acquired (mean and covariance together --
             * a half reset leaves the state incoherent), with one exception:
             * the barometer-bias mean is KEPT, see fusion_reacquireD. The
             * 2026-08 failure that once justified zeroing it (a corrupt burst
             * drove it to +2125 m) is now handled by fusion_boundMeasBias,
             * which holds it inside +/-FUSION_MEASB_MAX. */
            fusion_reacquireD(z);
            s_navState.resets++;
            s_vertEvents |= FUSION_VF_BARO_RUN;
        }
        else
        {
            /* Rejected, run still short. Nothing else happens on purpose: the
             * covariance is NOT widened any more (see FUSION_REJECT_MAX). */
        }
    }
}

/* Correct all three channels with the latched GNSS fix. */
static void fusion_correctGnss(void)
{
    static const float32 hPos[FS_N] = { 1.0f, 0.0f, 0.0f, 0.0f };
    static const float32 hVel[FS_N] = { 0.0f, 1.0f, 0.0f, 0.0f };
    float32 hAcc = s_gnssHAcc;
    float32 rPos;
    float32 gateMinSq;
    float32 zN;
    float32 zE;
    float32 headRad;
    float32 yN = 0.0f;
    float32 yE = 0.0f;
    uint8   rN;
    uint8   rE;
    boolean okN;
    boolean okE;

    if (hAcc < FUSION_GNSS_HACC_MIN)
    {
        hAcc = FUSION_GNSS_HACC_MIN;
    }
    else
    {
        /* the receiver is already being suitably modest */
    }

    /* Inflate the position R. The receiver's hAcc describes a single fix; it
     * does NOT describe ten per second, because consecutive NAV-PVT solutions
     * share most of their information. Counting them as independent is what
     * drove varN to claim 0.3 m against a measured 2.59 m. See FusionCal.h. */
    rPos      = hAcc * hAcc
              * FusionCal_positive(g_fusionCal.gnssPosRScale, 0.0f, 1.0f);
    gateMinSq = FUSION_GNSS_GATE_MIN_M * FUSION_GNSS_GATE_MIN_M;

    if (s_originOk == FALSE)
    {
        /* First usable fix defines the tangent plane. The longitude scale is
         * frozen at the origin latitude — recomputing it as the vehicle moves
         * would make the plane subtly non-Euclidean and the position estimate
         * would not close on itself. */
        const float32 latDeg = (float32)s_gnssLat * FUSION_1E7_TO_DEG;

        s_originLat  = s_gnssLat;
        s_originLon  = s_gnssLon;
        s_originAlt  = s_gnssAlt;
        s_mPerDegLon = FUSION_M_PER_DEG_LON * cosf(latDeg * FUSION_DEG_TO_RAD);

        /* Anchor GNSS altitude to whatever the vertical channel already
         * believes, so switching the barometer from "the only reference" to
         * "a relative sensor with a bias" does not step the altitude. From
         * here on, the DIFFERENCE between the two sensors is what the measBias
         * state tracks — which is the whole reason the barometer's weather
         * drift stops leaking into altitude. */
        s_originAltOffset = s_chD.x[FS_POS];

        s_originOk = TRUE;
        s_navState.originSet    = 1u;
        s_navState.originLatDeg = latDeg;
        s_navState.originLonDeg = (float32)s_gnssLon * FUSION_1E7_TO_DEG;
        s_navState.originAltM   = s_gnssAlt;
    }
    else
    {
        /* origin already established */
    }

    /* Position, as metres from the origin on the tangent plane. */
    fusion_gnssNE(&zN, &zE);

    rN = fusion_chanUpdate(&s_chN, hPos, zN, rPos, FUSION_GNSS_GATE_K * FUSION_GNSS_GATE_K,
                           gateMinSq, FUSION_NO_SLEW, &yN);
    rE = fusion_chanUpdate(&s_chE, hPos, zE, rPos, FUSION_GNSS_GATE_K * FUSION_GNSS_GATE_K,
                           gateMinSq, FUSION_NO_SLEW, &yE);
    okN = (rN == FUSION_UPD_ACCEPTED) ? TRUE : FALSE;
    okE = (rE == FUSION_UPD_ACCEPTED) ? TRUE : FALSE;
    /* horizontal anchoring: an accepted POSITION fix (a velocity update alone
     * does not anchor) */
    if (okN != FALSE) { s_chN.anchored = TRUE; }
    if (okE != FALSE) { s_chE.anchored = TRUE; }

    s_navState.innovN = yN;
    s_navState.innovE = yE;

    /* Position reject runs, counted here and ONLY for the position update: the
     * velocity update below must not zero them (see fusion_chanUpdate). */
    s_chN.rejectRun = (okN != FALSE) ? 0u : (s_chN.rejectRun + 1u);
    s_chE.rejectRun = (okE != FALSE) ? 0u : (s_chE.rejectRun + 1u);

    /* A failed update leaves the channel unusable: re-acquire it. The position
     * update is not re-run -- the next fix does that. */
    if (rN == FUSION_UPD_FAULT)
    {
        fusion_faultH(&s_chN, TRUE);
    }
    if (rE == FUSION_UPD_FAULT)
    {
        fusion_faultH(&s_chE, FALSE);
    }

    if ((okN != FALSE) && (okE != FALSE))
    {
        s_navState.gnssUpdates++;
    }
    else
    {
        s_navState.gnssRejects++;

        if ((s_chN.rejectRun >= FUSION_REJECT_MAX) || (s_chE.rejectRun >= FUSION_REJECT_MAX))
        {
            /* A run of rejected fixes means the horizontal state is wrong, not
             * the receiver. Re-acquire, exactly as the vertical channel does. */
            /* Same rule as the vertical channel: the covariance is going back
             * to its prior, so the mean must too -- all of it. These were
             * leaving accBias untouched. */
            fusion_chanReacquire(&s_chN, zN);
            fusion_chanReacquire(&s_chE, zE);
        }
        else
        {
            fusion_chanInflate(&s_chN);
            fusion_chanInflate(&s_chE);
        }
    }

    /* Velocity. The receiver reports it as a 2-D speed and a heading, so it
     * has to be resolved onto north and east before either channel can use it.
     * This is the measurement that makes the horizontal accelerometer bias
     * observable — position alone would leave bias and velocity entangled. */
    headRad = s_gnssHeading * FUSION_DEG_TO_RAD;

    {
        const float32 sv   = FusionCal_positive(g_fusionCal.sigmaGnssVel, 0.0f,
                                               FUSION_SIGMA_GNSS_VEL);
        const float32 rVel = sv * sv;
        const float32 vN   = s_gnssSpeed * cosf(headRad);
        const float32 vE   = s_gnssSpeed * sinf(headRad);
        const float32 gateMinVelSq = 25.0f;   /* 5 m/s: a corrupt fix, not a manoeuvre */
        float32 yvN = 0.0f;
        float32 yvE = 0.0f;

        /* Published rather than discarded: without these the velocity NIS
         * (var(y)/(P+R)) cannot be computed, and the velocity channel is
         * exactly the one the PSD reparametrisation above retunes. */
        if (fusion_chanUpdate(&s_chN, hVel, vN, rVel, FUSION_GATE_SIGMA_SQ,
                              gateMinVelSq, FUSION_NO_SLEW, &yvN) == FUSION_UPD_FAULT)
        {
            fusion_faultH(&s_chN, TRUE);
        }
        if (fusion_chanUpdate(&s_chE, hVel, vE, rVel, FUSION_GATE_SIGMA_SQ,
                              gateMinVelSq, FUSION_NO_SLEW, &yvE) == FUSION_UPD_FAULT)
        {
            fusion_faultH(&s_chE, FALSE);
        }

        s_navState.innovVelN = yvN;
        s_navState.innovVelE = yvE;
    }

    /* GNSS altitude, which is what makes the BAROMETER bias observable: the
     * barometer sees (d + bias) and this sees d, so the pair separates them.
     *
     * vAcc is typically 1.5 to 2 times hAcc because every satellite is above
     * the receiver and the vertical geometry is inherently poor, so this is
     * deliberately a weak measurement — it is here to pin the slow drift, not
     * to compete with the barometer for short-term altitude. */
    {
        const float32 zD    = -(s_gnssAlt - s_originAlt) + s_originAltOffset;
        const float32 sigma = hAcc * 2.0f;
        /* The GNSS altitude may move the position by slew [m/s] * time since
         * the last fix [s] at most (SWE1-FW-010): the barometer carries the
         * short term, GNSS only pins the slow drift. slew is read directly,
         * NaN or absurd -> 0.001, 0 = update off. maxStep = slew * dtFix [m]. */
        const float32 slewCal = g_fusionCal.gnssAltSlewMps;
        const float32 slew    = ((slewCal >= 0.0f) && (slewCal < FUSIONCAL_MAX))
                              ? slewCal : FCAL_GNSS_ALT_SLEW;
        const float32 maxStep = slew * s_dtSinceGnssAlt;
        float32 yd = 0.0f;

        if (fusion_chanUpdate(&s_chD, hPos, zD, sigma * sigma,
                              FUSION_GNSS_GATE_K * FUSION_GNSS_GATE_K,
                              gateMinSq, maxStep, &yd) == FUSION_UPD_FAULT)
        {
            fusion_faultD();
        }

        /* Reset on EVERY fix offered, whether the update ran, was rejected by
         * the gate or was switched off: the interval is the time since the
         * fix was offered, not since it was fused. */
        s_dtSinceGnssAlt = 0.0f;
    }

    s_navState.horizontalOk = (s_chN.anchored != FALSE) ? 1u : 0u;
}

/* Decide whether the vertical estimate is usable and publish WHY not.
 *
 * Reasons (bit = FUSION_VF_*), all evaluated on this tick's final state:
 *   not anchored; covariance not finite or indefinite (fusion_chanHealthy);
 *   position variance p00 [m^2] above gateMinM^2 (the gate floor [m] squared,
 *   cal value, the point where the gate could no longer tell a bad sample from
 *   a good one); barometer reject run >= FUSION_VERT_RUN_FLAG samples;
 *   |velD| [m/s] above velDMax; |accBiasD| [m/s^2] above accBiasDMax.
 * A breach of velDMax additionally RE-ACQUIRES the vertical state (counted in
 * resets): a velocity that cannot be real means the state is wrong, and the
 * filter would otherwise integrate it into position at that speed for as long
 * as it likes (flight 2: +57 m/s, +660 m). The re-acquisition removes the
 * breach from the state, so it is also recorded as an event.
 *
 * Hysteresis: s_vertReasons accumulates every reason seen since the episode
 * began, and verticalOk returns to 1 only when FUSION_VERT_HOLD_S seconds have
 * passed without any reason (state or event); then the bits clear with it.
 * So verticalOk == 0 always comes with a non-zero vertFault.
 *
 * Cost: three FusionCal reads, one fusion_chanHealthy (about 100 compares), a
 * handful of compares -- under 1 us per tick at 200 MHz. */
/* \return v when lo <= v <= hi (false for NaN), else def. */
static float32 fusion_calInRange(float32 v, float32 lo, float32 hi, float32 def)
{
    return ((v >= lo) && (v <= hi)) ? v : def;
}

static void fusion_vertStatus(float32 dt)
{
    const float32 gm      = FusionCal_positive(g_fusionCal.gateMinM, 0.0f,
                                               FUSION_GATE_MIN_M);
    const float32 velMax  = fusion_calInRange(g_fusionCal.velDMax,
                                              FUSION_VEL_D_MAX_LO, FUSION_VEL_D_MAX_HI,
                                              FCAL_VEL_D_MAX);
    const float32 biasMax = fusion_calInRange(g_fusionCal.accBiasDMax,
                                              FUSION_ACC_BIAS_MAX_LO, FUSION_ACC_BIAS_MAX_HI,
                                              FCAL_ACC_BIAS_D_MAX);
    uint8 now = s_vertEvents;

    s_vertEvents = 0u;

    /* NaN-safe: "not inside the limit" is true for NaN. */
    if (!(fabsf(s_chD.x[FS_VEL]) <= velMax))
    {
        fusion_reacquireD(fusion_baroDown());
        s_navState.resets++;
        now |= FUSION_VF_VEL;
    }

    if (s_chD.anchored == FALSE)
    {
        now |= FUSION_VF_NOT_ANCHORED;
    }
    if (fusion_chanHealthy(&s_chD) == FALSE)
    {
        now |= FUSION_VF_COV;
    }
    if (!(s_chD.p[FS_POS][FS_POS] <= (gm * gm)))
    {
        now |= FUSION_VF_POS_VAR;
    }
    if (s_chD.rejectRun >= FUSION_VERT_RUN_FLAG)
    {
        now |= FUSION_VF_BARO_RUN;
    }
    if (!(fabsf(s_chD.x[FS_ACCB]) <= biasMax))
    {
        now |= FUSION_VF_ACC_BIAS;
    }

    if (now != 0u)
    {
        s_vertReasons |= now;
        s_vertCleanS   = 0.0f;
    }
    else
    {
        s_vertCleanS += dt;

        if (s_vertCleanS >= FUSION_VERT_HOLD_S)
        {
            s_vertReasons = 0u;
        }
    }

    s_navState.verticalOk = (s_vertReasons == 0u) ? 1u : 0u;
    s_navState.vertFault  = s_vertReasons;
}

void Fusion_update(FusionValues *fusion, const float32 accNed[3], float32 dt, boolean valid,
                   boolean rotorsOn)
{
    s_rotorsOn = rotorsOn;

    if ((valid != FALSE) && (dt > FUSION_DT_MIN) && (dt < FUSION_DT_MAX)
        && (fusion_usable(accNed[0], FUSION_INPUT_MAX) != FALSE)
        && (fusion_usable(accNed[1], FUSION_INPUT_MAX) != FALSE)
        && (fusion_usable(accNed[2], FUSION_INPUT_MAX) != FALSE))
    {
        const float32 aN = fusion_clampAcc(accNed[0]);
        const float32 aE = fusion_clampAcc(accNed[1]);
        const float32 aD = fusion_clampAcc(accNed[2]);

        s_navState.a_N = aN;
        s_navState.a_E = aE;
        s_navState.a_D = aD;

        s_invalidS = 0.0f;
        if (s_dtSinceGnssAlt < (FUSION_DT_SINCE_GNSS_ALT_MAX_S - dt))
        {
            s_dtSinceGnssAlt += dt;
        }
        else
        {
            s_dtSinceGnssAlt = FUSION_DT_SINCE_GNSS_ALT_MAX_S;
        }
        if (s_vertSettleS > 0.0f)
        {
            s_vertSettleS -= dt;
        }

        if (fusion_chanPredict(&s_chD, aD, dt) == FALSE)
        {
            fusion_faultD();
        }
        if (fusion_chanPredict(&s_chN, aN, dt) == FALSE)
        {
            fusion_faultH(&s_chN, TRUE);
        }
        if (fusion_chanPredict(&s_chE, aE, dt) == FALSE)
        {
            fusion_faultH(&s_chE, FALSE);
        }

        {
            BaroLatch_t baroSnap;

            /* gen differs from what was already fused -> a new sample is
             * waiting. A failed (torn) read is treated the same as "nothing
             * new": the cache from the last good consumption is left alone,
             * exactly as the original s_baroNew==FALSE path did. */
            if ((baroLatch_get(&baroSnap) != FALSE) && (baroSnap.gen != s_baroLastGen))
            {
                s_baroAlt     = baroSnap.altM;
                s_baroRef     = baroSnap.refM;
                s_baroLastGen = baroSnap.gen;

                fusion_correctBaro();
                fusion_boundMeasBias(&s_chD);
            }
            else
            {
                /* no new barometer sample this tick */
            }
        }

        {
            GnssLatch_t gnssSnap;

            if ((gnssLatch_get(&gnssSnap) != FALSE) && (gnssSnap.gen != s_gnssLastGen))
            {
                s_gnssLat     = gnssSnap.lat;
                s_gnssLon     = gnssSnap.lon;
                s_gnssAlt     = gnssSnap.altM;
                s_gnssSpeed   = gnssSnap.speedMps;
                s_gnssHeading = gnssSnap.headingDeg;
                s_gnssHAcc    = gnssSnap.hAccM;
                s_gnssLastGen = gnssSnap.gen;

                fusion_correctGnss();
                s_navState.gnssITow = gnssSnap.iTOW;
            }
            else
            {
                /* no new fix this tick */
            }
        }

        fusion_vertStatus(dt);
    }
    else
    {
        /* Time without a valid tick; a nonsense dt counts as one nominal 1 kHz
         * tick (1 ms) so one corrupt interval cannot trip the hold by itself.
         * verticalOk is only evaluated on valid ticks, so an outage has to be
         * noticed here (reason bit 6). */
        s_invalidS += ((dt > FUSION_DT_MIN) && (dt < FUSION_DT_MAX)) ? dt : 0.001f;

        if (s_invalidS > FUSION_INVALID_HOLD_S)
        {
            s_vertReasons |= FUSION_VF_NO_TICK;
            s_vertCleanS   = 0.0f;
            s_navState.verticalOk = 0u;
            s_navState.vertFault  = s_vertReasons;
        }

        /* Freeze rather than integrate a stale sample or a nonsense interval.
         * The first call after boot lands here: dt is then whatever the STM
         * counter held, up to 42.9 s, and integrating that would put the
         * estimate kilometres away before the barometer could pull it back. */
    }

    /* Producer-owned running counters (FusionLatch.h): read every tick
     * regardless of whether a new sample latched, exactly like the original
     * code, where the setters incremented s_navState.dropped/gnssDupes
     * directly and unconditionally. A single 32-bit field needs no gen
     * protection (SharedRam.h rule 3), so these are plain volatile reads. */
    s_navState.dropped   = g_baroLatch.droppedCount + g_gnssLatch.droppedCount;
    s_navState.gnssDupes = g_gnssLatch.dupesCount;

    s_navState.a_d      = s_chD.x[FS_POS];
    s_navState.a_v_d    = s_chD.x[FS_VEL];
    s_navState.accBiasD = s_chD.x[FS_ACCB];
    s_navState.baroBias = s_chD.x[FS_MEASB];
    s_navState.p00      = s_chD.p[FS_POS][FS_POS];

    s_navState.posN     = s_chN.x[FS_POS];
    s_navState.posE     = s_chE.x[FS_POS];
    s_navState.velN     = s_chN.x[FS_VEL];
    s_navState.velE     = s_chE.x[FS_VEL];
    s_navState.accBiasN = s_chN.x[FS_ACCB];
    s_navState.accBiasE = s_chE.x[FS_ACCB];
    s_navState.pNN      = s_chN.p[FS_POS][FS_POS];

    s_navState.covResets  = s_covResets;
    s_navState.vertFault  = (uint8)((s_navState.vertFault & 0x7Fu)
                          | ((s_rotorsOn != FALSE) ? FUSION_VF_ROTORS_ON : 0u));

    *fusion = s_navState;
}

/* CPU0 ONLY (SensorTask_baro). Writes g_baroLatch (FusionLatch.h): payload
 * fields -> Ifx__dsync() -> gen++, same discipline as NavState_publish() --
 * see SharedRam.h rule 3. droppedCount is a standalone counter and needs no
 * barrier of its own. */
void Fusion_setBaroAlt(float32 altM, boolean valid)
{
    /* A NaN or infinite altitude is dropped here rather than fused. It cannot
     * be caught later: see fusion_usable(). The barometric formula upstream is
     * a powf() of a pressure ratio, so a corrupt pressure of the wrong sign is
     * all it takes to produce one. */
    if ((valid != FALSE) && (fusion_usable(altM, FUSION_ALT_MAX) == FALSE))
    {
        /* Counted, not just dropped: a silently discarded sample makes a
         * failing sensor indistinguishable from a healthy one. */
        g_baroLatch.droppedCount = g_baroLatch.droppedCount + 1u;
    }
    else if (valid != FALSE)
    {
        g_baroLatch.altM = altM;

        /* The first valid sample defines d = 0. Taking the reference here, not
         * at power-on, keeps the filter working in RELATIVE altitude: the
         * sea-level formula carries weather bias, and none of that belongs in
         * the state. */
        if (g_baroLatch.refOk == 0u)
        {
            g_baroLatch.refM  = altM;
            g_baroLatch.refOk = 1u;
        }
        else
        {
            /* reference already taken */
        }

        /* cppcheck-suppress misra-c2012-17.3 ; deviation: Ifx__dsync() wraps
         * TASKING's __dsync() intrinsic, which has no declaration anywhere
         * cppcheck can see (SharedRam.h). */
        Ifx__dsync();
        g_baroLatch.gen = g_baroLatch.gen + 1u;
    }
    else
    {
        /* Read failed — drop the sample rather than re-fuse the last one. */
    }
}

/* CPU0 ONLY (SensorTask_gnss). Writes g_gnssLatch (FusionLatch.h) on a new
 * fix: payload -> Ifx__dsync() -> gen++ (SharedRam.h rule 3). s_lastITow/
 * s_haveITow are plain fusion.c statics, not part of the shared block --
 * only this function ever touches them (see their declaration above). */
void Fusion_setGnss(sint32 latDeg1e7, sint32 lonDeg1e7, float32 altM,
                    float32 speedMps, float32 headingDeg, float32 hAccM,
                    uint32 iTOW, boolean valid)
{
    if (valid != FALSE)
    {
        /* Solutions arrive at 10 Hz (CFG_RATE_MEAS = 100 ms, one NAV-PVT per
         * epoch) and this is polled at 10 Hz on an independent clock, so the
         * two beat against each other: most polls carry a new fix, some carry
         * the one already fused. Without the time-of-week check those repeats
         * would be counted as fresh evidence and the covariance would shrink
         * for information that was never there. */
        /* Assigned through an if rather than from the && chain directly: the
         * chain has essential type int, and storing that in a boolean (an
         * unsigned char here) is a narrowing across type categories that
         * MISRA 10.3 rejects. Same idiom as the rest of this file. */
        boolean sane = FALSE;

        if ((fusion_usable(altM, FUSION_ALT_MAX) != FALSE)
            && (fusion_usable(speedMps, FUSION_INPUT_MAX) != FALSE)
            && (fusion_usable(headingDeg, FUSION_INPUT_MAX) != FALSE)
            && (fusion_usable(hAccM, FUSION_ALT_MAX) != FALSE))
        {
            sane = TRUE;
        }
        else
        {
            /* at least one field is NaN, infinite or absurd */
        }

        if (sane == FALSE)
        {
            g_gnssLatch.droppedCount = g_gnssLatch.droppedCount + 1u;
        }
        else if ((s_haveITow == FALSE) || (iTOW != s_lastITow))
        {
            s_lastITow    = iTOW;
            s_haveITow    = TRUE;

            g_gnssLatch.lat        = latDeg1e7;
            g_gnssLatch.lon        = lonDeg1e7;
            g_gnssLatch.altM       = altM;
            g_gnssLatch.speedMps   = speedMps;
            g_gnssLatch.headingDeg = headingDeg;
            g_gnssLatch.hAccM      = hAccM;
            g_gnssLatch.iTOW       = iTOW;

            /* cppcheck-suppress misra-c2012-17.3 ; deviation: see
             * Fusion_setBaroAlt() above. */
            Ifx__dsync();
            g_gnssLatch.gen = g_gnssLatch.gen + 1u;
        }
        else
        {
            /* Same fix as last time. Counted rather than ignored silently: a
             * dupe count of exactly zero over a long run means iTOW is not
             * changing at all, and a count near the poll rate means the fix is
             * not being refreshed. Both are faults that leave the position
             * looking entirely plausible. */
            g_gnssLatch.dupesCount = g_gnssLatch.dupesCount + 1u;
        }
    }
    else
    {
        /* No usable solution. Deliberately NOT clearing s_haveITow: when the
         * fix comes back its iTOW will have moved on anyway, and forgetting it
         * would only risk re-fusing a stale fix. */
    }
}
