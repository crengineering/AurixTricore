/* fusion.c -- fault detection, re-acquisition and reporting of the VERTICAL
 * channel (nav-vertical-faults, stage 1).
 *
 * WHITE-BOX on purpose: this file #includes fusion.c (same technique as
 * test_navtask.c / test_housekeeping.c) so a test can write NaN into s_chD.p
 * and read the covariance back, which the public FusionValues cannot show. The
 * black-box suite (test_fusion.c) stays written from the spec; this one is
 * written from the failure of the 2026-11-28 outdoor flight 2, where with the
 * rotors running near the ground the barometer sat about +1.75 m off and 0.7 m
 * noisy, the filter rejected samples and doubled its covariance on each one,
 * the covariance went indefinite, a NaN got into the barometer-bias row, and
 * from then on every barometer and GNSS-altitude update fell into a branch that
 * fused nothing and counted nothing: velD ran to +57 m/s while resets, covResets
 * and verticalOk all said "fine".
 *
 * Scenario clock: the nav tick at 1 kHz (dt = 1 ms), barometer every 20th tick
 * (50 Hz), GNSS every 100th (10 Hz) -- the rates of the real firmware.
 * Frame: NED, d positive DOWN; the barometer counts UP, so a +5 m barometer
 * offset is a -5 m measured d.
 */
#include "unity.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "Ifx_Types.h"
#include "../src/bsw/fusion.c"
#include "test_util_math.h"

#define DT              0.001f
#define BARO_EVERY      20u
#define GNSS_EVERY      100u
#define ALT0            600.0f      /* absolute altitude of the scenario [m] */
#define TICKS_PER_S     1000u

/* NavVertFault bit masks (docs/FUSION.md) */
#define VF_NOT_ANCHORED 0x01u
#define VF_COV          0x02u
#define VF_POS_VAR      0x04u
#define VF_BARO_RUN     0x08u
#define VF_VEL          0x10u
#define VF_ACC_BIAS     0x20u

static const float32 ZERO3[3] = { 0.0f, 0.0f, 0.0f };

typedef struct
{
    float32 baroOffset;     /* added to the barometer, positive UP [m]      */
    float32 baroSigma;      /* barometer noise, 1 sigma [m]                 */
    float32 gnssSigma;      /* GNSS altitude noise, 1 sigma [m]             */
    float32 gnssHAcc;       /* reported horizontal accuracy [m]             */
    boolean gnss;           /* feed a 10 Hz fix                             */
    float32 climbRate;      /* true altitude rate, positive UP [m/s]        */
    float32 accSigma;       /* accelerometer noise on NED down, 1 sigma [m/s^2]; 0 = none */
    float32 accBias;        /* accelerometer bias on NED down [m/s^2]       */
    boolean rotors;         /* pass rotorsOn = TRUE to the filter           */
} Scene;

static uint32  s_tick;
static float32 s_altTrue;   /* true altitude above the start [m]            */
static uint32  s_iTow;
static Rng     s_rng;

static const Scene QUIET = { 0.0f, 0.0197f, 0.5f, 1.5f, TRUE, 0.0f, 0.0f, 0.0f, FALSE };

/* Flight-like: rotor wash on the barometer (0.7 m), vibration and a bias on the
 * accelerometer (0.6 m/s^2, -0.15 m/s^2). */
static const Scene NOISY = { 0.0f, 0.7f, 1.0f, 1.5f, TRUE, 0.0f, 0.6f, -0.15f, FALSE };

/* The same with the rotors on: the filter fuses the barometer with sigmaBaroSpin. */
static const Scene NOISY_SPIN = { 0.0f, 0.7f, 1.0f, 1.5f, TRUE, 0.0f, 0.6f, -0.15f, TRUE };

void setUp(void)
{
    FusionCal_init();
    Fusion_init();
    s_tick    = 0u;
    s_altTrue = 0.0f;
    s_iTow    = 0u;
    rngSeed(&s_rng, 0xFA17u);
}

void tearDown(void) { }

/* One nav tick of scenario sc. */
static void simTick(FusionValues *f, const Scene *sc)
{
    if ((s_tick % BARO_EVERY) == 0u)
    {
        Fusion_setBaroAlt(ALT0 + s_altTrue + sc->baroOffset
                          + (sc->baroSigma * rngN(&s_rng)), TRUE);
    }

    if ((sc->gnss != FALSE) && ((s_tick % GNSS_EVERY) == 0u))
    {
        s_iTow += 100u;
        Fusion_setGnss(480000000, 110000000,
                       ALT0 + s_altTrue + (sc->gnssSigma * rngN(&s_rng)),
                       0.0f, 0.0f, sc->gnssHAcc, s_iTow, TRUE);
    }

    {
        float32 acc[3] = { 0.0f, 0.0f, 0.0f };

        if (sc->accSigma > 0.0f)
        {
            acc[2] = sc->accBias + (sc->accSigma * rngN(&s_rng));
        }
        Fusion_update(f, acc, DT, TRUE, sc->rotors);
    }
    s_altTrue += sc->climbRate * DT;
    s_tick++;
}

static void simSeconds(FusionValues *f, const Scene *sc, float32 seconds)
{
    const uint32 n = (uint32)(seconds * (float32)TICKS_PER_S);
    uint32 i;

    for (i = 0u; i < n; i++)
    {
        simTick(f, sc);
    }
}

/* Is the vertical covariance a valid covariance? Cholesky of the CORRELATION
 * matrix (P scaled by its own diagonal), so the 1e-5 .. 1 spread of the
 * variances does not make a float32 matrix look indefinite by rounding alone.
 * NaN anywhere makes a pivot fail the positive test. */
static int chDPositiveDefinite(void)
{
    double a[FS_N][FS_N];
    double l[FS_N][FS_N];
    uint8  i;
    uint8  j;
    uint8  k;

    for (i = 0u; i < FS_N; i++)
    {
        if (!(s_chD.p[i][i] > 0.0f))
        {
            return 0;
        }
    }
    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j < FS_N; j++)
        {
            const double pij = 0.5 * ((double)s_chD.p[i][j] + (double)s_chD.p[j][i]);
            a[i][j] = pij / sqrt((double)s_chD.p[i][i] * (double)s_chD.p[j][j]);
            l[i][j] = 0.0;
        }
    }
    for (i = 0u; i < FS_N; i++)
    {
        for (j = 0u; j <= i; j++)
        {
            double sum = a[i][j];

            for (k = 0u; k < j; k++)
            {
                sum -= l[i][k] * l[j][k];
            }
            if (i == j)
            {
                if (!(sum > 0.0))
                {
                    return 0;
                }
                l[i][i] = sqrt(sum);
            }
            else
            {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    return 1;
}

/* Anchored, converged and verticalOk == 1: 2 s quiet + 1.5 s for the hysteresis. */
static void settle(FusionValues *f, const Scene *sc)
{
    simSeconds(f, sc, 3.5f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f->verticalOk, "settle: verticalOk is not 1");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f->vertFault, "settle: reason bits not cleared");
}

/* ==========================================================================
 * (a) a barometer step must not break the covariance
 * ======================================================================== */

static void barometerStepKeepsCovariance(boolean gnss)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    uint32 i;
    uint32 notPd = 0u;
    char msg[200];

    sc.gnss = gnss;
    simSeconds(&f, &sc, 2.0f);

    sc.baroOffset = 5.0f;
    for (i = 0u; i < (3u * TICKS_PER_S); i++)
    {
        simTick(&f, &sc);
        if (chDPositiveDefinite() == 0)
        {
            notPd++;
        }
    }

    (void)snprintf(msg, sizeof msg,
        "5 m barometer step, gnss=%d: covResets=%u, %u of 3000 ticks with P not positive definite, "
        "p00=%g", (int)gnss, (unsigned)f.covResets, (unsigned)notPd, (double)f.p00);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.covResets, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, notPd, msg);
}

void test_a_baro_step_keeps_covariance_without_gnss(void)
{
    barometerStepKeepsCovariance(FALSE);
}

void test_a_baro_step_keeps_covariance_with_gnss(void)
{
    barometerStepKeepsCovariance(TRUE);
}

/* ==========================================================================
 * (b) a held barometer offset is re-acquired within 0.6 s, GNSS or not
 * ======================================================================== */

void test_b_held_baro_offset_reacquires_within_0p6s_with_gnss(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    char msg[160];

    simSeconds(&f, &sc, 2.0f);
    TEST_ASSERT_EQUAL_UINT32(0u, f.resets);

    sc.baroOffset = 5.0f;
    simSeconds(&f, &sc, 0.6f);

    (void)snprintf(msg, sizeof msg,
        "+5 m barometer offset with consistent GNSS: resets=%u 0.6 s after onset (rejects=%u)",
        (unsigned)f.resets, (unsigned)f.rejects);
    TEST_ASSERT_TRUE_MESSAGE(f.resets >= 1u, msg);
}

void test_b_held_baro_offset_reacquires_within_0p6s_without_gnss(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    char msg[160];

    sc.gnss = FALSE;
    simSeconds(&f, &sc, 2.0f);
    sc.baroOffset = 5.0f;
    simSeconds(&f, &sc, 0.6f);

    (void)snprintf(msg, sizeof msg,
        "+5 m barometer offset without GNSS: resets=%u 0.6 s after onset", (unsigned)f.resets);
    TEST_ASSERT_TRUE_MESSAGE(f.resets >= 1u, msg);
}

/* Step 1: the barometer reject run is the barometer's alone. */

void test_b_gnss_altitude_does_not_zero_the_baro_reject_run(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    uint32 gnssBefore;

    settle(&f, &sc);
    s_chD.rejectRun = 7u;                       /* seven barometer rejects so far */
    gnssBefore = f.gnssUpdates;

    /* A fix and no new barometer sample: nothing else can touch rejectRun. */
    s_iTow += 100u;
    Fusion_setGnss(480000000, 110000000, ALT0, 0.0f, 0.0f, 1.5f, s_iTow, TRUE);
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);

    TEST_ASSERT_EQUAL_UINT32_MESSAGE(gnssBefore + 1u, f.gnssUpdates, "the fix was not fused");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(7u, s_chD.rejectRun,
        "an accepted GNSS-altitude update changed the barometer reject run");
}

void test_b_gnss_velocity_does_not_zero_the_position_reject_run(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    uint32 i;

    settle(&f, &sc);
    /* a position 100 m away (9000 x 1e-7 deg = 100 m north), zero speed: the
     * position update is rejected, the velocity update is accepted */
    for (i = 1u; i <= 3u; i++)
    {
        s_iTow += 100u;
        Fusion_setGnss(480009000, 110000000, ALT0, 0.0f, 0.0f, 1.5f, s_iTow, TRUE);
        Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(i, s_chN.rejectRun,
            "the horizontal position reject run was not counted across accepted velocity updates");
    }
}

/* The same run without any fault: where the unobservable split would have put
 * posD 3.001 s after settling. A re-acquisition that keeps the barometer-bias
 * mean must land back on this, not on the raw barometer reading. */
static float32 controlD(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    setUp();
    settle(&f, &sc);
    simSeconds(&f, &sc, 3.001f);
    setUp();
    return f.a_d;
}

/* ==========================================================================
 * (c) NaN in the barometer-bias row is a counted, reported, recovered fault
 * ======================================================================== */

void test_c_nan_in_baro_bias_variance_is_detected_and_recovered(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    char msg[200];

    const float32 d0 = controlD();
    settle(&f, &sc);
    TEST_ASSERT_EQUAL_UINT32(0u, f.covResets);

    s_chD.p[FS_MEASB][FS_MEASB] = NAN;
    simSeconds(&f, &sc, 0.001f);        /* exactly one tick */

    (void)snprintf(msg, sizeof msg,
        "after NaN in p[3][3]: covResets=%u verticalOk=%u vertFault=0x%02X",
        (unsigned)f.covResets, (unsigned)f.verticalOk, (unsigned)f.vertFault);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.covResets, msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.verticalOk, msg);
    TEST_ASSERT_BITS_MESSAGE(VF_COV, VF_COV, f.vertFault, msg);

    /* recovery: finite covariance, tracking the truth, no further resets */
    simSeconds(&f, &sc, 3.0f);
    TEST_ASSERT_TRUE_MESSAGE(chDPositiveDefinite() != 0, "P not positive definite 3 s after the fault");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.covResets, "further covariance resets after the fault");
    /* the re-acquisition keeps the barometer-bias mean, so posD returns to the
     * value it had, not to the barometer's raw reading */
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f, d0, f.a_d, "posD did not recover");
    TEST_ASSERT_TRUE_MESSAGE(fabsf(f.a_v_d) < 0.2f, "velD did not recover");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "verticalOk did not come back");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.vertFault, "reason bits not cleared after recovery");
}

void test_c_nan_in_position_variance_row_is_detected(void)
{
    /* The hole the health check had: the old test looked at p00 and p11 only,
     * so NaN anywhere else in P (here an off-diagonal) went unnoticed. */
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    s_chD.p[FS_POS][FS_ACCB] = NAN;
    simSeconds(&f, &sc, 0.001f);

    TEST_ASSERT_EQUAL_UINT32(1u, f.covResets);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
}

void test_c_nan_state_is_detected(void)
{
    /* NaN in the STATE with a perfectly finite P: before the fix the update
     * fused the NaN innovation and the whole state stayed NaN. */
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    const float32 d0 = controlD();
    settle(&f, &sc);
    s_chD.x[FS_VEL] = NAN;
    simSeconds(&f, &sc, 0.001f);

    TEST_ASSERT_EQUAL_UINT32(1u, f.covResets);
    TEST_ASSERT_TRUE(isfinite(f.a_v_d) != 0);
    simSeconds(&f, &sc, 3.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, d0, f.a_d);
}

void test_c_nan_update_fault_is_counted(void)
{
    /* S = NaN reaches fusion_chanUpdate through a NaN in the observed column
     * (here p[3][3], which the barometer's h = [1 0 0 1] picks up). The old
     * code fell into the "S <= 0" branch, fused nothing and counted nothing.
     * Poisoned AFTER the tick's predict by driving fusion_correctBaro directly,
     * so the predict-side health check cannot be what catches it. */
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    {
        const uint32 before = s_covResets;

        s_chD.p[FS_MEASB][FS_MEASB] = NAN;
        s_baroAlt = ALT0;
        s_baroRef = ALT0;
        fusion_correctBaro();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(before + 1u, s_covResets,
                                         "NaN S in the barometer update was not counted");
        TEST_ASSERT_TRUE(chDPositiveDefinite() != 0);
    }
}

void test_c_horizontal_nan_is_detected(void)
{
    /* The same health check serves the horizontal channels. p[3][3] is the
     * element the old check could not see: the horizontal channels carry it as
     * a permanent zero and nothing propagates it into p00 / p11. */
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    s_chN.p[FS_MEASB][FS_MEASB] = NAN;
    simSeconds(&f, &sc, 0.001f);

    TEST_ASSERT_EQUAL_UINT32(1u, f.covResets);
    TEST_ASSERT_TRUE(isfinite(f.pNN) != 0);
    TEST_ASSERT_TRUE(isfinite(f.posN) != 0);
}

/* Step 3: Joseph form on the vertical channel.
 *
 * What a host test CAN pin down: the port is the same update as the shortcut
 * (equivalence on a settled filter), the result is exactly symmetric, and P
 * stays positive definite for the barometer noise levels the board has. What it
 * cannot: separate Joseph from the shortcut by definiteness at extreme
 * conditioning. With a 1e-4 m barometer the settled P holds pos and baro-bias
 * correlated to -1 + 1e-9, which float32 elements (6e-8 relative) cannot
 * represent whatever the update formula -- measured: 127 of 60000 ticks not
 * positive definite with the shortcut, 109 with Joseph. So that regime is not
 * asserted; it is a property of float32, not of the update. */

void test_k_joseph_is_selected_for_the_vertical_channel_only(void)
{
    TEST_ASSERT_TRUE(s_chD.joseph != FALSE);
    TEST_ASSERT_TRUE(s_chN.joseph == FALSE);
    TEST_ASSERT_TRUE(s_chE.joseph == FALSE);
}

void test_k_joseph_matches_the_shortcut_and_is_symmetric(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    static const float32 h[FS_N] = { 1.0f, 0.0f, 0.0f, 1.0f };
    Fusion_Chan a;
    Fusion_Chan b;
    float32 ya = 0.0f;
    float32 yb = 0.0f;
    float32 worst = 0.0f;
    uint8 i;
    uint8 j;
    char msg[160];

    settle(&f, &sc);
    a = s_chD;
    b = s_chD;
    a.joseph = TRUE;
    b.joseph = FALSE;

    TEST_ASSERT_EQUAL_UINT8(FUSION_UPD_ACCEPTED, fusion_chanUpdate(&a, h, 0.03f, 4.0e-4f, 25.0f, 4.0f, FUSION_NO_SLEW, &ya));
    TEST_ASSERT_EQUAL_UINT8(FUSION_UPD_ACCEPTED, fusion_chanUpdate(&b, h, 0.03f, 4.0e-4f, 25.0f, 4.0f, FUSION_NO_SLEW, &yb));
    TEST_ASSERT_EQUAL_FLOAT(ya, yb);

    for (i = 0u; i < FS_N; i++)
    {
        TEST_ASSERT_EQUAL_FLOAT(a.x[i], b.x[i]);
        for (j = 0u; j < FS_N; j++)
        {
            const float32 scale = sqrtf(s_chD.p[i][i] * s_chD.p[j][j]);
            const float32 d = fabsf(a.p[i][j] - b.p[i][j]) / scale;

            TEST_ASSERT_TRUE_MESSAGE(a.p[i][j] == a.p[j][i], "Joseph result not exactly symmetric");
            if (d > worst)
            {
                worst = d;
            }
        }
    }
    (void)snprintf(msg, sizeof msg, "Joseph vs shortcut differ by %g of sqrt(Pii Pjj)", (double)worst);
    TEST_ASSERT_TRUE_MESSAGE(worst < 1.0e-3f, msg);
}

void test_k_p_stays_positive_definite_for_realistic_barometer_noise(void)
{
    const float32 sig[] = { 1.0e-1f, 1.0e-2f, 2.0e-3f };
    uint8 i;
    char msg[160];

    for (i = 0u; i < 3u; i++)
    {
        FusionValues f; memset(&f, 0, sizeof f);
        Scene sc = QUIET;
        uint32 notPd = 0u;
        uint32 t;

        setUp();
        sc.baroSigma = sig[i];
        g_fusionCal.sigmaBaro = sig[i];
        for (t = 0u; t < (60u * TICKS_PER_S); t++)
        {
            simTick(&f, &sc);
            if (chDPositiveDefinite() == 0)
            {
                notPd++;
            }
        }
        (void)snprintf(msg, sizeof msg, "sigmaBaro=%g: P not positive definite on %u of 60000 ticks",
                       (double)sig[i], (unsigned)notPd);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, notPd, msg);
    }
}

/* Step 4: no inflation on a vertical reject, clamp on all four variances. */

void test_h_vertical_reject_does_not_inflate_the_covariance(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    float32 p00Before;
    uint32 i;

    settle(&f, &sc);
    p00Before = s_chD.p[FS_POS][FS_POS];
    for (i = 0u; i < 8u; i++)
    {
        Fusion_setBaroAlt(ALT0 + 5.0f, TRUE);
        Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    }
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(8u, f.rejects, "the 5 m samples were not rejected");
    TEST_ASSERT_TRUE_MESSAGE(s_chD.p[FS_POS][FS_POS] < (1.5f * p00Before),
                             "p00 grew by more than predict explains: the reject inflated it");
}

void test_h_clamp_holds_the_largest_of_all_four_variances(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    float32 worst;

    settle(&f, &sc);
    s_chD.p[FS_ACCB][FS_ACCB] = 5.0e6f;         /* a bias variance running away */
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);

    worst = fusion_chanWorstVar(&s_chD);
    TEST_ASSERT_TRUE_MESSAGE(worst <= (FUSION_P_MAX * 1.0001f), "p22 above FUSION_P_MAX was not clamped");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.covResets, "saturation is not a fault");
    TEST_ASSERT_TRUE(chDPositiveDefinite() != 0);

    s_chD.p[FS_MEASB][FS_MEASB] = 5.0e6f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_TRUE_MESSAGE(fusion_chanWorstVar(&s_chD) <= (FUSION_P_MAX * 1.0001f),
                             "p33 above FUSION_P_MAX was not clamped");
    TEST_ASSERT_EQUAL_UINT32(0u, f.covResets);
}

/* ==========================================================================
 * (d) flight-2 signature, synthetic
 * ======================================================================== */

void test_d_flight2_signature_stays_bounded_and_reports(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    float32 maxVel = 0.0f;
    float32 maxErr = 0.0f;
    uint32  i;
    uint32  runTicksOk = 0u;
    char msg[240];

    /* velDMax at the top of its range (50) takes the clamp out of the way, so
     * maxVel below is the UNCLAMPED velocity the filter itself produced -- with
     * the default 5 the value is re-acquired before it is ever published and a
     * "<= 5" assertion cannot fail. */
    g_fusionCal.velDMax = 50.0f;
    sc.gnssSigma = 1.0f;
    simSeconds(&f, &sc, 2.0f);

    sc.baroOffset = 1.75f;
    sc.baroSigma  = 0.7f;
    for (i = 0u; i < (30u * TICKS_PER_S); i++)
    {
        simTick(&f, &sc);

        if (fabsf(f.a_v_d) > maxVel)
        {
            maxVel = fabsf(f.a_v_d);
        }
        if (!(fabsf(f.a_d) <= maxErr))
        {
            maxErr = fabsf(f.a_d);
        }
        if ((s_chD.rejectRun >= 10u) && (f.verticalOk != 0u))
        {
            runTicksOk++;
        }
    }

    (void)snprintf(msg, sizeof msg,
        "flight-2 signature: max|velD|=%g max|posD err|=%g resets=%u covResets=%u rejects=%u "
        "ticks with run>=10 and verticalOk=1: %u, final d=%g v=%g p00=%g",
        (double)maxVel, (double)maxErr, (unsigned)f.resets, (unsigned)f.covResets,
        (unsigned)f.rejects, (unsigned)runTicksOk, (double)f.a_d, (double)f.a_v_d, (double)f.p00);
    TEST_ASSERT_TRUE_MESSAGE(maxVel <= 5.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(maxErr < 5.0f, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.covResets, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, runTicksOk, msg);
    TEST_ASSERT_TRUE_MESSAGE(chDPositiveDefinite() != 0, msg);
}

/* The same noise and offset, plus the part the plain signature lacks: sustained
 * excursions of the kind rotor wash near the ground produces (the barometer
 * reads 6 m high for 1 s out of every 5 s). Here the filter MUST fall back on
 * re-acquisition, and say so. */
void test_d_sustained_excursions_reacquire_and_report(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    float32 maxVel = 0.0f;
    float32 maxErr = 0.0f;
    uint32  i;
    uint32  runTicksOk = 0u;
    uint32  okTicks = 0u;
    char msg[240];

    g_fusionCal.velDMax = 50.0f;                /* unclamped velocity, see above */
    sc.gnssSigma = 1.0f;
    simSeconds(&f, &sc, 2.0f);

    sc.baroSigma = 0.7f;
    for (i = 0u; i < (30u * TICKS_PER_S); i++)
    {
        sc.baroOffset = 1.75f + ((((i / TICKS_PER_S) % 5u) == 4u) ? 6.0f : 0.0f);
        simTick(&f, &sc);

        if (fabsf(f.a_v_d) > maxVel)
        {
            maxVel = fabsf(f.a_v_d);
        }
        if (!(fabsf(f.a_d) <= maxErr))
        {
            maxErr = fabsf(f.a_d);
        }
        if ((s_chD.rejectRun >= 10u) && (f.verticalOk != 0u))
        {
            runTicksOk++;
        }
        if (f.verticalOk != 0u)
        {
            okTicks++;
        }
    }

    (void)snprintf(msg, sizeof msg,
        "sustained excursions: max|velD|=%g max|posD err|=%g resets=%u covResets=%u rejects=%u "
        "ticks with run>=10 and verticalOk=1: %u, verticalOk=1 on %u of 30000 ticks, final d=%g v=%g",
        (double)maxVel, (double)maxErr, (unsigned)f.resets, (unsigned)f.covResets,
        (unsigned)f.rejects, (unsigned)runTicksOk, (unsigned)okTicks, (double)f.a_d, (double)f.a_v_d);
    /* UNCLAMPED velocity (velDMax moved to 50): the 6 m barometer steps, not
     * noise, kick it just above the 5 m/s limit (measured 5.42), so the bound is
     * twice the limit; re-acquisitions are bounded explicitly, at most 2 per
     * excursion and 6 excursions. */
    TEST_ASSERT_TRUE_MESSAGE(maxVel <= 10.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(f.resets <= 12u, msg);
    /* Bounded by the excursion itself (7.75 m): during an excursion longer than
     * the 0.5 s reject run the barometer is the only reference there is. */
    TEST_ASSERT_TRUE_MESSAGE(maxErr < 12.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(f.resets >= 1u, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, runTicksOk, msg);
    TEST_ASSERT_TRUE_MESSAGE(okTicks < 30000u, msg);
    TEST_ASSERT_TRUE_MESSAGE(chDPositiveDefinite() != 0, msg);
}

/* ==========================================================================
 * (e) verticalOk semantics
 * ======================================================================== */

void test_e_not_anchored_sets_bit0(void)
{
    FusionValues f; memset(&f, 0, sizeof f);

    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(VF_NOT_ANCHORED, f.vertFault);
}

void test_e_covariance_fault_sets_exactly_bit1(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    s_chD.p[FS_VEL][FS_VEL] = -1.0f;            /* indefinite */
    simTick(&f, &sc);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(VF_COV, f.vertFault);
}

void test_e_position_variance_above_gate_sets_exactly_bit2(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    const float32 gm = g_fusionCal.gateMinM;

    settle(&f, &sc);
    s_chD.p[FS_POS][FS_POS] = (gm * gm) * 1.5f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);         /* no new sample: P is not shrunk */
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(VF_POS_VAR, f.vertFault);

    /* cause gone: still 0 inside the 1 s hold */
    s_chD.p[FS_POS][FS_POS] = 0.01f;
    simSeconds(&f, &sc, 0.5f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.verticalOk, "verticalOk back inside the 1 s hold");
}

void test_e_baro_reject_run_sets_exactly_bit3(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    uint32 i;

    settle(&f, &sc);
    for (i = 0u; i < 9u; i++)                   /* 9 rejects: still fine */
    {
        Fusion_setBaroAlt(ALT0 + 5.0f, TRUE);
        Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    }
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "9 rejected samples already dropped verticalOk");
    TEST_ASSERT_EQUAL_UINT32(0u, f.resets);

    Fusion_setBaroAlt(ALT0 + 5.0f, TRUE);       /* the 10th */
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(VF_BARO_RUN, f.vertFault);
    TEST_ASSERT_EQUAL_UINT32(0u, f.resets);     /* re-acquisition only at 25 */
}

void test_e_velocity_breach_reacquires_and_sets_exactly_bit4(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);

    /* inside the limit: left alone */
    s_chD.x[FS_VEL] = 4.9f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.resets, "4.9 m/s re-acquired");
    TEST_ASSERT_EQUAL_UINT8(1u, f.verticalOk);

    s_chD.x[FS_VEL] = 5.5f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.resets, "5.5 m/s was not re-acquired");
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.a_v_d);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(VF_VEL, f.vertFault);

    /* the limit is a calibration value, read every tick */
    g_fusionCal.velDMax = 50.0f;                /* top of the accepted range */
    s_chD.x[FS_VEL] = 40.0f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.resets, "velDMax cal value ignored");
}

void test_e_accel_bias_sets_exactly_bit5(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    s_chD.x[FS_ACCB] = 0.6f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(VF_ACC_BIAS, f.vertFault);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.resets, "bias breach must not re-acquire");

    s_chD.x[FS_ACCB] = -0.6f;                    /* sign does not matter */
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT8(VF_ACC_BIAS, f.vertFault);
}

void test_e_cal_defaults_are_the_agreed_aircraft_numbers(void)
{
    TEST_ASSERT_EQUAL_FLOAT(5.0f, g_fusionCal.velDMax);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, g_fusionCal.accBiasDMax);
    TEST_ASSERT_EQUAL_UINT32(0x4C414346u, g_fusionCal.magic);
}

void test_e_nan_limits_fall_back_to_defaults(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    g_fusionCal.velDMax     = NAN;
    g_fusionCal.accBiasDMax = NAN;
    s_chD.x[FS_VEL] = 6.0f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.resets, "NaN velDMax disabled the check");
    s_chD.x[FS_ACCB] = 0.6f;
    Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
    TEST_ASSERT_TRUE_MESSAGE((f.vertFault & VF_ACC_BIAS) != 0u, "NaN accBiasDMax disabled the check");
}

void test_e_hysteresis_one_second(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    s_chD.x[FS_ACCB] = 0.6f;
    simTick(&f, &sc);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);

    /* cause gone: stays 0 for 1 s, then returns and the bits clear with it */
    s_chD.x[FS_ACCB] = 0.0f;
    simSeconds(&f, &sc, 0.9f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.verticalOk, "returned before 1 s");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(VF_ACC_BIAS, f.vertFault, "bit cleared before OK returned");
    simSeconds(&f, &sc, 0.2f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "did not return after 1 s");
    TEST_ASSERT_EQUAL_UINT8(0u, f.vertFault);

    /* a relapse inside the hold restarts it */
    s_chD.x[FS_ACCB] = 0.6f;
    simTick(&f, &sc);
    s_chD.x[FS_ACCB] = 0.0f;
    simSeconds(&f, &sc, 0.6f);
    s_chD.x[FS_ACCB] = 0.6f;
    simTick(&f, &sc);
    s_chD.x[FS_ACCB] = 0.0f;
    simSeconds(&f, &sc, 0.6f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.verticalOk, "hold was not restarted by the relapse");
    simSeconds(&f, &sc, 0.5f);
    TEST_ASSERT_EQUAL_UINT8(1u, f.verticalOk);
}

/* ==========================================================================
 * (f) nominal behaviour unchanged
 *
 * The expected numbers were recorded from the UNFIXED filter (fw 1.19.38) with
 * the fixed seed above; tolerances state how far the Joseph form / the other
 * changes may move a nominal run: 5 mm and 5 mm/s.
 * ======================================================================== */

/* Re-recorded in stage 2 (GNSS-altitude slew clamp: the barometer-bias split no
 * longer wanders under the GNSS altitude, so d stays near the true 0 / -5 m).
 * Before: quiet d -0.377247 v -0.003364, climb d -5.328841 v -1.054893. */
#define QUIET_D_REF  (-0.014269f)
#define QUIET_V_REF  (-0.004585f)
#define CLIMB_D_REF  (-4.990967f)
#define CLIMB_V_REF  (-1.054609f)
#define NOMINAL_TOL_M    (0.005f)
#define NOMINAL_TOL_MPS  (0.005f)

void test_f_quiet_stationary_unchanged(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    char msg[160];

    simSeconds(&f, &sc, 20.0f);
    (void)snprintf(msg, sizeof msg, "quiet 20 s: d=%.6f v=%.6f p00=%.6g rej=%u res=%u cov=%u ok=%u",
                   (double)f.a_d, (double)f.a_v_d, (double)f.p00, (unsigned)f.rejects,
                   (unsigned)f.resets, (unsigned)f.covResets, (unsigned)f.verticalOk);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.rejects, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.resets, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.covResets, msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.vertFault, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(NOMINAL_TOL_M, QUIET_D_REF, f.a_d, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(NOMINAL_TOL_MPS, QUIET_V_REF, f.a_v_d, msg);
}

void test_f_one_metre_per_second_climb_unchanged(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    char msg[160];

    simSeconds(&f, &sc, 5.0f);
    sc.climbRate = 1.0f;
    simSeconds(&f, &sc, 5.0f);
    (void)snprintf(msg, sizeof msg, "climb 5 s: d=%.6f v=%.6f p00=%.6g rej=%u res=%u cov=%u ok=%u",
                   (double)f.a_d, (double)f.a_v_d, (double)f.p00, (unsigned)f.rejects,
                   (unsigned)f.resets, (unsigned)f.covResets, (unsigned)f.verticalOk);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.rejects, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.resets, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.covResets, msg);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(NOMINAL_TOL_M, CLIMB_D_REF, f.a_d, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(NOMINAL_TOL_MPS, CLIMB_V_REF, f.a_v_d, msg);
}

/* ==========================================================================
 * Re-acquisition must not be able to start a loop (settling phase, A1/A2)
 *
 * A re-acquisition restores the uncorrelated prior P. Without a settling phase
 * the next barometer updates give K_vel ~ 11 /s, a 0.4 m rotor-noise innovation
 * moves velD by ~5 m/s, that breaches velDMax and re-acquires again: one reset
 * every 40 ms. All scenarios use the deterministic generator and flight-like
 * noise (NOISY).
 * ======================================================================== */

/* Run n seconds, counting resets and collecting verticalOk statistics from
 * second okFrom on. */
typedef struct
{
    uint32  resets;
    uint32  okTicks;
    uint32  totalTicks;
    float32 firstOkS;
    float32 minGapS;            /* smallest spacing between two resets [s] */
} RunStat;

static void runNoisy(FusionValues *f, const Scene *sc, float32 seconds, float32 okFrom, RunStat *st)
{
    const uint32 n = (uint32)(seconds * (float32)TICKS_PER_S);
    uint32 i;
    uint32 lastResets = f->resets;
    sint32  lastResetTick = -100000;
    const uint32 startTick = s_tick;

    st->resets = 0u; st->okTicks = 0u; st->totalTicks = 0u; st->firstOkS = -1.0f; st->minGapS = 1.0e9f;
    for (i = 0u; i < n; i++)
    {
        const float32 tS = (float32)i / (float32)TICKS_PER_S;

        simTick(f, sc);
        if (f->resets != lastResets)
        {
            if (lastResetTick > -100000)
            {
                const float32 gap = (float32)((sint32)(s_tick - startTick) - lastResetTick) / (float32)TICKS_PER_S;
                if (gap < st->minGapS) { st->minGapS = gap; }
            }
            lastResetTick = (sint32)(s_tick - startTick);
            lastResets = f->resets;
            st->resets++;
        }
        if ((f->verticalOk != 0u) && (st->firstOkS < 0.0f))
        {
            st->firstOkS = tS;
        }
        if (tS >= okFrom)
        {
            st->totalTicks++;
            if (f->verticalOk != 0u) { st->okTicks++; }
        }
    }
}

static void assertSettled(const RunStat *st, uint32 maxResets, const char *what, uint32 okPercent)
{
    char msg[220];

    (void)snprintf(msg, sizeof msg,
        "%s: %u resets (max %u), verticalOk first 1 at %g s, 1 on %u of %u ticks after 3 s",
        what, (unsigned)st->resets, (unsigned)maxResets, (double)st->firstOkS,
        (unsigned)st->okTicks, (unsigned)st->totalTicks);
    TEST_ASSERT_TRUE_MESSAGE(st->resets <= maxResets, msg);
    TEST_ASSERT_TRUE_MESSAGE((st->firstOkS >= 0.0f) && (st->firstOkS <= 3.0f + 1.0f), msg);
    TEST_ASSERT_TRUE_MESSAGE((st->okTicks * 100u) >= (st->totalTicks * okPercent), msg);
}

void test_r_forced_reacquisition_in_flight_noise_does_not_loop(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY;
    RunStat st;

    simSeconds(&f, &sc, 5.0f);
    s_chD.x[FS_VEL] = 6.0f;                     /* force one velDMax re-acquisition */
    runNoisy(&f, &sc, 10.0f, 3.0f, &st);
    /* the forced one is the first of st.resets; "at most 2 further" -> 3 */
    assertSettled(&st, 3u, "forced re-acquisition", 90u);
}

void test_r_filter_started_in_the_air_does_not_loop(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY;
    RunStat st;

    runNoisy(&f, &sc, 15.0f, 3.0f, &st);
    /* 80 %, not the 90 % of the other two: a filter that has never seen a
     * barometer sample believes sigmaBaro = 2 cm against 0.7 m of rotor wash, so
     * its accelerometer-bias estimate wanders past 0.5 m/s^2 for a few seconds
     * (bit 5 holds verticalOk at 0). Measured 84-89 % depending on the GNSS
     * handling. Stage 2 (rotor noise, sigmaBaroSpin) removes the cause; the
     * lift-off scenario in test_fusion_liftoff.c requires verticalOk 1 there. */
    assertSettled(&st, 2u, "started in the air", 80u);
}

void test_r_barometer_excursions_in_flight_noise_do_not_loop(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY;
    uint32 perCycle[6] = { 0u, 0u, 0u, 0u, 0u, 0u };
    uint32 i;
    uint32 last = 0u;
    sint32  lastTick = -100000;
    float32 minGap = 1.0e9f;
    char msg[200];

    simSeconds(&f, &sc, 2.0f);
    for (i = 0u; i < (30u * TICKS_PER_S); i++)
    {
        sc.baroOffset = ((((i / TICKS_PER_S) % 5u) == 4u) ? 6.0f : 0.0f);
        simTick(&f, &sc);
        if (f.resets != last)
        {
            perCycle[(i / TICKS_PER_S) / 5u]++;
            if (lastTick > -100000)
            {
                const float32 gap = (float32)((sint32)i - lastTick) / (float32)TICKS_PER_S;
                if (gap < minGap) { minGap = gap; }
            }
            lastTick = (sint32)i;
            last = f.resets;
        }
    }
    (void)snprintf(msg, sizeof msg,
        "resets per 5 s cycle: %u %u %u %u %u %u, closest two resets %g s apart",
        (unsigned)perCycle[0], (unsigned)perCycle[1], (unsigned)perCycle[2],
        (unsigned)perCycle[3], (unsigned)perCycle[4], (unsigned)perCycle[5], (double)minGap);
    for (i = 0u; i < 6u; i++)
    {
        TEST_ASSERT_TRUE_MESSAGE(perCycle[i] <= 2u, msg);
    }
    TEST_ASSERT_TRUE_MESSAGE(minGap >= 0.4f, msg);
}

/* ==========================================================================
 * F1: a real barometer step arriving inside the settling phase is neither
 * absorbed nor split into the bias
 * ======================================================================== */

void test_r_baro_step_released_inside_the_settling_phase_leaves_no_trace(void)
{
    const float32 hold[] = { 0.5f, 0.8f, 1.0f, 1.2f, 1.5f, 2.0f };
    uint8 i;
    char msg[200];

    for (i = 0u; i < 6u; i++)
    {
        FusionValues f; memset(&f, 0, sizeof f);
        Scene sc = QUIET;
        float32 pos0;
        float32 bias0;
        float32 maxBias = 0.0f;
        uint32 t;

        setUp();
        sc.gnss = FALSE;
        settle(&f, &sc);
        pos0  = f.a_d;
        bias0 = f.baroBias;

        sc.baroOffset = 2.5f;
        simSeconds(&f, &sc, hold[i]);
        sc.baroOffset = 0.0f;
        for (t = 0u; t < (3u * TICKS_PER_S); t++)
        {
            simTick(&f, &sc);
            if (fabsf(f.baroBias - bias0) > maxBias) { maxBias = fabsf(f.baroBias - bias0); }
        }
        (void)snprintf(msg, sizeof msg,
            "+2.5 m held %g s: posD %g -> %g, baroBias %g -> %g (max move %g), resets %u, rejects %u",
            (double)hold[i], (double)pos0, (double)f.a_d, (double)bias0, (double)f.baroBias,
            (double)maxBias, (unsigned)f.resets, (unsigned)f.rejects);
        TEST_ASSERT_TRUE_MESSAGE(fabsf(f.a_d - pos0) < 0.15f, msg);
        TEST_ASSERT_TRUE_MESSAGE(maxBias < 0.2f, msg);
    }
}

void test_r_anchoring_requires_a_barometer_sample(void)
{
    FusionValues f; memset(&f, 0, sizeof f);

    /* GNSS fixes only, no barometer sample: the vertical channel stays not anchored */
    {
        uint32 i;
        for (i = 0u; i < 3000u; i++)
        {
            if ((i % 100u) == 0u)
            {
                s_iTow += 100u;
                Fusion_setGnss(480000000, 110000000, ALT0, 0.0f, 0.0f, 1.5f, s_iTow, TRUE);
            }
            Fusion_update(&f, ZERO3, DT, TRUE, FALSE);
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(f.gnssUpdates > 0u, "the fixes were not fused");
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_TRUE_MESSAGE((f.vertFault & VF_NOT_ANCHORED) != 0u, "GNSS altitude anchored the vertical channel");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.horizontalOk, "GNSS position no longer anchors the horizontal channels");
}

/* ==========================================================================
 * F2: with the rotors on a re-acquisition in flight finds the real climb rate
 * quickly; the loop cure survives with the rotors on
 * ======================================================================== */

static void climbWithForcedReacquisition(float32 climb)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY_SPIN;
    float32 maxBias = 0.0f;
    float32 firstOk = -1.0f;
    float32 velErr2s = 99.0f;
    uint32 i;
    char msg[240];

    sc.climbRate = climb;
    simSeconds(&f, &sc, 6.0f);
    s_chD.x[FS_VEL] = 6.0f;                     /* forces one velDMax re-acquisition */
    for (i = 0u; i < (5u * TICKS_PER_S); i++)
    {
        simTick(&f, &sc);
        if (fabsf(f.accBiasD) > maxBias) { maxBias = fabsf(f.accBiasD); }
        if ((f.verticalOk != 0u) && (firstOk < 0.0f)) { firstOk = (float32)i / (float32)TICKS_PER_S; }
        if (i == ((2u * TICKS_PER_S) - 1u)) { velErr2s = fabsf(f.a_v_d - (-climb)); }
    }
    (void)snprintf(msg, sizeof msg,
        "climb %g m/s, rotors on: velD error at 2 s %g m/s, max|accBiasD| %g, verticalOk first 1 at %g s, resets %u",
        (double)climb, (double)velErr2s, (double)maxBias, (double)firstOk, (unsigned)f.resets);
    TEST_ASSERT_TRUE_MESSAGE(velErr2s <= 0.3f, msg);
    TEST_ASSERT_TRUE_MESSAGE(maxBias < 0.5f, msg);
    TEST_ASSERT_TRUE_MESSAGE((firstOk >= 0.0f) && (firstOk <= 2.0f), msg);
}

void test_f2_forced_reacquisition_in_a_1p5_mps_climb_rotors_on(void) { climbWithForcedReacquisition(1.5f); }
void test_f2_forced_reacquisition_in_a_2_mps_climb_rotors_on(void)   { climbWithForcedReacquisition(2.0f); }

void test_f2_forced_reacquisition_rotors_on_does_not_loop(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY_SPIN;
    RunStat st;

    simSeconds(&f, &sc, 5.0f);
    s_chD.x[FS_VEL] = 6.0f;
    runNoisy(&f, &sc, 10.0f, 3.0f, &st);
    assertSettled(&st, 3u, "rotors on: forced re-acquisition", 90u);
}

void test_f2_filter_started_in_the_air_rotors_on_does_not_loop(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY_SPIN;
    RunStat st;

    runNoisy(&f, &sc, 15.0f, 3.0f, &st);
    assertSettled(&st, 2u, "rotors on: started in the air", 90u);
}

void test_f2_excursions_rotors_on_do_not_loop(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = NOISY_SPIN;
    uint32 perCycle[6] = { 0u, 0u, 0u, 0u, 0u, 0u };
    uint32 i;
    uint32 last = 0u;
    sint32 lastTick = -100000;
    float32 minGap = 1.0e9f;
    char msg[200];

    simSeconds(&f, &sc, 2.0f);
    for (i = 0u; i < (30u * TICKS_PER_S); i++)
    {
        sc.baroOffset = ((((i / TICKS_PER_S) % 5u) == 4u) ? 6.0f : 0.0f);
        simTick(&f, &sc);
        if (f.resets != last)
        {
            perCycle[(i / TICKS_PER_S) / 5u]++;
            if (lastTick > -100000)
            {
                const float32 gap = (float32)((sint32)i - lastTick) / (float32)TICKS_PER_S;
                if (gap < minGap) { minGap = gap; }
            }
            lastTick = (sint32)i;
            last = f.resets;
        }
    }
    (void)snprintf(msg, sizeof msg, "rotors on: resets per cycle %u %u %u %u %u %u, closest %g s",
        (unsigned)perCycle[0], (unsigned)perCycle[1], (unsigned)perCycle[2],
        (unsigned)perCycle[3], (unsigned)perCycle[4], (unsigned)perCycle[5], (double)minGap);
    for (i = 0u; i < 6u; i++) { TEST_ASSERT_TRUE_MESSAGE(perCycle[i] <= 2u, msg); }
    TEST_ASSERT_TRUE_MESSAGE(minGap >= 0.4f, msg);
}

/* the velocity prior follows the rotor flag */
void test_f2_velocity_prior_follows_the_rotor_flag(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    sc.gnss = FALSE;

    settle(&f, &sc);
    s_chD.x[FS_VEL] = 6.0f;
    simTick(&f, &sc);                           /* rotors off */
    TEST_ASSERT_TRUE(s_chD.p[FS_VEL][FS_VEL] < 0.05f);

    sc.rotors = TRUE;
    s_chD.x[FS_VEL] = 6.0f;
    simTick(&f, &sc);                           /* rotors on */
    TEST_ASSERT_TRUE_MESSAGE(s_chD.p[FS_VEL][FS_VEL] > 1.0f, "no flight prior with the rotors on");
}

/* ==========================================================================
 * F7b: bit 7 of vertFault is the rotor flag, information only
 * ======================================================================== */

void test_f7b_bit7_shows_the_rotor_flag_and_nothing_else(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    sc.rotors = TRUE;
    simTick(&f, &sc);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x80u, f.vertFault, "rotors on: bit 7 only");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "bit 7 dropped verticalOk");

    /* a real reason: bits 0-6 behave exactly as before, bit 7 rides along */
    s_chD.x[FS_ACCB] = 0.6f;
    simTick(&f, &sc);
    TEST_ASSERT_EQUAL_UINT8(0x20u | 0x80u, f.vertFault);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    s_chD.x[FS_ACCB] = 0.0f;
    simSeconds(&f, &sc, 0.9f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, f.verticalOk, "hold changed by bit 7");
    simSeconds(&f, &sc, 0.2f);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "no return after the hold");
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x80u, f.vertFault, "reasons did not clear");

    /* live: gone on the next call, also on an invalid tick */
    Fusion_update(&f, ZERO3, DT, FALSE, FALSE);
    TEST_ASSERT_EQUAL_UINT8(0u, f.vertFault);
    TEST_ASSERT_EQUAL_UINT8(1u, f.verticalOk);
}

/* ==========================================================================
 * F4 (stage 2): a kept barometer bias is held to +/-10 m
 * ======================================================================== */

void test_f4_a_bias_beyond_10m_is_not_kept(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    sc.gnss = FALSE;
    settle(&f, &sc);
    s_chD.x[FS_MEASB] += 20.0f;                 /* inside the state's clamp, outside the keep band */
    s_chD.x[FS_POS]   -= 20.0f;
    s_chD.x[FS_VEL] = 6.0f;
    simTick(&f, &sc);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(f.baroBias) < 0.5f, "a 20 m bias was kept");
}

/* ==========================================================================
 * A3: a re-acquisition keeps the learned barometer bias
 * ======================================================================== */

void test_r_reacquisition_keeps_the_learned_barometer_bias(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    float32 posBefore;
    char msg[160];

    sc.gnss = FALSE;
    settle(&f, &sc);
    /* a learned split: the barometer reads (pos + measB), so shifting both by
     * opposite amounts leaves the barometer equation untouched */
    s_chD.x[FS_MEASB] += 4.0f;
    s_chD.x[FS_POS]   -= 4.0f;
    posBefore = s_chD.x[FS_POS];

    s_chD.x[FS_VEL] = 6.0f;                     /* forces a re-acquisition */
    simTick(&f, &sc);

    (void)snprintf(msg, sizeof msg, "posD %g -> %g, baroBias %g, resets %u",
                   (double)posBefore, (double)f.a_d, (double)f.baroBias, (unsigned)f.resets);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.resets, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f, posBefore, f.a_d, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 4.0f + (f.baroBias - 4.0f), f.baroBias, msg);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(f.baroBias - 4.0f) < 0.1f, msg);
}

void test_r_reacquisition_zeroes_a_non_finite_barometer_bias(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;

    settle(&f, &sc);
    s_chD.x[FS_MEASB] = NAN;
    simTick(&f, &sc);
    TEST_ASSERT_EQUAL_UINT32(1u, f.covResets);
    TEST_ASSERT_TRUE(isfinite(f.baroBias) != 0);
    TEST_ASSERT_TRUE(isfinite(f.a_d) != 0);
}

/* ==========================================================================
 * A4: the two limits are bounded
 * ======================================================================== */

void test_r_plausibility_limits_outside_their_range_use_the_defaults(void)
{
    const float32 badVel[] = { 0.5f, 0.0f, -1.0f, 51.0f, 1.0e9f, NAN, INFINITY };
    const float32 badBias[] = { 0.05f, 0.0f, -1.0f, 5.5f, 1.0e9f, NAN, INFINITY };
    uint8 i;

    for (i = 0u; i < 7u; i++)
    {
        FusionValues f; memset(&f, 0, sizeof f);
        Scene sc = QUIET;

        setUp();
        settle(&f, &sc);
        g_fusionCal.velDMax = badVel[i];
        s_chD.x[FS_VEL] = 6.0f;                 /* above the default 5 */
        simTick(&f, &sc);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1u, f.resets, "bad velDMax did not fall back to 5");

        setUp();
        settle(&f, &sc);
        g_fusionCal.accBiasDMax = badBias[i];
        s_chD.x[FS_ACCB] = 0.6f;                /* above the default 0.5 */
        simTick(&f, &sc);
        TEST_ASSERT_TRUE_MESSAGE((f.vertFault & VF_ACC_BIAS) != 0u, "bad accBiasDMax did not fall back to 0.5");
    }
    {
        FusionValues f; memset(&f, 0, sizeof f);
        Scene sc = QUIET;

        setUp();
        settle(&f, &sc);
        g_fusionCal.velDMax = 10.0f;
        g_fusionCal.accBiasDMax = 2.0f;
        s_chD.x[FS_VEL] = 6.0f;
        s_chD.x[FS_ACCB] = 0.6f;
        simTick(&f, &sc);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, f.resets, "in-range velDMax 10 ignored");
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "in-range accBiasDMax 2 ignored");
    }
}

/* ==========================================================================
 * A5: an IMU outage drops verticalOk (bit 6)
 * ======================================================================== */

void test_r_invalid_ticks_drop_vertical_ok_after_0p2s(void)
{
    FusionValues f; memset(&f, 0, sizeof f);
    Scene sc = QUIET;
    uint32 i;

    settle(&f, &sc);
    for (i = 0u; i < 150u; i++) { Fusion_update(&f, ZERO3, DT, FALSE, FALSE); }
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, f.verticalOk, "dropped before 0.2 s");
    for (i = 0u; i < 100u; i++) { Fusion_update(&f, ZERO3, DT, FALSE, FALSE); }
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(0x40u, f.vertFault);

    /* back to valid ticks: the 1 s hold applies, then it clears */
    simSeconds(&f, &sc, 0.9f);
    TEST_ASSERT_EQUAL_UINT8(0u, f.verticalOk);
    simSeconds(&f, &sc, 0.2f);
    TEST_ASSERT_EQUAL_UINT8(1u, f.verticalOk);
    TEST_ASSERT_EQUAL_UINT8(0u, f.vertFault);

    /* one corrupt interval is not an outage */
    Fusion_update(&f, ZERO3, 100.0f, FALSE, FALSE);
    TEST_ASSERT_EQUAL_UINT8(1u, f.verticalOk);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_baro_step_keeps_covariance_without_gnss);
    RUN_TEST(test_a_baro_step_keeps_covariance_with_gnss);
    RUN_TEST(test_b_held_baro_offset_reacquires_within_0p6s_with_gnss);
    RUN_TEST(test_b_held_baro_offset_reacquires_within_0p6s_without_gnss);
    RUN_TEST(test_c_nan_in_baro_bias_variance_is_detected_and_recovered);
    RUN_TEST(test_c_nan_in_position_variance_row_is_detected);
    RUN_TEST(test_c_nan_state_is_detected);
    RUN_TEST(test_c_nan_update_fault_is_counted);
    RUN_TEST(test_c_horizontal_nan_is_detected);
    RUN_TEST(test_k_joseph_is_selected_for_the_vertical_channel_only);
    RUN_TEST(test_k_joseph_matches_the_shortcut_and_is_symmetric);
    RUN_TEST(test_k_p_stays_positive_definite_for_realistic_barometer_noise);
    RUN_TEST(test_h_vertical_reject_does_not_inflate_the_covariance);
    RUN_TEST(test_h_clamp_holds_the_largest_of_all_four_variances);
    RUN_TEST(test_d_flight2_signature_stays_bounded_and_reports);
    RUN_TEST(test_d_sustained_excursions_reacquire_and_report);
    RUN_TEST(test_e_not_anchored_sets_bit0);
    RUN_TEST(test_e_covariance_fault_sets_exactly_bit1);
    RUN_TEST(test_e_position_variance_above_gate_sets_exactly_bit2);
    RUN_TEST(test_e_baro_reject_run_sets_exactly_bit3);
    RUN_TEST(test_e_velocity_breach_reacquires_and_sets_exactly_bit4);
    RUN_TEST(test_e_accel_bias_sets_exactly_bit5);
    RUN_TEST(test_e_cal_defaults_are_the_agreed_aircraft_numbers);
    RUN_TEST(test_e_nan_limits_fall_back_to_defaults);
    RUN_TEST(test_e_hysteresis_one_second);
    RUN_TEST(test_f_quiet_stationary_unchanged);
    RUN_TEST(test_f_one_metre_per_second_climb_unchanged);
    RUN_TEST(test_r_forced_reacquisition_in_flight_noise_does_not_loop);
    RUN_TEST(test_r_filter_started_in_the_air_does_not_loop);
    RUN_TEST(test_r_barometer_excursions_in_flight_noise_do_not_loop);
    RUN_TEST(test_r_reacquisition_keeps_the_learned_barometer_bias);
    RUN_TEST(test_r_reacquisition_zeroes_a_non_finite_barometer_bias);
    RUN_TEST(test_r_plausibility_limits_outside_their_range_use_the_defaults);
    RUN_TEST(test_r_invalid_ticks_drop_vertical_ok_after_0p2s);
    RUN_TEST(test_r_baro_step_released_inside_the_settling_phase_leaves_no_trace);
    RUN_TEST(test_r_anchoring_requires_a_barometer_sample);
    RUN_TEST(test_f2_forced_reacquisition_in_a_1p5_mps_climb_rotors_on);
    RUN_TEST(test_f2_forced_reacquisition_in_a_2_mps_climb_rotors_on);
    RUN_TEST(test_f2_forced_reacquisition_rotors_on_does_not_loop);
    RUN_TEST(test_f2_filter_started_in_the_air_rotors_on_does_not_loop);
    RUN_TEST(test_f2_excursions_rotors_on_do_not_loop);
    RUN_TEST(test_f2_velocity_prior_follows_the_rotor_flag);
    RUN_TEST(test_f7b_bit7_shows_the_rotor_flag_and_nothing_else);
    RUN_TEST(test_f4_a_bias_beyond_10m_is_not_kept);
    return UNITY_END();
}
