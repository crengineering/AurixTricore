#include "unity.h"
#include "fakes/Ifx_Types.h"

/* Housekeeping: the 10 ms measurement publish and the 100 ms diagnostics.
 *
 * Housekeeping_10ms fetches the nav snapshot (NavState_get) and writes IMU and
 * estimate into the XCP blocks; Housekeeping_100ms reports the IMU to the
 * peripheral diagnostics from the snapshot the 10 ms task fetched last. What
 * must hold:
 *   - every 10 ms call publishes, with the latest good snapshot;
 *   - a torn read keeps the previous snapshot (never a half-new one);
 *   - before the first publish the IMU is reported absent;
 *   - the liveness handed to the diagnostics is the DELTA over one 100 ms
 *     window, whatever number of 10 ms fetches lay in between.
 *
 * gpio.h pulls GTM headers that have no host fake. Housekeeping.c uses two
 * functions and two enumerators from it, declared here instead; the include
 * guard keeps the real header out. Everything Housekeeping.c calls is a stub
 * in this file. */
#define GPIO_H
typedef enum { GPIO_P_00_0 = 0 } gpio_P_00_t;
typedef enum { GPIO_STATE_OFF = 0, GPIO_STATE_ON = 1 } gpio_state_t;
void gpio_write(gpio_P_00_t pin_id, gpio_state_t state);
void gpio_calApply(void);

#include "../src/bsw/Housekeeping.c"

/* ---- stubs ------------------------------------------------------------- */
static NavState_t s_nav;            /* what NavState_get hands out            */
static boolean    s_navOk;          /* FALSE = torn read / nothing published  */

static uint32  s_imuCalls, s_fusionCalls, s_diagCalls, s_reportCalls;
static boolean s_imuPresent, s_fusionPresent, s_reportReadOk, s_reportPlausible;
static float32 s_imuAccX, s_fusionRoll, s_fusionDt, s_reportLiveness;
static uint32  s_gpioOn;

boolean NavState_get(NavState_t *out)
{
    if (s_navOk != FALSE)
    {
        *out = s_nav;
    }
    else
    {
        /* the real one may scribble into *out on a torn attempt */
        out->imuAcc[0]     = -999.0f;
        out->ahrs.rollRad  = -999.0f;
        out->imuPresent    = 77u;
        out->imuLiveness   = -999.0f;
    }
    return s_navOk;
}

void measurementsSetImu(boolean present, const float32 acc[3], const float32 gyro[3],
                        float32 temperatureC)
{
    (void)gyro;
    (void)temperatureC;
    s_imuCalls++;
    s_imuPresent = present;
    s_imuAccX    = acc[0];
}

void measurementsSetFusion(const FusionValues *fusion, const Ahrs_Values *ahrs,
                           boolean present, float32 elapsed)
{
    (void)fusion;
    s_fusionCalls++;
    s_fusionPresent = present;
    s_fusionRoll    = ahrs->rollRad;
    s_fusionDt      = elapsed;
}

void measurementsUpdate(void) { }
void measurementsSetSystemLoad(void) { }
boolean diagnosticsUpdate(void) { s_diagCalls++; return TRUE; }
void gpio_write(gpio_P_00_t pin_id, gpio_state_t state)
{
    (void)pin_id;
    s_gpioOn = (state == GPIO_STATE_ON) ? 1u : 0u;
}
void gpio_calApply(void) { }

boolean Icm42688_plausible(const Icm42688_Sample *sample, float32 *liveness)
{
    *liveness = 123.0f;                    /* must NOT be what reaches the diagnostics */
    return (sample->acc[2] > 0.5f) ? TRUE : FALSE;
}

void PeriphDiag_report(PeriphDiag_Id id, boolean readOk, boolean plausible, float32 liveness)
{
    TEST_ASSERT_EQUAL_INT(PERIPH_DIAG_IMU, id);
    s_reportCalls++;
    s_reportReadOk    = readOk;
    s_reportPlausible = plausible;
    s_reportLiveness  = liveness;
}

/* ---- helpers ----------------------------------------------------------- */
static void publish(float32 accX, float32 roll, float32 liveness)
{
    s_nav.imuPresent   = 1u;
    s_nav.imuAcc[0]    = accX;
    s_nav.imuAcc[1]    = 0.0f;
    s_nav.imuAcc[2]    = 1.0f;
    s_nav.ahrs.rollRad = roll;
    s_nav.dtS          = 0.000986f;
    s_nav.imuLiveness  = liveness;
    s_navOk            = TRUE;
}

void setUp(void)
{
    NavState_t zero = { 0 };

    s_nav   = zero;
    s_navOk = FALSE;
    s_imuCalls = 0u; s_fusionCalls = 0u; s_diagCalls = 0u; s_reportCalls = 0u;
    s_imuPresent = TRUE; s_fusionPresent = TRUE;
    s_reportReadOk = TRUE; s_reportPlausible = TRUE;
    s_imuAccX = 0.0f; s_fusionRoll = 0.0f; s_fusionDt = 0.0f; s_reportLiveness = -1.0f;
    s_gpioOn = 0u;
    Housekeeping_init();
}

void tearDown(void) { }

/* ---- tests ------------------------------------------------------------- */
void test_before_first_publish_imu_is_absent_and_values_are_zero(void)
{
    Housekeeping_10ms();
    TEST_ASSERT_EQUAL_UINT32(1u, s_imuCalls);
    TEST_ASSERT_EQUAL_UINT32(1u, s_fusionCalls);
    TEST_ASSERT_FALSE(s_imuPresent);
    TEST_ASSERT_FALSE(s_fusionPresent);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s_imuAccX);       /* not the -999 scribble */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s_fusionRoll);

    Housekeeping_100ms();
    TEST_ASSERT_EQUAL_UINT32(1u, s_reportCalls);
    TEST_ASSERT_FALSE(s_reportReadOk);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s_reportLiveness);
}

void test_every_10ms_call_publishes_the_latest_snapshot(void)
{
    uint32 i;

    for (i = 1u; i <= 10u; i++)
    {
        publish((float32)i, 0.01f * (float32)i, (float32)i);
        Housekeeping_10ms();
        TEST_ASSERT_EQUAL_UINT32(i, s_imuCalls);
        TEST_ASSERT_EQUAL_UINT32(i, s_fusionCalls);
        TEST_ASSERT_TRUE(s_imuPresent);
        TEST_ASSERT_TRUE(s_fusionPresent);
        TEST_ASSERT_EQUAL_FLOAT((float32)i, s_imuAccX);
        TEST_ASSERT_EQUAL_FLOAT(0.01f * (float32)i, s_fusionRoll);
        TEST_ASSERT_EQUAL_FLOAT(0.000986f, s_fusionDt);
    }
    /* the 10 ms task does none of the 100 ms work */
    TEST_ASSERT_EQUAL_UINT32(0u, s_reportCalls);
    TEST_ASSERT_EQUAL_UINT32(0u, s_diagCalls);
}

void test_torn_read_keeps_the_previous_snapshot(void)
{
    publish(3.0f, 0.3f, 5.0f);
    Housekeeping_10ms();

    s_navOk = FALSE;                        /* torn */
    Housekeeping_10ms();
    TEST_ASSERT_EQUAL_UINT32(2u, s_imuCalls);
    TEST_ASSERT_TRUE(s_imuPresent);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, s_imuAccX);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, s_fusionRoll);

    Housekeeping_100ms();                   /* diagnostics see the kept snapshot too */
    TEST_ASSERT_TRUE(s_reportReadOk);
    TEST_ASSERT_TRUE(s_reportPlausible);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, s_reportLiveness);
}

void test_liveness_is_the_delta_over_one_100ms_window(void)
{
    uint32 i;

    /* window 1: accumulator runs 1..10 */
    for (i = 1u; i <= 10u; i++)
    {
        publish(1.0f, 0.0f, (float32)i);
        Housekeeping_10ms();
    }
    Housekeeping_100ms();
    TEST_ASSERT_EQUAL_UINT32(1u, s_reportCalls);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, s_reportLiveness);

    /* window 2: 10 -> 17, with a torn read in the middle */
    for (i = 11u; i <= 17u; i++)
    {
        publish(1.0f, 0.0f, (float32)i);
        if (i == 14u)
        {
            s_navOk = FALSE;
        }
        Housekeeping_10ms();
    }
    Housekeeping_100ms();
    TEST_ASSERT_EQUAL_UINT32(2u, s_reportCalls);
    TEST_ASSERT_EQUAL_FLOAT(7.0f, s_reportLiveness);

    /* window 3: sensor stuck, accumulator does not move -> delta 0 */
    for (i = 0u; i < 10u; i++)
    {
        publish(1.0f, 0.0f, 17.0f);
        Housekeeping_10ms();
    }
    Housekeeping_100ms();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s_reportLiveness);
    TEST_ASSERT_EQUAL_UINT32(3u, s_diagCalls);
    TEST_ASSERT_EQUAL_UINT32(1u, s_gpioOn);
}

void test_100ms_without_a_10ms_call_in_between_reports_delta_zero(void)
{
    publish(1.0f, 0.0f, 4.0f);
    Housekeeping_10ms();
    Housekeeping_100ms();
    TEST_ASSERT_EQUAL_FLOAT(4.0f, s_reportLiveness);

    publish(1.0f, 0.0f, 9.0f);              /* published, but not fetched yet */
    Housekeeping_100ms();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s_reportLiveness);
}

void test_implausible_sample_reaches_the_diagnostics(void)
{
    publish(1.0f, 0.0f, 1.0f);
    s_nav.imuAcc[2] = 0.0f;                 /* stub: plausible only above 0.5 */
    Housekeeping_10ms();
    Housekeeping_100ms();
    TEST_ASSERT_TRUE(s_reportReadOk);
    TEST_ASSERT_FALSE(s_reportPlausible);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_before_first_publish_imu_is_absent_and_values_are_zero);
    RUN_TEST(test_every_10ms_call_publishes_the_latest_snapshot);
    RUN_TEST(test_torn_read_keeps_the_previous_snapshot);
    RUN_TEST(test_liveness_is_the_delta_over_one_100ms_window);
    RUN_TEST(test_100ms_without_a_10ms_call_in_between_reports_delta_zero);
    RUN_TEST(test_implausible_sample_reaches_the_diagnostics);
    return UNITY_END();
}
