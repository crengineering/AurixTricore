#include "Measurements.h"
#include "Diagnostics.h"
#include "Nvm.h"
#include "Version.h"
#include "CoreStats.h"
#include "EthStats.h"
#include "Dts/Dts/IfxDts_Dts.h"
#include "Pms/Std/IfxPmsEvr.h"
#include "IfxScuWdt.h"
#include "Ifx_Lwip.h"
#include <math.h>
#include "motor.h"


/* The full-scale voltages of the 8-bit PMS monitor ADCs live in the
 * XCP-calibratable block (g_xcpCal.fsVdd/fsVddp3/fsVext); defaults were
 * derived empirically on 2026-07-02 with the rails at nominal. */

#define MEAS_RAD_TO_DEG   (57.29578f)

/* Fixed address (docs/MEMORY_PLACEMENT.md T4) so XCP clients can read without
 * the map file: 0x70030000, high in CPU0 DSPR0 (240 KB), clear of
 * linker-placed data -- the linker errors out on any overlap. Off __at()
 * onto `#pragma section farbss "xcp_data"`, an absolute group in
 * Lcf_Tasking_Tricore_Tc.lsl at the unchanged LCF_XCP_DATA_START literal --
 * `#pragma section` needs no per-object TU the way __at() did, so this file's
 * own logic (measurementsInit() etc., below) is no longer invisible to
 * cppcheck's misra addon either. Guarded by `#if defined(__TASKING__)` --
 * see SharedRam.c for why: GCC only warns about an unrecognised pragma under
 * plain -Wall, but CI's unit_tests.yml adds -Werror, promoting it to a
 * build failure. */
#if defined(__TASKING__)
#pragma section farbss "xcp_data"
#endif
volatile Xcp_Data g_xcpData;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

/* The navigation state lives in its own block at the next free 256-byte slot,
 * because Xcp_Data has 4 bytes left before Xcp_Cal and this needs 180. Putting
 * it here rather than growing Xcp_Data means no existing address moves.
 * g_xcpFusion returns here from its own TU, XcpFusionPlace.c (deleted, T4) --
 * that split existed only because a second `__at()` in this file tripped
 * misra-c2012-8.2/8.5; `#pragma section` has no such restriction. */
#if defined(__TASKING__)
#pragma section farbss "xcp_fusion"
#endif
volatile Xcp_Fusion g_xcpFusion;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

/* ESC telemetry block, next free slot (0x70030700) -- see Measurements.h. */
#if defined(__TASKING__)
#pragma section farbss "xcp_esc"
#endif
volatile Xcp_Esc g_xcpEsc;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

void measurementsInit(void)
{
    IfxDts_Dts_Config dtsConfig;

    IfxDts_Dts_initModuleConfig(&dtsConfig);    /* defaults, no DTS interrupt */
    IfxDts_Dts_initModule(&dtsConfig);

    /* enable the core-domain die temperature sensor (safety-ENDINIT protected) */
    {
        uint16 pw = IfxScuWdt_getSafetyWatchdogPassword();
        IfxScuWdt_clearSafetyEndinit(pw);
        SCU_DTSCLIM.B.EN = 1u;
        IfxScuWdt_setSafetyEndinit(pw);
    }

    g_xcpData.magic     = XCP_DATA_MAGIC;
    g_xcpData.verMajor  = SW_VERSION_MAJOR;
    g_xcpData.verMinor  = SW_VERSION_MINOR;
    g_xcpData.verStep   = SW_VERSION_STEP;
    g_xcpData.reserved  = 0u;
    g_xcpData.tickMs    = 0u;
    g_xcpData.dieTempC  = 0.0f;
    g_xcpData.dtscTempC = 0.0f;
    g_xcpData.vddCore   = 0.0f;
    g_xcpData.vddp3     = 0.0f;
    g_xcpData.vext      = 0.0f;
    g_xcpData.rawVdd      = 0u;
    g_xcpData.rawVddp3    = 0u;
    g_xcpData.rawVext     = 0u;
    g_xcpData.baroPresent = 0u;
    g_xcpData.diagStatus  = 0u;
    g_xcpData.baroPressPa = 0.0f;
    g_xcpData.baroTempC   = 0.0f;
    g_xcpData.baroAltM    = 0.0f;
    g_xcpData.imuPresent  = 0u;
    g_xcpData.imuReserved[0] = 0u;
    g_xcpData.imuReserved[1] = 0u;
    g_xcpData.imuReserved[2] = 0u;
    g_xcpData.accelX      = 0.0f;
    g_xcpData.accelY      = 0.0f;
    g_xcpData.accelZ      = 0.0f;
    g_xcpData.gyroX       = 0.0f;
    g_xcpData.gyroY       = 0.0f;
    g_xcpData.gyroZ       = 0.0f;
    g_xcpData.imuTempC    = 0.0f;
    g_xcpData.gnssrxBytes   = 0u;
    g_xcpData.gnsssentences = 0u;
    g_xcpData.gnsserrors    = 0u;
    g_xcpData.gnssfixType   = 0u;
    g_xcpData.gnssnumSats   = 0u;

    {
        uint8 i;
        for (i = 0u; i < CORESTATS_NUM_CORES; i++)
        {
            g_xcpData.coreExecUs[i]   = 0u;
            g_xcpData.coreLoadPmil[i] = 0u;
            g_xcpData.coreAlive[i]    = 0u;
        }
        g_xcpData.ethBytesPerSec = 0u;
        g_xcpData.ethUtilPmil    = 0u;
        g_xcpData.ethLinkMbits   = 0u;
        g_xcpData.ethTxDrops     = 0u;
    }
}

void measurementsSetSystemLoad(void)
{
    uint8 i;

    for (i = 0u; i < CORESTATS_NUM_CORES; i++)
    {
        /* coreLoadPmil/coreAlive stay uint16 in Xcp_Data -- this block is
         * plain CPU0 DSPR, not the LMU, so the T9 no-sub-word rule (32-bit
         * fields only in CoreStats_t, SharedRam.h) does not apply here, and
         * widening the XCP-visible copies would cost 24 bytes this block
         * cannot spare (docs/REFACTORING_PLAN.md §2.4, T9 acceptance) for no
         * benefit: loadPmil never exceeds 1000 and aliveCounter already
         * wrapped at 65536 before this change. Explicit casts, not implicit
         * narrowing (MISRA 10.3/10.8). */
        g_xcpData.coreExecUs[i]   = g_coreStats[i].execUs;
        g_xcpData.coreLoadPmil[i] = (uint16)g_coreStats[i].loadPmil;
        g_xcpData.coreAlive[i]    = (uint16)g_coreStats[i].aliveCounter;
    }

    EthStats_update();
    g_xcpData.ethBytesPerSec = EthStats_getBytesPerSec();
    g_xcpData.ethUtilPmil    = EthStats_getUtilPmil();
    g_xcpData.ethLinkMbits   = EthStats_getLinkMbits();
    g_xcpData.ethTxDrops     = EthStats_getTxDrops();
}

void measurementsSetBaro(boolean present, float32 pressurePa, float32 temperatureC, float32 altM)
{
    if (present != FALSE)
    {

        g_xcpData.baroPresent = 1u;
        g_xcpData.baroPressPa = pressurePa;
        g_xcpData.baroTempC   = temperatureC;
        g_xcpData.baroAltM    = altM;
    }
    else
    {
        g_xcpData.baroPresent = 0u;
        g_xcpData.baroPressPa = 0.0f;
        g_xcpData.baroTempC   = 0.0f;
        g_xcpData.baroAltM    = 0.0f;
    }
}

void measurementsSetMag(boolean present, const float32 mag[3], float32 headingDeg)
{
    if (present != FALSE)
    {
        g_xcpData.magPresent = 1u;
        g_xcpData.magX       = mag[0];
        g_xcpData.magY       = mag[1];
        g_xcpData.magZ       = mag[2];
        /* |B| is computed here rather than in the driver so that every
         * consumer — diagnostics, GUI, later the fusion — uses one definition.
         * It is the orientation-independent check that validates scaling. */
        g_xcpData.magFieldG  = sqrtf((mag[0] * mag[0]) + (mag[1] * mag[1])
                                     + (mag[2] * mag[2]));
        g_xcpData.magHeadingDeg = headingDeg;
    }
    else
    {
        g_xcpData.magPresent    = 0u;
        g_xcpData.magX          = 0.0f;
        g_xcpData.magY          = 0.0f;
        g_xcpData.magZ          = 0.0f;
        g_xcpData.magFieldG     = 0.0f;
        g_xcpData.magHeadingDeg = 0.0f;
    }
}

void measurementsSetImu(boolean present, const float32 acc[3], const float32 gyro[3],
                        float32 temperatureC)
{
    if (present != FALSE)
    {
        g_xcpData.imuPresent = 1u;
        g_xcpData.accelX     = acc[0];
        g_xcpData.accelY     = acc[1];
        g_xcpData.accelZ     = acc[2];
        g_xcpData.gyroX      = gyro[0];
        g_xcpData.gyroY      = gyro[1];
        g_xcpData.gyroZ      = gyro[2];
        g_xcpData.imuTempC   = temperatureC;
    }
    else
    {
        g_xcpData.imuPresent = 0u;
        g_xcpData.accelX     = 0.0f;
        g_xcpData.accelY     = 0.0f;
        g_xcpData.accelZ     = 0.0f;
        g_xcpData.gyroX      = 0.0f;
        g_xcpData.gyroY      = 0.0f;
        g_xcpData.gyroZ      = 0.0f;
        g_xcpData.imuTempC   = 0.0f;
    }
}

void measurementsSetEsc(const Dshot_TelemetryStatus tlm[DSHOT_MEND], uint32 crcFail)
{
    uint8 m;

    g_xcpEsc.tickMs  = g_xcpData.tickMs;
    g_xcpEsc.crcFail = crcFail;
    for (m = 0u; m < (uint8)DSHOT_MEND; m++)
    {
        g_xcpEsc.tempC[m]     = (sint32)tlm[m].packet.temperature;
        g_xcpEsc.tlmCount[m]  = tlm[m].count;
        g_xcpEsc.tlmMissed[m] = tlm[m].missed;
        g_xcpEsc.eRpm100[m]   = tlm[m].packet.eRPM;
        g_xcpEsc.voltageCv[m] = tlm[m].packet.voltage;
        g_xcpEsc.currentCa[m] = tlm[m].packet.current;
        g_xcpEsc.mAh[m]       = tlm[m].packet.mAh;
        g_xcpEsc.alive[m]     = (tlm[m].alive != FALSE) ? 1u : 0u;
        /* eRPM counts electrical revolutions; one mechanical turn = poles/2 of them */
        g_xcpEsc.rpm[m]       = ((float32)tlm[m].packet.eRPM * 100.0f) / ((float32)MOTOR_POLE_PAIRS);
    }
}

void measurementsSetMotorState(uint8 state)
{
    g_xcpEsc.motorState = state;
}

void measurementsSetEscReplyEdges(uint8 edges[DSHOT_MEND])
{
    for (uint8 m = 0u; m < (uint8)DSHOT_MEND; m++)
    {
        g_xcpEsc.replyEdges[m] = edges[m];
    }
}

void measurementsSetEscCommand(const uint16 cmd[DSHOT_MEND])
{
    for (uint8 m = 0u; m < (uint8)DSHOT_MEND; m++)
    {
        g_xcpEsc.dshotCmd[m] = cmd[m];
    }
}

void measurementsSetCtrl(const CtrlLatch_t *ctrl, boolean tripped, uint32 mode)
{
    uint8 i;

    for (i = 0u; i < 4u; i++)
    {
        g_xcpEsc.ctrlRpm[i] = ctrl->rpm[i];
    }
    for (i = 0u; i < 3u; i++)
    {
        g_xcpEsc.ctrlTau[i]    = ctrl->tau[i];
        g_xcpEsc.ctrlOmSoll[i] = ctrl->omSoll[i];
        g_xcpEsc.ctrlTauI[i]   = ctrl->tauI[i];
        g_xcpEsc.ctrlAttSpDeg[i] = ctrl->phiSoll[i] * 57.29578f;
    }
    /* the attitude loop works on yaw + shortest error, which can leave 0..360; AttYaw never does */
    if (g_xcpEsc.ctrlAttSpDeg[2] >= 360.0f)
    {
        g_xcpEsc.ctrlAttSpDeg[2] -= 360.0f;
    }
    else if (g_xcpEsc.ctrlAttSpDeg[2] < 0.0f)
    {
        g_xcpEsc.ctrlAttSpDeg[2] += 360.0f;
    }
    else
    {
        /* already in range */
    }
    g_xcpEsc.ctrlStatus = ctrl->status;
    g_xcpEsc.ctrlMode   = mode;
    if (tripped != FALSE)
    {
        g_xcpEsc.ctrlTrips++;
        g_xcpEsc.ctrlTripReason = ctrl->status & CTRLLATCH_ST_FAULTS;
    }
}

void measurementsSetEscBidir(const uint32 eRPM[DSHOT_MEND], const uint32 ok[DSHOT_MEND])
{
    for (uint8 m = 0u; m < (uint8)DSHOT_MEND; m++)
    {
        g_xcpEsc.bidirErpm[m] = eRPM[m];
        g_xcpEsc.bidirOk[m]   = ok[m];
        /* eRPM counts electrical revolutions; one mechanical turn = poles/2 of them */
        g_xcpEsc.bidirRpm[m]  = (float32)eRPM[m] / ((float32)MOTOR_POLE_PAIRS);
    }
}

void measurementsSetGnss(boolean present, GnssM9N_Sample sample_info)
{
    if (present != FALSE)
    {
        g_xcpData.gnssPresent   = 1u;
        g_xcpData.gnssrxBytes   = sample_info.rxBytes;
        g_xcpData.gnsssentences = sample_info.sentences;
        g_xcpData.gnsserrors    = sample_info.errors;
        g_xcpData.gnssfixType   = sample_info.fixType;
        g_xcpData.gnssnumSats   = sample_info.numSats;
        g_xcpData.gnssfixOk      = sample_info.fixOk;
        g_xcpData.gnsstimeOk     = sample_info.timeOk;
        g_xcpData.gnssnavOk      = sample_info.navOk;
        g_xcpData.gnsslatDeg     = sample_info.latDeg;
        g_xcpData.gnsslonDeg     = sample_info.lonDeg;
        g_xcpData.gnssaltM       = sample_info.altM;
        g_xcpData.gnssspeedMps   = sample_info.speedMps;
        g_xcpData.gnssheadingDeg = sample_info.headingDeg;
        g_xcpData.gnsshAccM      = sample_info.hAccM;
        g_xcpData.gnssvAccM      = sample_info.vAccM;
        g_xcpData.gnssyear      = sample_info.year;
        g_xcpData.gnssmonth     = sample_info.month;
        g_xcpData.gnssday       = sample_info.day;
        g_xcpData.gnsshour      = sample_info.hour;
        g_xcpData.gnssmin       = sample_info.min;    
        g_xcpData.gnsssec       = sample_info.sec;
    }
    else
    {
        g_xcpData.gnssPresent   = 0u;
        g_xcpData.gnssrxBytes   = 0u;
        g_xcpData.gnsssentences = 0u;
        g_xcpData.gnsserrors    = 0u;
        g_xcpData.gnssfixType   = 0u;
        g_xcpData.gnssnumSats   = 0u;
        g_xcpData.gnssyear      = 0u;
        g_xcpData.gnssmonth     = 0u;
        g_xcpData.gnssday       = 0u;
        g_xcpData.gnsshour      = 0u;
        g_xcpData.gnssmin       = 0u;
        g_xcpData.gnsssec       = 0u;
        g_xcpData.gnssfixOk      = 0u;
        g_xcpData.gnsstimeOk     = 0u;
        g_xcpData.gnssnavOk      = 0u;
        g_xcpData.gnsslatDeg     = 0.0f;
        g_xcpData.gnsslonDeg     = 0.0f;
        g_xcpData.gnssaltM       = 0.0f;
        g_xcpData.gnssspeedMps   = 0.0f;
        g_xcpData.gnssheadingDeg = 0.0f;
        g_xcpData.gnsshAccM      = 0.0f;
        g_xcpData.gnssvAccM      = 0.0f;
    }
}

void measurementsSetFusion(const FusionValues *fusion, const Ahrs_Values *ahrs,
                           boolean present, float32 elapsed)
{
    uint8 i;

    /* --- legacy fields in Xcp_Data ------------------------------------
     * Kept and still written so the A2L entries, the GUI plots and every
     * hardcoded address in tools/ survive the move to the block below. */
    if (present != FALSE)
    {
        g_xcpData.fusionElapsed = elapsed;
        g_xcpData.a_D           = fusion->a_D;
        g_xcpData.a_v_d         = fusion->a_v_d;
        g_xcpData.a_d           = fusion->a_d;
        g_xcpData.fusionInnov   = fusion->innov;
        g_xcpData.fusionP00     = fusion->p00;
        g_xcpData.fusionRejects = fusion->rejects;
        g_xcpData.fusionResets  = fusion->resets;
    }
    else
    {
        g_xcpData.fusionElapsed = 0.0f;
        g_xcpData.a_D           = 0.0f;
    }

    /* --- the full state ------------------------------------------------ */
    g_xcpFusion.magic  = XCP_FUSION_MAGIC;
    g_xcpEsc.magic     = XCP_ESC_MAGIC;
    g_xcpFusion.tickMs = g_TickCount_1ms;

    /* Angles are published in DEGREES. The filter works in radians and always
     * will, but every consumer of this block is a human or a plot. */
    g_xcpFusion.rollDeg  = ahrs->rollRad  * MEAS_RAD_TO_DEG;
    g_xcpFusion.pitchDeg = ahrs->pitchRad * MEAS_RAD_TO_DEG;
    g_xcpFusion.yawDeg   = ahrs->yawRad   * MEAS_RAD_TO_DEG;

    for (i = 0u; i < 4u; i++)
    {
        g_xcpFusion.q[i] = ahrs->q[i];
    }

    for (i = 0u; i < 3u; i++)
    {
        g_xcpFusion.rateDps[i]  = ahrs->rate[i] * MEAS_RAD_TO_DEG;
        g_xcpFusion.gyroBias[i] = ahrs->gyroBias[i];
        g_xcpFusion.accNed[i]   = ahrs->accNed[i];
    }

    g_xcpFusion.accMagG      = ahrs->accMagG;
    g_xcpFusion.magFieldG    = ahrs->magFieldG;
    g_xcpFusion.ahrsState    = ahrs->state;
    g_xcpFusion.accTrusted   = ahrs->accTrusted;
    g_xcpFusion.magTrusted   = ahrs->magTrusted;
    g_xcpFusion.accWeightPct = ahrs->accWeightPct;

    g_xcpFusion.posD     = fusion->a_d;
    g_xcpFusion.velD     = fusion->a_v_d;
    g_xcpFusion.accBiasD = fusion->accBiasD;
    g_xcpFusion.baroBias = fusion->baroBias;
    g_xcpFusion.innovD   = fusion->innov;
    g_xcpFusion.varD     = fusion->p00;

    g_xcpFusion.posN     = fusion->posN;
    g_xcpFusion.posE     = fusion->posE;
    g_xcpFusion.velN     = fusion->velN;
    g_xcpFusion.velE     = fusion->velE;
    g_xcpFusion.accBiasN = fusion->accBiasN;
    g_xcpFusion.accBiasE = fusion->accBiasE;
    g_xcpFusion.innovN   = fusion->innovN;
    g_xcpFusion.innovE   = fusion->innovE;
    g_xcpFusion.varN     = fusion->pNN;

    g_xcpFusion.originLatDeg = fusion->originLatDeg;
    g_xcpFusion.originLonDeg = fusion->originLonDeg;
    g_xcpFusion.originAltM   = fusion->originAltM;

    g_xcpFusion.baroRejects = fusion->rejects;
    g_xcpFusion.baroResets  = fusion->resets;
    g_xcpFusion.gnssRejects = fusion->gnssRejects;
    g_xcpFusion.gnssUpdates = fusion->gnssUpdates;

    g_xcpFusion.verticalOk   = fusion->verticalOk;
    g_xcpFusion.horizontalOk = fusion->horizontalOk;
    g_xcpFusion.originSet    = fusion->originSet;
    g_xcpFusion.vertFault    = fusion->vertFault;
    g_xcpFusion.covResets    = fusion->covResets;
    g_xcpFusion.gnssITow     = fusion->gnssITow;
    g_xcpFusion.gnssDupes    = fusion->gnssDupes;

    g_xcpFusion.ahrsBiasDegraded = ahrs->biasDegraded;
    g_xcpFusion.reserved3[0] = 0u;
    g_xcpFusion.reserved3[1] = 0u;
    g_xcpFusion.reserved3[2] = 0u;

    /* --- flight-controller feedback ---------------------------------------
     * The controller's units and frames, not the display ones. Converting here
     * rather than in each consumer means there is exactly one definition of
     * "the attitude the controller sees", and it cannot drift away from the
     * estimate that produced it. */
    for (i = 0u; i < 3u; i++)
    {
        g_xcpFusion.phi_ist[i] = 0.0f;
        g_xcpFusion.om_ist[i]  = ahrs->rate[i];    /* already rad/s */
    }

    g_xcpFusion.phi_ist[0] = ahrs->rollRad;
    g_xcpFusion.phi_ist[1] = ahrs->pitchRad;
    g_xcpFusion.phi_ist[2] = ahrs->yawRad;

    g_xcpFusion.p_ned_ist[0] = fusion->posN;
    g_xcpFusion.p_ned_ist[1] = fusion->posE;
    g_xcpFusion.p_ned_ist[2] = fusion->a_d;

    {
        /* NED velocity rotated into body axes. flight_ctrl.h uses v_b_ist as a
         * damping term, so it must be in the frame the rates are in — feeding
         * it NED velocity would make the damping wrong by the heading angle. */
        const float32 vNed[3] = { fusion->velN, fusion->velE, fusion->a_v_d };
        float32 vBody[3];

        /* The quaternion of THIS snapshot: the estimator's own one is rewritten
         * by CPU1 at 1 kHz while this runs on CPU0, and it is not the attitude
         * published a few lines above. */
        Ahrs_nedToBody(ahrs->q, vNed, vBody);

        g_xcpFusion.v_b_ist[0] = vBody[0];
        g_xcpFusion.v_b_ist[1] = vBody[1];
        g_xcpFusion.v_b_ist[2] = vBody[2];
    }

    g_xcpFusion.navDropped = fusion->dropped;

    g_xcpFusion.innovVelN = fusion->innovVelN;
    g_xcpFusion.innovVelE = fusion->innovVelE;
}

void measurementsUpdate(void)
{
    uint8 rawVdd   = IfxPmsEvr_getSecondaryAdcResult(&MODULE_PMS, IfxPmsEvr_SupplyMode_evrc);
    uint8 rawVddp3 = IfxPmsEvr_getSecondaryAdcResult(&MODULE_PMS, IfxPmsEvr_SupplyMode_evr33);
    uint8 rawVext  = IfxPmsEvr_getSecondaryAdcResult(&MODULE_PMS, IfxPmsEvr_SupplyMode_swd);

    g_xcpData.tickMs    = g_TickCount_1ms;
    g_xcpData.dieTempC  = IfxDts_Dts_getTemperatureCelsius();
    g_xcpData.dtscTempC = IfxDts_Dts_convertToCelsius((uint16)SCU_DTSCSTAT.B.RESULT);
    g_xcpData.rawVdd    = rawVdd;
    g_xcpData.rawVddp3  = rawVddp3;
    g_xcpData.rawVext   = rawVext;
    g_xcpData.vddCore   = ((float32)rawVdd   * g_xcpCal.fsVdd)   / 255.0f;
    g_xcpData.vddp3     = ((float32)rawVddp3 * g_xcpCal.fsVddp3) / 255.0f;
    g_xcpData.vext      = ((float32)rawVext  * g_xcpCal.fsVext)  / 255.0f;
}
