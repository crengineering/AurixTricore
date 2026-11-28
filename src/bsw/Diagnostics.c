#include "Diagnostics.h"
#include "Measurements.h"
#include "Nvm.h"
#include "PeriphDiag.h"
#include "Uart.h"

/* Calibration block at a fixed address so XCP masters can read/write it
 * without the map file (docs/MEMORY_PLACEMENT.md T4: `#pragma section`, an
 * absolute group at the unchanged LCF_XCP_CAL_START literal, not `__at()`).
 * The XCP slave only permits writes inside this block. Guarded by `#if
 * defined(__TASKING__)` -- see SharedRam.c for why (GCC -Werror). */
#if defined(__TASKING__)
#pragma section farbss "xcp_cal"
#endif
volatile Xcp_Cal g_xcpCal;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

#define DIAG_NUM_CHECKS     12u
#define DIAG_TICK_MS        100u    /* diagnosticsUpdate() call period       */
#define DIAG_MAX_DEBOUNCE_S 60.0f

/* one debounce counter per status bit (in 100 ms ticks). Index 11 is unused
 * since the UART-link check was removed (fw 1.19.37); the indices of the
 * other checks stay where they were. */
static uint16 s_violationTicks[DIAG_NUM_CHECKS];

static void diag_loadDefaults(void)
{
    g_xcpCal.dtsMin       = -40.0f;     /* TC39x junction temperature range  */
    g_xcpCal.dtsMax       = 105.0f;     /* warn well below Tj,max = 150 degC */
    g_xcpCal.dtscMin      = -40.0f;
    g_xcpCal.dtscMax      = 105.0f;
    g_xcpCal.vddMin       = 1.17f;      /* datasheet operating ranges        */
    g_xcpCal.vddMax       = 1.32f;
    g_xcpCal.vddp3Min     = 3.13f;
    g_xcpCal.vddp3Max     = 3.47f;
    g_xcpCal.vextMin      = 4.50f;      /* 5 V system                        */
    g_xcpCal.vextMax      = 5.50f;
    g_xcpCal.tempDeltaMax = 10.0f;      /* DTS vs DTSC plausibility          */
    g_xcpCal.debounceSec  = 1.0f;
    g_xcpCal.fsVdd        = 1.455f;     /* monitor-ADC full scales, derived  */
    g_xcpCal.fsVddp3      = 3.825f;     /* empirically 2026-07-02            */
    g_xcpCal.fsVext       = 5.903f;
    g_xcpCal.motorCmd     = 0u;          /* boot disarmed, always */
    g_xcpCal.motorManual  = 0u;
    g_xcpCal.motorManualSp[0] = 0u;
    g_xcpCal.motorManualSp[1] = 0u;
    g_xcpCal.motorManualSp[2] = 0u;
    g_xcpCal.motorManualSp[3] = 0u;
    /* DShot ceiling: sp 1600 on a full pack = 8257 rpm, 970 g, 10,2 A per motor, 40,6 A for
     * four (50 A criterion SYS2-PWR-001); thrust rig run 5 2026-10-18, evidence
     * 4829A25237BFB7C8; raise over XCP for rig runs only, back to 1600 at every reset. */
    g_xcpCal.motorSpMax   = 1600u;
    g_xcpCal.motorSpMode  = 1u; /* default is setpoint mode */
    /* Flight controller: boots in shadow. Gains are the FLIGHT set found on the
     * restrained flights of 2026-11-28 (fw 1.19.37, aircraft about 1,3 kg, runs 3 to 5:
     * roll/pitch scatter 1 to 5 deg airborne, upsets of 23 to 28 deg recovered; evidence
     * rows 2F5791032D07D774, 7C18B191FEAADEEC, DDCC8F52548AB0AD in QuadSE evidence/INDEX.md):
     *   roll / pitch: ctrlOmKp 5 1/s, ctrlTauKp 0,20 Nm/(rad/s), ctrlTauKi 0,15 Nm/rad
     *   yaw:          ctrlOmKp 2 1/s, ctrlTauKp 0,10 Nm/(rad/s), ctrlTauKi 0,05 Nm/rad
     * The yaw integrator cancels a constant twisting torque of about 0,03 Nm seen in
     * flight. The yaw attitude gain only acts once a heading is written to
     * ctrlAttSpDeg[2]; with the hold marker below the yaw loop damps the rate only
     * (heading hold itself has not flown yet).
     * NOT for the attitude rig: there the centre of gravity sits above the pivot and
     * this set barely holds it (rig set: 8 / 0,40 / 0,15, yaw as here). The
     * Simulink-verified set stays in flight_ctrl_params.h as the model reference. */
    g_xcpCal.ctrlMode       = 0u;
    g_xcpCal.ctrlThrustN    = 0.0f;
    g_xcpCal.ctrlTiltMaxDeg = 30.0f;
    g_xcpCal.ctrlRpmMin     = 1300.0f;   /* table breakpoint, DShot 200 */
    g_xcpCal.ctrlOmKp[0]    = 5.0f;
    g_xcpCal.ctrlOmKp[1]    = 5.0f;
    g_xcpCal.ctrlOmKp[2]    = 2.0f;
    g_xcpCal.ctrlTauKp[0]   = 0.20f;
    g_xcpCal.ctrlTauKp[1]   = 0.20f;
    g_xcpCal.ctrlTauKp[2]   = 0.10f;
    g_xcpCal.ctrlTauKi[0]   = 0.15f;
    g_xcpCal.ctrlTauKi[1]   = 0.15f;
    g_xcpCal.ctrlTauKi[2]   = 0.05f;
    g_xcpCal.ctrlAttSpDeg[0] = 0.0f;
    g_xcpCal.ctrlAttSpDeg[1] = 0.0f;
    g_xcpCal.ctrlAttSpDeg[2] = MOTOR_CTRL_YAW_HOLD;
    g_xcpCal.magic        = XCP_CAL_MAGIC;
}

void diagnosticsInit(void)
{
    uint32 i;

    diag_loadDefaults();
    PeriphDiag_init();

    for (i = 0u; i < DIAG_NUM_CHECKS; i++)
    {
        s_violationTicks[i] = 0u;
    }

    g_xcpData.diagStatus = 0u;
}

/* Debounce one check: the violation must persist debounceSec (0.1 s
 * resolution) before its bit is set; it clears immediately when back in
 * range. */
static uint32 diag_debounce(uint32 checkIndex, boolean violated, uint32 bitMask)
{
    float32 debounce = g_xcpCal.debounceSec;
    uint16  limitTicks;

    if (debounce < 0.0f)
    {
        debounce = 0.0f;
    }
    else if (debounce > DIAG_MAX_DEBOUNCE_S)
    {
        debounce = DIAG_MAX_DEBOUNCE_S;
    }

    limitTicks = (uint16)((debounce * 1000.0f / (float32)DIAG_TICK_MS) + 0.5f);

    if (violated)
    {
        if (s_violationTicks[checkIndex] < 0xFFFFu)
        {
            s_violationTicks[checkIndex]++;
        }

        if (s_violationTicks[checkIndex] > limitTicks)
        {
            return bitMask;
        }
    }
    else
    {
        s_violationTicks[checkIndex] = 0u;
    }

    return 0u;
}

boolean diagnosticsUpdate(void)
{
    uint32  status = 0u;
    float32 tempDelta;
    boolean anyFault;

    /* No UART-link fault any more (bit 11, removed in fw 1.19.37): on the
     * aircraft no UART is connected, so the bit was always set and hid every
     * other fault behind a permanently lit fault lamp. The receive FIFO is
     * still emptied here, as it was by the heartbeat check. */
    Uart_discardRx();

    /* self-check: a garbled calibration block falls back to defaults */
    if (g_xcpCal.magic != XCP_CAL_MAGIC)
    {
        diag_loadDefaults();
        status |= DIAG_CAL_INVALID;
    }

    /* persistent-block health, maintained by the Nvm module */
    if (Nvm_hasFault() != FALSE)
    {
        status |= DIAG_NVM_FAULT;
    }

    /* peripheral wiring / communication / liveness faults (PeriphDiag.c).
     * Already debounced there, so no diag_debounce() around it. */
    status |= PeriphDiag_update();

    tempDelta = g_xcpData.dieTempC - g_xcpData.dtscTempC;
    if (tempDelta < 0.0f)
    {
        tempDelta = -tempDelta;
    }

    status |= diag_debounce(0u,  (boolean)(g_xcpData.dieTempC  < g_xcpCal.dtsMin),   DIAG_DTS_UNDERTEMP);
    status |= diag_debounce(1u,  (boolean)(g_xcpData.dieTempC  > g_xcpCal.dtsMax),   DIAG_DTS_OVERTEMP);
    status |= diag_debounce(2u,  (boolean)(g_xcpData.dtscTempC < g_xcpCal.dtscMin),  DIAG_DTSC_UNDERTEMP);
    status |= diag_debounce(3u,  (boolean)(g_xcpData.dtscTempC > g_xcpCal.dtscMax),  DIAG_DTSC_OVERTEMP);
    status |= diag_debounce(4u,  (boolean)(g_xcpData.vddCore   < g_xcpCal.vddMin),   DIAG_VDD_UNDERVOLT);
    status |= diag_debounce(5u,  (boolean)(g_xcpData.vddCore   > g_xcpCal.vddMax),   DIAG_VDD_OVERVOLT);
    status |= diag_debounce(6u,  (boolean)(g_xcpData.vddp3     < g_xcpCal.vddp3Min), DIAG_VDDP3_UNDERVOLT);
    status |= diag_debounce(7u,  (boolean)(g_xcpData.vddp3     > g_xcpCal.vddp3Max), DIAG_VDDP3_OVERVOLT);
    status |= diag_debounce(8u,  (boolean)(g_xcpData.vext      < g_xcpCal.vextMin),  DIAG_VEXT_UNDERVOLT);
    status |= diag_debounce(9u,  (boolean)(g_xcpData.vext      > g_xcpCal.vextMax),  DIAG_VEXT_OVERVOLT);
    status |= diag_debounce(10u, (boolean)(tempDelta           > g_xcpCal.tempDeltaMax), DIAG_TEMP_IMPLAUSIBLE);

    g_xcpData.diagStatus = status;

    if (status != 0u) {
        anyFault = TRUE;
    } else {
        anyFault = FALSE;
    }
    return anyFault;
}
