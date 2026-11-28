#ifndef MEASUREMENTS_H_
#define MEASUREMENTS_H_

#include "Ifx_Types.h"
#include "GnssM9N.h"
#include "Dshot.h"
#include "fusion.h"
#include "Ahrs.h"
#include "CtrlLatch.h"

/* Live measurement block read by XCP masters (pyXCP, AurixGUI) via
 * SHORT_UPLOAD. Pinned to a fixed address so clients do not need the map
 * file. Little-endian, 84 bytes:
 *
 *   0x00  uint32   magic       0x41555258
 *   0x04  uint8    verMajor
 *   0x05  uint8    verMinor
 *   0x06  uint8    verStep
 *   0x07  uint8    reserved
 *   0x08  uint32   tickMs      uptime in ms (lwIP tick)
 *   0x0C  float32  dieTempC    die temperature, PMS DTS (standby domain)
 *   0x10  float32  dtscTempC   die temperature, SCU DTSC (core domain)
 *   0x14  float32  vddCore     VDD 1.25 V core rail [V]
 *   0x18  float32  vddp3       VDDP3 3.3 V I/O rail [V]
 *   0x1C  float32  vext        VEXT board supply [V]
 *   0x20  uint8    rawVdd      raw 8-bit monitor-ADC codes, for verifying
 *   0x21  uint8    rawVddp3    the voltage scale factors against nominals
 *   0x22  uint8    rawVext
 *   0x23  uint8    baroPresent 1 if the BMP581 answered at init, else 0
 *   0x24  uint32   diagStatus  diagnostics bitmask, see DIAGNOSTICS.md
 *   0x28  float32  baroPressPa BMP581 pressure [Pa]    (0 when not present)
 *   0x2C  float32  baroTempC   BMP581 temperature [degC] (0 when not present)
 *   0x30  float32  baroAltM    pressure altitude [m] vs standard 1013.25 hPa
 *                              (0 when not present; see measurementsSetBaro)
 *
 *   --- IMU block. No IMU has been fitted since 2026-07-31 (the MPU-6050 came
 *       off with the BMP388); every field below is published as zero once at
 *       start-up and never updated, until the ICM-42688-P arrives on QSPI0.
 *       The layout is deliberately unchanged so the A2L and the GUI keep
 *       working across the swap. ---
 *   0x34  uint8    imuPresent  1 if an IMU answered at init, else 0
 *   0x35  uint8    imuReserved[3]  padding to 4-byte float alignment
 *   0x38  float32  accelX      acceleration X [g]              (0 when absent)
 *   0x3C  float32  accelY      acceleration Y [g]
 *   0x40  float32  accelZ      acceleration Z [g]
 *   0x44  float32  gyroX       angular rate X [deg/s], RAW -- there is no
 *                              bias estimator in the tree (0 when absent)
 *   0x48  float32  gyroY       angular rate Y [deg/s]
 *   0x4C  float32  gyroZ       angular rate Z [deg/s]
 *   0x50  float32  imuTempC    IMU die temperature [degC]      (0 when absent)
 *
 *   --- per-core execution time (CoreStats.c) ---
 *   0x54  uint32   coreExecUs[6]    busy time per 100 ms window, per core [us]
 *   0x6C  uint16   coreLoadPmil[6]  that time as per mille of the window
 *   0x78  uint16   coreAlive[6]     +1 per window; frozen => that core hung
 *
 *   --- Ethernet (EthStats.c) ---
 *   0x84  uint32   ethBytesPerSec   TX+RX throughput [bytes/s]
 *   0x88  uint16   ethUtilPmil      link utilisation [per mille, 0..1000]
 *   0x8A  uint16   ethLinkMbits     negotiated link rate [Mbit/s]
 *
 *   --- magnetometer (Mmc5983.c), appended in v1.15.0 ---
 *   Appended at the END on purpose: every address above keeps its value, so
 *   the existing A2L entries and the GUI need no rework to stay correct.
 *   0x8C  uint8    magPresent  1 if the MMC5983MA answered at init, else 0
 *   0x8D  uint8    magReserved[3]  padding to 4-byte float alignment
 *   0x90  float32  magX        field X [gauss] (1 G = 100 uT; 0 when absent)
 *   0x94  float32  magY        field Y [gauss]
 *   0x98  float32  magZ        field Z [gauss]
 *   0x9C  float32  magFieldG   |B| [gauss] — the orientation-INDEPENDENT
 *                              magnitude, ~0.48 G in Munich. The single most
 *                              useful number here: it must not change as the
 *                              board is rotated, so it validates scaling and
 *                              axis assembly at a glance (docs/MMC5983MA.md 8.5)
 *   0xA0  float32  magHeadingDeg  0..360, LEVEL-ONLY and uncalibrated, no
 *                              declination — a bring-up aid, not navigation
 *
 *   --- GNSS (GnssM9N.c), appended in v1.18.0; ends at 0xD8 ---
 *
 * Total size 0xD8 = 216 bytes, leaving 40 bytes before Xcp_Cal at
 * 0x70030100. That headroom exists only because the attitude block was
 * removed on 2026-08-22 -- before that the block ended exactly at 0x100 and
 * had nothing left. Exceeds XCP MAX_CTO (64), so clients read it in
 * several SHORT_UPLOADs — AurixGUI already does this for the IMU sub-block.
 * DAQ has room: 8 ODTs x 63 B = 504 B (see XCP_DAQ_MAX_ODTS in Xcp.c).
 */
/* XCP_DATA_ADDR deleted, T5 (docs/MEMORY_PLACEMENT.md): the linker script
 * (Lcf_Tasking_Tricore_Tc.lsl, LCF_XCP_DATA_START) is now the only place
 * 0x70030000 is written down anywhere in the tree. */
#define XCP_DATA_MAGIC  0x41555258u

typedef struct
{
    uint32  magic;
    uint8   verMajor;
    uint8   verMinor;
    uint8   verStep;
    uint8   reserved;
    uint32  tickMs;
    float32 dieTempC;
    float32 dtscTempC;
    float32 vddCore;
    float32 vddp3;
    float32 vext;
    uint8   rawVdd;
    uint8   rawVddp3;
    uint8   rawVext;
    uint8   baroPresent;
    uint32  diagStatus;
    float32 baroPressPa;
    float32 baroTempC;
    float32 baroAltM;
    uint8   imuPresent;
    uint8   imuReserved[3];
    float32 accelX;
    float32 accelY;
    float32 accelZ;
    float32 gyroX;
    float32 gyroY;
    float32 gyroZ;
    float32 imuTempC;

    /* per-core execution time — see CoreStats.h */
    uint32  coreExecUs[6];
    uint16  coreLoadPmil[6];
    uint16  coreAlive[6];

    /* Ethernet link — see EthStats.h */
    uint32  ethBytesPerSec;
    uint16  ethUtilPmil;
    uint16  ethLinkMbits;

    /* magnetometer — see Mmc5983.h. Appended last to keep every address above
     * unchanged; do the same for the next sensor. */
    uint8   magPresent;
    uint8   magReserved[3];
    float32 magX;
    float32 magY;
    float32 magZ;
    float32 magFieldG;
    float32 magHeadingDeg;

    /* gnss- see GnssM9N.h */
    uint8   gnssPresent;
    uint16  gnssyear;
    uint8   gnssmonth;
    uint8   gnssday;
    uint8   gnsshour;
    uint8   gnssmin;
    uint8   gnsssec;
    uint8   gnssfixOk;          /* 1 = receiver says the solution is valid */
    uint8   gnsstimeOk;         /* 1 = UTC date+time fully resolved        */
    uint8   gnssnavOk;          /* 1 = safe to fuse; see GnssM9N.c         */
                                /* these three also pad gnssrxBytes to a   */
                                /* 4-byte boundary: TASKING 2-aligns       */
                                /* uint32, gen_a2l.py assumes 4            */
    uint32  gnssrxBytes;
    uint32  gnsssentences;
    uint16  gnsserrors;
    uint8   gnssfixType;
    uint8   gnssnumSats;

    /* navigation solution from UBX-NAV-PVT. gnssnumSats above ends on a
     * 4-byte boundary, so no padding is needed here -- but check
     * Measurements.src if you add anything, TASKING aligns uint32 to 2. */
    float32 gnsslatDeg;
    float32 gnsslonDeg;
    float32 gnssaltM;
    float32 gnssspeedMps;
    float32 gnssheadingDeg;
    float32 gnsshAccM;
    float32 gnssvAccM;

    float32 fusionElapsed;
    float32 a_D;
    float32 a_v_d;
    float32 a_d;
    float32 fusionInnov;      /* barometer innovation [m] -- the tuning signal */
    float32 fusionP00;        /* variance of a_d [m^2]                         */
    uint32  fusionRejects;    /* barometer samples rejected by the gate        */
    uint32  fusionResets;     /* filter re-acquisitions after a reject run     */

    uint32  ethTxDrops;       /* frames dropped: no TX descriptor in time (EthStats.h) */

} Xcp_Data;

/* Defined (with #pragma section) in Measurements.c -- docs/MEMORY_PLACEMENT.md
 * T4. Was undeclared here through T3: __at() poisoned cppcheck's parse of
 * the whole of Measurements.c, so the missing MISRA 8.4 declaration (a
 * compatible extern must be visible where an external-linkage object is
 * defined) was itself invisible until #pragma section fixed that. Diagnostics.c
 * used to carry its own ad hoc `extern volatile Xcp_Data g_xcpData;` for the
 * same reason -- this header is the one declaration now; Diagnostics.c reaches
 * it through its existing `#include "Measurements.h"`. */
extern volatile Xcp_Data g_xcpData;

/* ---------------------------------------------------------------------------
 * Xcp_Fusion — the full navigation state, in its own block.
 *
 * SEPARATE BLOCK ON PURPOSE. Xcp_Data ends at 0xFC, leaving 4 bytes before
 * Xcp_Cal at 0x70030100; the attitude and horizontal outputs do not come close
 * to fitting. Rather than move Xcp_Cal — which would invalidate every A2L
 * entry, the GUI, and the DAQ lists — this takes the next free 256-byte slot
 * after the I2C debug block. Nothing above it moves at all.
 *
 * The seven fusion fields already in Xcp_Data are deliberately LEFT THERE and
 * still written, so the existing A2L, GUI plots and tools/xcp_read.py
 * addresses keep working across this change.
 *
 * Block map (little-endian, all multi-byte fields 4-byte aligned — the uint8
 * groups are padded to four so TASKING's 2-byte uint32 alignment cannot shift
 * anything; verify against Measurements.src after any edit here):
 *
 *   0x00  uint32  magic        0x4E535546 ("FUSN")
 *   0x04  uint32  tickMs       uptime when this block was written
 *   --- attitude, from Ahrs.c ---
 *   0x08  float32 rollDeg      + right side down
 *   0x0C  float32 pitchDeg     + nose up
 *   0x10  float32 yawDeg       0..360, true north when declination is set
 *   0x14  float32 q[4]         body->NED quaternion, w/x/y/z
 *   0x24  float32 rateDps[3]   bias-corrected body rates p/q/r [deg/s]
 *   0x30  float32 gyroBias[3]  estimated gyro bias [deg/s]
 *   0x3C  float32 accNed[3]    acceleration N/E/D, gravity removed [m/s^2]
 *   0x48  float32 accMagG      |a| [g] — 1.0 at rest, the health check
 *   0x4C  float32 magFieldG    |B| after hard-iron correction [gauss]
 *   0x50  uint8   ahrsState    Ahrs_State
 *   0x51  uint8   accTrusted
 *   0x52  uint8   magTrusted
 *   0x53  uint8   accWeightPct SYS1-001 strand B (B3.4): continuous accel
 *                              trust, 0..100 -- w_norm*w_rate*100, the SAME
 *                              scalar that now multiplies twoKpAcc's P and I
 *                              contribution every tick (Ahrs.c). Was the
 *                              reserved byte here; zero offset change, no
 *                              A2L/GUI field moves
 *   --- vertical channel ---
 *   0x54  float32 posD         [m], positive DOWN, vs the origin
 *   0x58  float32 velD         [m/s]
 *   0x5C  float32 accBiasD     [m/s^2]
 *   0x60  float32 baroBias     [m] barometer offset vs GNSS altitude
 *   0x64  float32 innovD       [m] barometer innovation
 *   0x68  float32 varD         [m^2]
 *   --- horizontal channels ---
 *   0x6C  float32 posN, posE   [m] from the tangent-plane origin
 *   0x74  float32 velN, velE   [m/s]
 *   0x7C  float32 accBiasN, accBiasE  [m/s^2]
 *   0x84  float32 innovN, innovE      [m]
 *   0x8C  float32 varN         [m^2]
 *   --- origin and counters ---
 *   0x90  float32 originLatDeg, originLonDeg, originAltM
 *   0x9C  uint32  baroRejects, baroResets, gnssRejects, gnssUpdates
 *   0xAC  uint8   verticalOk, horizontalOk, originSet, reserved2
 *   0xB0  uint32  covResets    numerical health check trips — MUST be 0
 *   0xB4  uint32  gnssITow     iTOW of the last fix fused [ms]
 *   0xB8  uint32  gnssDupes    polls carrying an already-fused fix
 *   0xBC  uint8   ahrsBiasDegraded  1 = gyro bias taken while moving
 *   0xBD  uint8   reserved3[3]
 *   0xF0  uint32  navDropped   measurements refused at the input as NaN,
 *                              infinite or absurd. MUST be 0 with healthy
 *                              sensors -- a rising count IS the sensor fault
 *   0xF4  float32 innovVelN, innovVelE  [m/s] last GNSS velocity innovation
 *                              per horizontal channel -- makes the velocity
 *                              NIS computable (docs/NAV_TUNING.md). Appended
 *                              at the end: nothing above it moves.
 *
 *   --- flight-controller feedback, in the CONTROLLER's units and frames ---
 *   Everything above is published for humans: degrees, NED. src/asw/flight_ctrl.h
 *   wants radians, and VELOCITY IN BODY AXES. Rather than leave each consumer to
 *   convert (and disagree), the conversion happens once, here, next to the
 *   estimate it comes from. These four vectors are exactly the arguments
 *   att_ctrl_step / rate_ctrl_step / pos_ctrl_step take.
 *   0xC0  float32 phi_ist[3]   roll, pitch, yaw [rad]
 *   0xCC  float32 om_ist[3]    body rates p, q, r [rad/s]
 *   0xD8  float32 p_ned_ist[3] position N, E, D [m]
 *   0xE4  float32 v_b_ist[3]   velocity u, v, w [m/s] — BODY frame
 *
 * Total 0xFC = 252 bytes, leaving 4 before the next slot at 0x70030600.
 * Exceeds XCP MAX_CTO (64), so clients read it in several SHORT_UPLOADs.
 * --------------------------------------------------------------------------- */
/* XCP_FUSION_ADDR deleted, T5 -- same reasoning as XCP_DATA_ADDR above. */
#define XCP_FUSION_MAGIC  0x4E535546u

typedef struct
{
    uint32  magic;
    uint32  tickMs;

    float32 rollDeg;
    float32 pitchDeg;
    float32 yawDeg;
    float32 q[4];
    float32 rateDps[3];
    float32 gyroBias[3];
    float32 accNed[3];
    float32 accMagG;
    float32 magFieldG;
    uint8   ahrsState;
    uint8   accTrusted;
    uint8   magTrusted;
    uint8   accWeightPct;

    float32 posD;
    float32 velD;
    float32 accBiasD;
    float32 baroBias;
    float32 innovD;
    float32 varD;

    float32 posN;
    float32 posE;
    float32 velN;
    float32 velE;
    float32 accBiasN;
    float32 accBiasE;
    float32 innovN;
    float32 innovE;
    float32 varN;

    float32 originLatDeg;
    float32 originLonDeg;
    float32 originAltM;

    uint32  baroRejects;
    uint32  baroResets;
    uint32  gnssRejects;
    uint32  gnssUpdates;

    uint8   verticalOk;
    uint8   horizontalOk;
    uint8   originSet;
    uint8   reserved2;

    uint32  covResets;
    uint32  gnssITow;
    uint32  gnssDupes;

    uint8   ahrsBiasDegraded;
    uint8   reserved3[3];

    /* flight-controller feedback — see the block comment above */
    float32 phi_ist[3];
    float32 om_ist[3];
    float32 p_ned_ist[3];
    float32 v_b_ist[3];

    uint32  navDropped;

    /* Appended at the end so nothing above it moves -- see the block map. */
    float32 innovVelN;
    float32 innovVelE;
} Xcp_Fusion;

extern volatile Xcp_Fusion g_xcpFusion;

/* ---------------------------------------------------------------------------
 * Xcp_Esc — ESC telemetry of all four motors (KISS packets over the shared
 * pad-T wire, requested round-robin and decoded by Dshot.c), in its own block
 * at the next free 256-byte slot.
 *
 * SEPARATE BLOCK for the same reason as Xcp_Fusion: Xcp_Data is full. The
 * sensor task (SensorTask_esc) pulls the per-motor status from the driver
 * with Dshot_getTelemetry() and writes it here; the driver never touches XCP.
 *
 * Block map (little-endian; per-motor arrays indexed M1..M4 = 0..3, the A2L
 * names them EscM1..EscM4):
 *
 *   0x00  uint32  magic         0x32435345 ("ESC2")
 *   0x04  uint32  tickMs        uptime when this block was written
 *   0x08  uint32  crcFail       packets with a bad CRC-8 (shared wire, not attributable)
 *   0x0C  sint32  tempC[4]      ESC temperature [degC] (sint32: no SBYTE layout in the generator)
 *   0x1C  uint32  tlmCount[4]   CRC-valid packets per motor since boot
 *   0x2C  uint32  tlmMissed[4]  requests per motor that got no packet in their slot
 *   0x3C  float32 rpm[4]        mechanical rpm = eRpm100 * 100 / (poles / 2), poles = 14
 *   0x4C  uint16  eRpm100[4]    electrical rpm / 100, raw KISS field
 *   0x54  uint16  voltageCv[4]  pack voltage [cV] — INVALID on the GOKU G55M (floating ADC)
 *   0x5C  uint16  currentCa[4]  motor current [cA] — INVALID on the GOKU G55M (floating ADC)
 *   0x64  uint16  mAh[4]        consumed charge [mAh] — integrates the invalid current
 *   0x6C  uint8   motorState    Motor.c state (Motor_states_t): 0 disarmed, 1 init, 2 armed, 3 failsafe
 *   0x6D  uint8   alive[4]      1 = the ESC answered its recent telemetry requests
 *   0x71  uint8   replyEdges[4]  bidir DShot edges seen per motor in the last reply window
 *   0x75  uint8   reserved[3]    explicit pad to 4 (TASKING 2-aligns uint32, see Xcp_Data note)
 *   0x78  uint32  bidirErpm[4]   bidir DShot electrical rpm, last CRC-valid reply (0 until the first)
 *   0x88  float32 bidirRpm[4]    mechanical rpm = bidirErpm / (poles / 2), poles = 14
 *   0x98  uint32  bidirOk[4]     CRC-valid bidir replies per motor since boot (freshness)
 *   0xA8  uint16  dshotCmd[4]    DShot value on the wire in the last frame: 0 stop, 1..47 cmd, 48..2047 throttle
 *   --- flight-controller output (CtrlLatch.h, written by Task_Dshot from the CPU1 latch) ---
 *   0xB0  float32 ctrlRpm[4]     rotor-speed request M1..M4 [rpm]; reaches the motors only with ctrlMode = 1
 *   0xC0  float32 ctrlTau[3]     torque demand roll/pitch/yaw [Nm]
 *   0xCC  float32 ctrlOmSoll[3]  rate setpoint p/q/r [rad/s]
 *   0xD8  float32 ctrlTauI[3]    rate-loop integrator [Nm] (0 in shadow)
 *   0xE4  uint32  ctrlStatus     CTRLLATCH_ST_*: 1 drive, 2 nav invalid, 4 tilt limit
 *   0xE8  uint32  ctrlTrips      times Task_Dshot dropped ctrlMode to 0 (request unusable) since boot
 *   0xEC  float32 ctrlAttSpDeg[3] attitude setpoint in force roll/pitch/yaw [deg], yaw 0..360 like AttYaw
 *   0xF8  uint32  ctrlTripReason ctrlStatus fault bits at the LAST forced drop (2 nav invalid, 4 tilt,
 *                                8 flight core silent); latched until the next one, 0 = none since boot
 *   0xFC  uint32  ctrlMode       Xcp_Cal.ctrlMode as in force after this tick's Motor_task (0 shadow, 1 drive)
 *
 * Total 0x100 = 256 bytes: THE SLOT IS FULL. The next controller measurement needs its own block. v1 (one motor, 32 bytes, 2026-09-17) was replaced
 * in place on 2026-09-21 before any release carried it; bidir fields added
 * 2026-10-16 (every DShot frame is answered, so these update at 1 kHz while
 * the KISS fields above arrive round-robin on the shared UART wire).
 * --------------------------------------------------------------------------- */
#define XCP_ESC_MAGIC        0x32435345u

typedef struct
{
    uint32  magic;
    uint32  tickMs;
    uint32  crcFail;
    sint32  tempC[4];
    uint32  tlmCount[4];
    uint32  tlmMissed[4];
    float32 rpm[4];
    uint16  eRpm100[4];
    uint16  voltageCv[4];
    uint16  currentCa[4];
    uint16  mAh[4];
    uint8   motorState;
    uint8   alive[4];
    uint8   replyEdges[4];
    uint8   reserved[3];
    uint32  bidirErpm[4];
    float32 bidirRpm[4];
    uint32  bidirOk[4];
    uint16  dshotCmd[4];
    float32 ctrlRpm[4];
    float32 ctrlTau[3];
    float32 ctrlOmSoll[3];
    float32 ctrlTauI[3];
    uint32  ctrlStatus;
    uint32  ctrlTrips;
    float32 ctrlAttSpDeg[3];
    uint32  ctrlTripReason;
    uint32  ctrlMode;
} Xcp_Esc;

extern volatile Xcp_Esc g_xcpEsc;

void measurementsInit(void);    /* DTS + DTSC + EVR monitor init (CPU0)  */
void measurementsUpdate(void);  /* call cyclically, e.g. every 100 ms    */

/* Publish the latest barometer sample into the XCP block. Called by the baro
 * task; pass present = FALSE to show "no sensor" (pressure/temp forced to 0). */
void measurementsSetBaro(boolean present, float32 pressurePa, float32 temperatureC, float32 altM);

/* Publish the latest magnetometer sample into the XCP block. Called by the mag
 * task; pass present = FALSE to show "no sensor" (all fields forced to 0).
 * mag is [gauss] in X,Y,Z order; the magnitude is computed here so every
 * consumer sees the same definition. */
void measurementsSetMag(boolean present, const float32 mag[3], float32 headingDeg);

/* Publish the latest IMU sample into the XCP block. Called by the IMU task;
 * pass present = FALSE to show "no sensor" (all axes + temp forced to 0).
 * acc is [g] and gyro is [deg/s] BIAS-CORRECTED, each in X,Y,Z order. */
void measurementsSetImu(boolean present, const float32 acc[3], const float32 gyro[3],
                        float32 temperatureC);

/* Publish per-core execution time and Ethernet utilisation. Called from the
 * 100 ms task on CPU0; reads the other cores' slots in g_coreStats. */
void measurementsSetSystemLoad(void);

/* Publish the per-motor ESC telemetry status the driver holds (last CRC-valid
 * packet, packet count, miss count per motor) plus the shared-wire CRC failure
 * count. Called by SensorTask_esc (CPU0, 20 ms). */
void measurementsSetEsc(const Dshot_TelemetryStatus tlm[DSHOT_MEND], uint32 crcFail);
/* Publish the arming state machine's state (Motor_states_t as a byte). Called by
 * the 1 ms motor/DShot wrapper task after Motor_task(). */
void measurementsSetMotorState(uint8 state);
void measurementsSetEscReplyEdges(uint8 edges[DSHOT_MEND]);
/* Publish the bidirectional-DShot eRPM per motor (last CRC-valid reply) and the
 * valid-reply count; the mechanical rpm is derived here with the same pole count
 * as the KISS rpm so the two can be compared directly. Called by SensorTask_esc. */
void measurementsSetEscBidir(const uint32 eRPM[DSHOT_MEND], const uint32 ok[DSHOT_MEND]);
/* Publish the DShot value each motor received in the last frame (the driver's
 * view of the wire, after Motor.c's clamping). Called by SensorTask_esc. */
void measurementsSetEscCommand(const uint16 cmd[DSHOT_MEND]);

/* Publish the flight controller's output (CPU1 latch snapshot) next to the
 * DShot values. Called by Task_Dshot (CPU0, 1 ms) after Motor_task. tripped =
 * TRUE counts one forced drop of ctrlMode and latches its reason; mode is
 * Xcp_Cal.ctrlMode as in force. */
void measurementsSetCtrl(const CtrlLatch_t *ctrl, boolean tripped, uint32 mode);

/*
 * Publish the latest gnss sample into the XCP block. Called by the measurement task
 */
void measurementsSetGnss(boolean present, GnssM9N_Sample sample_info);

/*
 * Publish the navigation state: the seven legacy fields in Xcp_Data (kept so
 * the existing A2L and GUI keep working) plus the whole of Xcp_Fusion.
 */
void measurementsSetFusion(const FusionValues *fusion, const Ahrs_Values *ahrs,
                           boolean present, float32 elapsed);

#endif /* MEASUREMENTS_H_ */
