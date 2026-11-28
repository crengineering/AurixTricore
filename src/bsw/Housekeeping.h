/**********************************************************************************************************************
 * \file Housekeeping.h
 * \brief Off-chain bookkeeping: measurement publish (10 ms), diagnostics,
 *        GPIO, system load (100 ms). Registered on CPU0.
 *
 * Everything here is allowed to be a cycle late without a flight
 * consequence — the opposite of NavTask. Split out of Cpu0_Main.c's
 * Task_Measure100ms (T7, docs/REFACTORING_PLAN.md); the GNSS read moved to
 * SensorTask in T6, and xcpDaqCycle()/Nvm_task100ms() became their own
 * scheduler tasks in the same step so a DFLASH save can no longer delay this.
 *********************************************************************************************************************/
#ifndef HOUSEKEEPING_H
#define HOUSEKEEPING_H

/** Zeroes the last-good NavState snapshot this file keeps between calls
 *  (T11, docs/REFACTORING_PLAN.md): NavState_get() can return FALSE on a
 *  torn read, and the contract is that the caller then keeps its own
 *  previous snapshot rather than publish a mix of two ticks -- this is
 *  where that snapshot lives. */
void Housekeeping_init(void);

/** NavState_get() + measurementsSetImu() + measurementsSetFusion(): this task
 *  is NavState's one reader. 10 ms (100 Hz), registered before Task_XcpDaq so
 *  every DAQ cycle carries a fresh estimate. */
void Housekeeping_10ms(void);

/** IMU diagnostics on the snapshot Housekeeping_10ms fetched last +
 *  measurementsUpdate() + diagnosticsUpdate() (+ the diagnostics GPIO) +
 *  gpio_calApply() + measurementsSetSystemLoad(). 100 ms (10 Hz). Register
 *  it after Housekeeping_10ms. */
void Housekeeping_100ms(void);

#endif /* HOUSEKEEPING_H */
