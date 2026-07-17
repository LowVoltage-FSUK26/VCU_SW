/**
 ******************************************************************************
 * @file    vcu_safety.c
 * @brief   VCU Safety module – APPS plausibility, brake light, and R2D logic.
 *
 *  ╔══════════════════════════════════════════════════════════════════════╗
 *  ║   FORMULA STUDENT UK 2026 – RULE REFERENCE SUMMARY                  ║
 *  ║                                                                      ║
 *  ║  T11.8.5  Dual APPS Requirement                                      ║
 *  ║    At least two separate sensors must be used as APPSs. Separate     ║
 *  ║    is defined as not sharing supply or signal lines.                  ║
 *  ║                                                                      ║
 *  ║  T11.8.9  APPS Implausibility Definition                             ║
 *  ║    Implausibility = deviation of more than 10 percentage points of   ║
 *  ║    pedal travel between any two APPSs, or any failure per T11.9.    ║
 *  ║                                                                      ║
 *  ║  T11.8.8  APPS Implausibility Shutdown Timer                         ║
 *  ║    If implausibility persists for more than 100 ms, the power to    ║
 *  ║    the motor(s) must be immediately shut down completely.            ║
 *  ║                                                                      ║
 *  ║  T11.9    System Critical Signals                                    ║
 *  ║    APPS are System Critical Signals. Open circuit, short to ground,  ║
 *  ║    short to supply, and out-of-range failures must all result in a   ║
 *  ║    safe state. T11.9.7 requires the ESF to document all failure      ║
 *  ║    modes, detection strategies, and test evidence.                   ║
 *  ║                                                                      ║
 *  ║  EV2.3.1  Brake Plausibility Check                                   ║
 *  ║    If mechanical brakes are actuated AND the APPS signals pedal      ║
 *  ║    travel equivalent to >25% desired motor torque OR >5 kW,         ║
 *  ║    whichever is lower, simultaneously for more than 500 ms,         ║
 *  ║    the commanded motor torque must be 0 Nm.                          ║
 *  ║                                                                      ║
 *  ║  EV2.3.2  Brake Plausibility Reset                                   ║
 *  ║    Torque must remain 0 Nm until APPS signals <5% pedal travel AND  ║
 *  ║    desired motor torque is 0 Nm, regardless of brake pedal state.   ║
 *  ║                                                                      ║
 *  ║  T6.3.1   Brake Light                                                ║
 *  ║    The brake light must be illuminated when:                         ║
 *  ║      (a) The hydraulic brake system is actuated, OR                  ║
 *  ║      (b) The regenerative braking system is actuated per T6.1.10,   ║
 *  ║      (c) Regen is actuated on accelerator release and deceleration   ║
 *  ║          exceeds 1 m/s² ± 0.3 m/s².                                 ║
 *  ║                                                                      ║
 *  ║  EV4.11.7 Ready-to-Drive Activation                                  ║
 *  ║    Transition to R2D mode must only be possible during actuation    ║
 *  ║    of the mechanical brakes AND a simultaneous dedicated additional ║
 *  ║    action (a dedicated start button is used here).                   ║
 *  ║                                                                      ║
 *  ║  EV4.12.1 Ready-to-Drive Sound                                       ║
 *  ║    The vehicle must emit a characteristic sound continuously for    ║
 *  ║    at least 1 s and a maximum of 3 s while entering R2D.           ║
 *  ╚══════════════════════════════════════════════════════════════════════╝
 *
 *  FUTURE TEAM MEMBERS – READ THIS BEFORE EDITING:
 *    • Every #define threshold has a FS rule number next to it in vcu_safety.h.
 *    • Change APPS_CONFLICT_TIMER_MS or BRAKE_PLAUSIBILITY_TIMER_MS only after
 *      verifying the new value still satisfies the rule (min/max constraints).
 *    • The brake plausibility latch (EV2.3.2) is intentional – it is NOT a bug
 *      that torque stays at zero even after releasing the brake pedal.
 *    • TIM3 is the SOLE property of this module. Do not start/stop TIM3 from
 *      any other task or ISR.
 ******************************************************************************
 */

/* Includes ----------------------------------------------------------------- */
#include "vcu_safety.h"
#include <string.h>
#include <math.h>
#include "task.h"

/* ============================================================================
 * GLOBAL INSTANCE DEFINITION
 * ========================================================================= */
volatile VcuSensorData_t vcu_data = {0};

/* ============================================================================
 * PRIVATE I2C / IMU HELPERS
 * ========================================================================= */

/**
 * @brief  Full I2C peripheral reset: DeInit (cycles the clock, kills BUSY
 *         flag, tears down DMA) then Init (rebuilds DMA linkage, re-enables
 *         EV/ER interrupts).  Must only be called from a task context because
 *         it uses vTaskDelay to let the bus settle.
 */
static void I2C_BusRecovery(void)
{
    HAL_I2C_DeInit(&hi2c1);
    vTaskDelay(pdMS_TO_TICKS(10));
    HAL_I2C_Init(&hi2c1);
}

/**
 * @brief  Attempt to configure MPU-6050 over blocking I2C writes.
 *
 * The I2C EV/ER interrupts are temporarily disabled around the blocking
 * writes to prevent the ISR and the polling loop from both handling the
 * same NACK simultaneously (an STM32F103 errata-class issue that leaves
 * the peripheral in a corrupted state).
 *
 * If any write fails the bus is recovered before returning so the caller
 * always gets a clean I2C state regardless of outcome.
 *
 * @return 1 if MPU responded and was configured, 0 if absent or faulted.
 */
static uint8_t MPU6050_TryInit(void)
{
    uint8_t data;
    HAL_StatusTypeDef status;

    /* Suppress I2C EV/ER ISRs so the blocking HAL driver is the sole
     * handler; without this, both the ISR and the polling loop attempt
     * to resolve the same NACK, corrupting the HAL state machine.       */
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);

    data   = 0x00;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1,
                                I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    if (status == HAL_OK)
    {
        data   = 0x07;
        status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_SMPLRT_DIV,
                                    I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    }

    if (status == HAL_OK)
    {
        data   = MPU6050_ACCEL_RANGE_2G;
        status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_ACCEL_CONFIG,
                                    I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    }

    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

    if (status != HAL_OK)
    {
        /* Clean up the bus so DMA reads can start cleanly on next attempt. */
        I2C_BusRecovery();
        return 0;
    }
    return 1;
}

/* ============================================================================
 * APPS PLAUSIBILITY LOGIC
 * ============================================================================
 *
 * WHY TWO SENSORS? (T11.8.5)
 *   FSUK T11.8.5 mandates at least two independent APPS for redundancy.
 *   Separate means they must not share supply or signal lines. If one sensor
 *   fails (open, short, or out of range — all failure modes per T11.9) the
 *   second will disagree by more than 10 pp, triggering a torque cut.
 *
 * WHY THE 100 ms GRACE PERIOD? (T11.8.8)
 *   Signal glitches, connector vibration, and ADC noise can cause brief
 *   transient disagreements. The 100 ms window prevents nuisance trips from
 *   short-duration noise while still cutting power on real sensor failures.
 *   T11.8.8 requires shutdown when implausibility persists for MORE THAN
 *   100 ms; this timer must never be increased beyond 100 ms.
 *
 * WHY INVERT APPS2? (INVERSE CHARACTERISTIC — T11.9)
 *   The second sensor is wired inverse to the first (val2 = 1 - normalised_raw)
 *   so that a wiring fault (open or short) on either sensor causes the two
 *   channels to read opposites (0% vs 100%) — guaranteeing the 10 pp threshold
 *   defined in T11.9 (implausibility due to out-of-range signals) is exceeded
 *   immediately, triggering the T11.8.8 safety cut. T11.9.7 requires the ESF
 *   to document these failure modes and the detection strategy used here.
 *
 * ========================================================================= */
void Process_APPS_Safety_Logic(void)
{
    /* Persistent state across calls (static = zero-initialised at boot). */
    static float    apps1_smooth      = 0.0f;
    static float    apps2_smooth      = 0.0f;
    static uint32_t apps_conflict_timer_start = 0;
    static uint8_t  conflict_detected  = 0;
    static uint8_t  brake_latch        = 0;

    /* ------------------------------------------------------------------
     * Persistent state for EV2.3.1 brake plausibility timer.
     * (NEW – original code had no timer; cut was instantaneous.)
     * ------------------------------------------------------------------ */
    static uint32_t brake_conflict_timer_start = 0;
    static uint8_t  brake_conflict_active       = 0;

    /* ================================================================
     * STEP 1 – MAP RAW ADC TO NORMALISED 0.0 – 1.0
     *
     * APPS1: direct characteristic – more pedal = higher ADC count.
     * APPS2: intended to be inverse characteristic (see rationale above),
     *        but the current harness has APPS2 wired direct as well
     *        (more pedal = higher ADC count, confirmed by bench injection).
     *        val2 is therefore computed directly, NOT inverted, until the
     *        harness is rewired to match the inverse-wiring rationale above.
     *
     * Both are clamped to [0, 1] to handle out-of-range ADC values
     * (e.g. sensor supply failure or broken wire).
     * ================================================================ */
    float raw1 = (float)vcu_data.adc_raw_apps1;
    float raw2 = (float)vcu_data.adc_raw_apps2;

    float val1 = (raw1 - (float)APPS1_MIN_ADC) /
                 (float)(APPS1_MAX_ADC - APPS1_MIN_ADC);

    float val2 = (raw2 - (float)APPS2_MIN_ADC) /
                 (float)(APPS2_MAX_ADC - APPS2_MIN_ADC);

    /* Clamp both channels. */
    if (val1 < 0.0f) val1 = 0.0f;
    if (val1 > 1.0f) val1 = 1.0f;
    if (val2 < 0.0f) val2 = 0.0f;
    if (val2 > 1.0f) val2 = 1.0f;

    /* ================================================================
     * STEP 2 – LOW-PASS FILTER (IIR first-order)
     *
     * Reduces ADC quantisation noise and pedal vibration without
     * introducing excessive latency.
     *   alpha = 0.2 → ~3 Hz cutoff at 10 ms sample interval.
     *
     * Equation: y[n] = α · x[n] + (1-α) · y[n-1]
     * ================================================================ */
    apps1_smooth = (APPS_FILTER_ALPHA * val1) + ((1.0f - APPS_FILTER_ALPHA) * apps1_smooth);
    apps2_smooth = (APPS_FILTER_ALPHA * val2) + ((1.0f - APPS_FILTER_ALPHA) * apps2_smooth);

    vcu_data.apps1_percent = apps1_smooth * 100.0f;
    vcu_data.apps2_percent = apps2_smooth * 100.0f;
    vcu_data.apps_percent  = (vcu_data.apps1_percent + vcu_data.apps2_percent) / 2.0f;

    /* ================================================================
     * STEP 3 – IMPLAUSIBILITY CHECK (Rules T11.8.9 / T11.8.8)
     *
     * T11.8.9: Implausibility is defined as a deviation of more than
     *          ten percentage points of pedal travel between any of
     *          the used APPSs, or any failure according to T11.9.
     *
     * T11.8.8: If implausibility persists for more than 100 ms, the
     *          power to the motor(s) must be immediately shut down.
     *
     * Algorithm:
     *   - Compute absolute deviation between both normalised channels.
     *   - On first out-of-range sample: record timestamp, set flag.
     *   - If deviation clears: reset timer and fault flag.
     *   - If deviation persists > APPS_CONFLICT_TIMER_MS (100 ms):
     *       → set apps_fault_active = 1, zero torque, illuminate LED.
     *       → RETURN immediately (skip all further checks).
     *   - Fault is cleared when deviation returns to within 10 pp.
     *     (Note: some interpretations require pedal release too –
     *      check with your scrutineer before modifying.)
     * ================================================================ */
    float deviation = fabsf(apps1_smooth - apps2_smooth);

    if (deviation > APPS_IMPLAUSIBILITY_THRESHOLD)
    {
        if (conflict_detected == 0)
        {
            /* First out-of-tolerance sample – start the 100 ms grace timer. */
            apps_conflict_timer_start = HAL_GetTick();
            conflict_detected         = 1;
        }
        else if ((HAL_GetTick() - apps_conflict_timer_start) > APPS_CONFLICT_TIMER_MS)
        {
            /*
             * Fault confirmed – 100 ms has elapsed with >10 pp deviation.
             * Rule T11.8.8: motor power must be immediately shut down.
             * Illuminate fault LED. The R2D supervisor will
             * detect apps_fault_active and pull DRIVE_ENABLE LOW immediately.
             */
            vcu_data.apps_fault_active = 1;
            //HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_SET);
            return;
        }
        /* else: within grace period – allow torque to continue. */
    }
    else
    {
        /* Deviation back within 10 % – clear fault. */
        conflict_detected          = 0;
        vcu_data.apps_fault_active = 0;
        //HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_RESET);
    }

    /* ================================================================
     * STEP 4 – BRAKE PLAUSIBILITY CHECK (Rules EV2.3.1 / EV2.3.2)
     *
     * EV2.3.1: The commanded motor torque must be 0 Nm if mechanical
     *          brakes are actuated AND the APPS signals pedal travel
     *          equivalent to >25% desired motor torque OR >5 kW,
     *          whichever is lower, at the same time, for longer than
     *          500 ms.
     *          NOTE: If the installed motor's power rating means that
     *          5 kW corresponds to a throttle position below 25%, the
     *          5 kW limit is the binding threshold. Verify this for the
     *          installed motor before assuming 25% is always the trip.
     *
     * EV2.3.2: The commanded motor torque must remain at 0 Nm until
     *          the APPS signals less than 5% pedal travel AND the
     *          desired motor torque is 0 Nm, regardless of whether the
     *          brakes are still actuated or not.
     *
     * WHY A 500 ms TIMER? (EV2.3.1)
     *   Hard braking combined with heel-toe or cadence-braking
     *   techniques can cause brief simultaneous pedal application.
     *   The 500 ms window prevents nuisance cuts from normal driving
     *   whilst still catching a genuine sensor fault or stuck throttle.
     *
     * WHY A LATCH? (EV2.3.2)
     *   If the brake plausibility was simply edge-triggered, a driver
     *   could release and re-press the brake to restore torque while
     *   the throttle is still stuck open. The latch forces the driver
     *   to visibly return the throttle to idle (and torque demand to
     *   0 Nm) before torque returns, making the fault obvious.
     * ================================================================ */
    float   avg_throttle  = vcu_data.apps_percent;
    uint8_t brake_is_hard = (vcu_data.adc_raw_pressure > HYDRAULIC_PRESS_THRESHOLD);

    if (brake_latch == 0)
    {
        /* --- Not currently latched; check if condition is developing. --- */
        if (brake_is_hard && (avg_throttle > BRAKE_PLAUSIBILITY_THRESHOLD))
        {
            if (brake_conflict_active == 0)
            {
                /*
                 * Both brake and throttle > 25 % just appeared.
                 * Start the 500 ms EV2.3.1 timer.
                 */
                brake_conflict_timer_start = HAL_GetTick();
                brake_conflict_active      = 1;
            }
            else if ((HAL_GetTick() - brake_conflict_timer_start) > BRAKE_PLAUSIBILITY_TIMER_MS)
            {
                /*
                 * Rule EV2.3.1 – condition has persisted for > 500 ms.
                 * Engage the latch: torque → 0, flag set for R2D supervisor.
                 */
                brake_latch                        = 1;
                vcu_data.brake_plausibility_active = 1;
                brake_conflict_active              = 0; /* reset timer state */
            }
            /* else: still within 500 ms grace period – allow torque. */
        }
        else
        {
            /* Condition cleared before timer expired – reset. */
            brake_conflict_active = 0;
        }
    }

    if (brake_latch == 1)
    {
        /*
         * Rule EV2.3.2 – Latched. The R2D supervisor holds DRIVE_ENABLE LOW.
         * Both conditions must be satisfied simultaneously to release the latch:
         *   (a) APPS signals less than 5% pedal travel (BRAKE_RESET_THRESHOLD), AND
         *   (b) Desired motor torque is 0 Nm.
         * Because the VCU does not command torque directly (the DTI manages its
         * own pedal map), condition (b) is implied when condition (a) is met —
         * a throttle reading below 5% means no torque is being requested.
         * If this module is extended to command torque explicitly, both
         * conditions must be checked independently before clearing the latch.
         */
        if (avg_throttle < BRAKE_RESET_THRESHOLD)
        {
            /* Throttle returned to near-idle – safe to release latch. */
            brake_latch                        = 0;
            vcu_data.brake_plausibility_active = 0;
        }
        else
        {
            /* Still above 5 % – remain latched. */
            return;
        }
    }
    /* All checks passed. No further action needed – the VCU does not send
     * torque commands. DRIVE_ENABLE state is managed by vR2DLogicTask.     */
}

/* ============================================================================
 * TASK 3: BRAKE LIGHT & PEDAL SAFETY CONTROLLER
 * ============================================================================
 *
 *  Execution rate: 100 Hz (10 ms period) – driven by DMA completion notify.
 *
 *  Rule T6.3.1 – Brake Light:
 *    The brake light must be illuminated if and only if one of:
 *    (a) The hydraulic brake system is actuated.
 *    (b) The regenerative braking system is actuated in accordance with T6.1.10.
 *    (c) The regenerative braking system is actuated on accelerator release
 *        and deceleration exceeds 1 m/s² ± 0.3 m/s² (~0.102 g nominal).
 *
 *  This implementation detects conditions (a) and (c) directly via the brake
 *  pressure ADC and IMU respectively. Condition (b) — T6.1.10 regen actuation
 *  — is subsumed by condition (c) in this architecture because the DTI manages
 *  regen internally; the VCU detects regen by its deceleration effect via IMU.
 *
 *  IMU calibration:
 *    The MPU-6050 Y-axis is used for longitudinal deceleration. On a flat
 *    surface at rest, the sensor reads ~0 g on Y (gravity on Z). However,
 *    the sensor may not be mounted perfectly flat, so we accumulate 100
 *    samples at boot to measure and subtract a Y-offset (tare).
 *    The car MUST be stationary on a flat surface during this phase.
 *    A 200 ms brake-light flash signals calibration completion.
 *
 * ========================================================================= */
void vBrakeLightTask(void *argument)
{
    uint8_t  dma_buffer[14];    /* MPU-6050: ACCEL_XOUT_H through GYRO_ZOUT_L  */
    static float    y_offset      = 0.0f;
    static uint8_t  is_calibrated = 0;
    static uint16_t cal_counter   = 0;
    static uint8_t  imu_ok        = 0;
    static uint8_t  imu_retry_ctr = 0;

    /* Attempt MPU-6050 init now that the scheduler is running.
     * If the MPU is absent this returns 0 and the bus is left clean.
     * Everything except IMU-based regen detection continues regardless. */
    imu_ok = MPU6050_TryInit();
    vcu_data.imu_available = imu_ok;

    /* Cooling outputs default to always-on. Toggle *_enable to 0 live via a
     * Live Expressions/watch view to force an output off without reflashing. */
    vcu_data.fan_battery_enable = COOLING_DEFAULT_ENABLE;
    vcu_data.fan_motor_enable   = COOLING_DEFAULT_ENABLE;
    vcu_data.pump_rl_enable     = COOLING_DEFAULT_ENABLE;

    for (;;)
    {
        /* ================================================================
         * A. ALWAYS: snapshot ADC and run safety checks.
         *
         *    These run unconditionally every 10 ms regardless of IMU
         *    state. Separating them from the I2C path is the key fix:
         *    a missing or faulted MPU-6050 must never block APPS
         *    plausibility checking or hydraulic brake detection.
         * ================================================================ */
        vcu_data.adc_raw_apps1    = adc_dma_buffer[0];
        vcu_data.adc_raw_apps2    = adc_dma_buffer[1];
        vcu_data.adc_raw_pressure = adc_dma_buffer[2];

        Process_APPS_Safety_Logic();

        /* ================================================================
         * B. OPTIONAL: MPU-6050 DMA read (skipped when IMU absent/faulted).
         *
         *    If the MPU is present, trigger a 14-byte DMA-backed I2C read.
         *    HAL_I2C_MemRxCpltCallback (main.c) notifies this task via
         *    vTaskNotifyGiveFromISR when the transfer completes.
         *    A 20 ms timeout covers one full 10 ms loop overrun before
         *    declaring the bus faulted.
         * ================================================================ */
        if (imu_ok)
        {
            if (HAL_I2C_Mem_Read_DMA(&hi2c1, MPU6050_ADDR,
                                      MPU6050_REG_ACCEL_XOUT_H,
                                      I2C_MEMADD_SIZE_8BIT,
                                      dma_buffer, 14) == HAL_OK)
            {
                if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)) > 0u)
                {
                    /* ------------------------------------------------
                     * C. IMU DATA EXTRACTION
                     *    dma_buffer layout (big-endian pairs):
                     *      [0-1]  ACCEL_XOUT
                     *      [2-3]  ACCEL_YOUT  ← longitudinal axis
                     *      [4-5]  ACCEL_ZOUT
                     *      [6-7]  TEMP_OUT
                     *      [8-15] GYRO_XYZ
                     * ----------------------------------------------- */
                    int16_t raw_y        = (int16_t)((dma_buffer[2] << 8) | dma_buffer[3]);
                    vcu_data.accel_y_raw = raw_y;
                    vcu_data.accel_y_g   = (float)raw_y / MPU6050_ACCEL_SENSITIVITY;

                    /* ------------------------------------------------
                     * D. BOOT CALIBRATION (tare Y-axis offset)
                     *    Averages 100 samples (~1 s at 10 ms period).
                     *    Car must be stationary on flat ground.
                     *    Flash at end = calibration done.
                     * ----------------------------------------------- */
                    if (is_calibrated == 0)
                    {
                        y_offset += vcu_data.accel_y_g;
                        if (++cal_counter >= 100)
                        {
                            y_offset      /= 100.0f;
                            is_calibrated  = 1;

                            /* Visual confirmation: 200 ms brake-light flash. */
                            HAL_GPIO_WritePin(BRAKE_LIGHT_GPIO_Port,
                                              BRAKE_LIGHT_Pin, GPIO_PIN_SET);
                            vTaskDelay(pdMS_TO_TICKS(200));
                            HAL_GPIO_WritePin(BRAKE_LIGHT_GPIO_Port,
                                              BRAKE_LIGHT_Pin, GPIO_PIN_RESET);
                        }
                    }
                    else
                    {
                        /* ------------------------------------------------
                         * E. APPLY TARE & LOW-PASS FILTER
                         *    alpha = 0.1 → ~1.6 Hz cutoff (heavy smoothing).
                         *    deceleration_g = |filtered_y| (always positive).
                         * ----------------------------------------------- */
                        float corrected_y = vcu_data.accel_y_g - y_offset;
                        vcu_data.accel_y_filtered =
                            (ACCEL_FILTER_ALPHA * corrected_y) +
                            ((1.0f - ACCEL_FILTER_ALPHA) * vcu_data.accel_y_filtered);
                        vcu_data.deceleration_g = fabsf(vcu_data.accel_y_filtered);
                    }
                }
                else
                {
                    /* DMA timeout – MPU stopped responding.
                     * Full DeInit+Init cycles the peripheral clock and
                     * clears any stuck BUSY flag (STM32F103 errata). */
                    imu_ok = 0;
                    vcu_data.imu_available = 0;
                    I2C_BusRecovery();
                    /* Discard any stale notification that may have arrived
                     * during recovery. */
                    ulTaskNotifyTake(pdTRUE, 0);
                }
            }
            else
            {
                /* HAL rejected the DMA start – bus or state fault. */
                imu_ok = 0;
                vcu_data.imu_available = 0;
                I2C_BusRecovery();
            }
        }
        else
        {
            /* ----------------------------------------------------------------
             * IMU is absent or faulted.  Retry MPU init every ~500 ms so the
             * system recovers automatically if the sensor is reconnected.
             * ---------------------------------------------------------------- */
            if (++imu_retry_ctr >= 50u)   /* 50 × 10 ms = 500 ms */
            {
                imu_retry_ctr = 0;
                if (MPU6050_TryInit())
                {
                    imu_ok = 1;
                    vcu_data.imu_available = 1;
                    /* Reset calibration so the new sensor gets a fresh tare. */
                    is_calibrated = 0;
                    cal_counter   = 0;
                    y_offset      = 0.0f;
                }
            }
        }

        /* ================================================================
         * F. BRAKE LIGHT DECISION  (Rule T6.3.1)
         *
         *  Hydraulic detection always works (independent of IMU).
         *  Regen/decel detection requires a calibrated IMU.
         *
         *  T6.3.1 requires illumination for any of:
         *    (a) Hydraulic brake actuated.
         *    (b) Regen braking actuated per T6.1.10.
         *    (c) Regen on accelerator release with decel >1 m/s²
         *        ±0.3 m/s² (0.071 g to 0.133 g; nominal 0.102 g).
         *  Conditions (b) and (c) are inferred from IMU deceleration
         *  while throttle is at idle (APPS below APPS_DEADZONE_PERCENT).
         * ================================================================ */
        uint8_t hydraulic_active =
            (vcu_data.adc_raw_pressure > HYDRAULIC_PRESS_THRESHOLD);

        uint8_t regen_active =
            vcu_data.imu_available && is_calibrated &&
            (vcu_data.apps_percent < APPS_DEADZONE_PERCENT) &&
            (vcu_data.deceleration_g > BRAKE_DECEL_THRESHOLD_G);

        if (hydraulic_active || regen_active)
        {
            HAL_GPIO_WritePin(BRAKE_LIGHT_GPIO_Port,
                              BRAKE_LIGHT_Pin, GPIO_PIN_SET);
            vcu_data.brake_light_active = 1;
            strcpy((char *)vcu_data.trigger_source,
                   hydraulic_active ? "HYDRAULIC" : "REGEN_DECEL");
        }
        else
        {
            HAL_GPIO_WritePin(BRAKE_LIGHT_GPIO_Port,
                              BRAKE_LIGHT_Pin, GPIO_PIN_RESET);
            vcu_data.brake_light_active = 0;
            strcpy((char *)vcu_data.trigger_source, "NONE");
        }

        /* ================================================================
         * G. COOLING OUTPUTS (FAN_BATTERY / FAN_MOTOR / PUMP_RL)
         *
         *  Always-on placeholder (no temperature control yet). Each output
         *  is gated only by its *_enable flag so it can be forced off live
         *  via a Live Expressions/watch view for bench testing without a
         *  reflash. *_active mirrors the actual GPIO state being driven.
         * ================================================================ */
        HAL_GPIO_WritePin(FAN_BATTERY_GPIO_Port, FAN_BATTERY_Pin,
                           vcu_data.fan_battery_enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
        vcu_data.fan_battery_active = vcu_data.fan_battery_enable;

        HAL_GPIO_WritePin(FAN_MOTOR_GPIO_Port, FAN_MOTOR_Pin,
                           vcu_data.fan_motor_enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
        vcu_data.fan_motor_active = vcu_data.fan_motor_enable;

        HAL_GPIO_WritePin(PUMP_RL_GPIO_Port, PUMP_RL_Pin,
                           vcu_data.pump_rl_enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
        vcu_data.pump_rl_active = vcu_data.pump_rl_enable;

        /* ================================================================
         * H. INDICATOR LEDs (PC13/14/15) — no debugger needed to read state.
         *
         *  APPS_FAULT_LED / BRAKE_FAULT_LED: direct mirrors of their fault
         *  flags, solid while active.
         *
         *  SYSTEM_STATUS_LED: single-LED status code —
         *    - Fast blink (~2.5 Hz) : a safety fault is active (APPS fault,
         *                            brake plausibility latch, or SDC open) —
         *                            DRIVE_ENABLE is being held/forced low.
         *    - Solid ON            : R2D active (driving), no fault.
         *    - Slow heartbeat (~0.5 Hz): firmware alive, standby, no fault.
         * ================================================================ */
        HAL_GPIO_WritePin(APPS_FAULT_LED_GPIO_Port, APPS_FAULT_LED_Pin,
                           vcu_data.apps_fault_active ? GPIO_PIN_SET : GPIO_PIN_RESET);

        HAL_GPIO_WritePin(BRAKE_FAULT_LED_GPIO_Port, BRAKE_FAULT_LED_Pin,
                           vcu_data.brake_plausibility_active ? GPIO_PIN_SET : GPIO_PIN_RESET);

        {
            static uint16_t status_led_counter = 0;
            uint8_t any_fault = vcu_data.apps_fault_active ||
                                 vcu_data.brake_plausibility_active ||
                                 vcu_data.shutdown_circuit_open;

            status_led_counter++;

            if (any_fault)
            {
                /* Fast blink: toggle every 20 loop iterations (10 ms each) = 2.5 Hz. */
                if ((status_led_counter % 20u) == 0u)
                {
                    HAL_GPIO_TogglePin(SYSTEM_STATUS_LED_GPIO_Port, SYSTEM_STATUS_LED_Pin);
                }
            }
            else if (vcu_data.ready_to_drive_active)
            {
                HAL_GPIO_WritePin(SYSTEM_STATUS_LED_GPIO_Port,
                                   SYSTEM_STATUS_LED_Pin, GPIO_PIN_SET);
            }
            else
            {
                /* Slow heartbeat: toggle every 100 loop iterations (10 ms each) = 0.5 Hz. */
                if ((status_led_counter % 100u) == 0u)
                {
                    HAL_GPIO_TogglePin(SYSTEM_STATUS_LED_GPIO_Port, SYSTEM_STATUS_LED_Pin);
                }
            }
        }

        /* 10 ms loop rate = 100 Hz. Sufficient for brake-light control. */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ============================================================================
 * TASK 4: READY-TO-DRIVE (R2D) SUPERVISOR
 * ============================================================================
 *
 *  Implements FSUK 2026 Rules EV4.11.7 and EV4.12.1.
 *
 *  STATE MACHINE OVERVIEW:
 *
 *   ┌────────────────────────────────────────────────────────────────────┐
 *   │                        STANDBY STATE                              │
 *   │  Drive Enable = LOW (inverter physically disabled)                │
 *   │  Waiting for: brake pressed AND start button pressed              │
 *   │                AND no APPS fault                                  │
 *   └──────────────────────────────┬─────────────────────────────────────┘
 *                                  │ Conditions met (EV4.11.7)
 *                                  ▼
 *   ┌────────────────────────────────────────────────────────────────────┐
 *   │                    RTD SOUND SEQUENCE (EV4.12.1)                  │
 *   │  Play 2 kHz tone for 2000 ms (within 1 s min, 3 s max rule)      │
 *   └──────────────────────────────┬─────────────────────────────────────┘
 *                                  │ Sound complete
 *                                  ▼
 *   ┌────────────────────────────────────────────────────────────────────┐
 *   │                        DRIVING STATE                              │
 *   │  Drive Enable = HIGH (inverter enabled)                           │
 *   │  Fault supervisor kills Drive Enable on ANY safety fault          │
 *   └────────────────────────────────────────────────────────────────────┘
 *
 *  BUZZER CONFIGURATION:
 *    vcu_data.buzzer_is_dc_mode = 0 → Passive piezo. TIM3 outputs a 50%
 *      duty-cycle square wave at 2 kHz. The piezo resonates at this frequency.
 *    vcu_data.buzzer_is_dc_mode = 1 → Active buzzer (internal oscillator).
 *      TIM3 outputs DC HIGH. The buzzer generates its own tone internally.
 *      Set ARR to RTD_BUZZER_PWM_PERIOD and duty to ARR+1 to saturate HIGH.
 *
 *  TIM3 OWNERSHIP:
 *    This task is the SOLE owner of TIM3. It sets ARR and CCR1 dynamically.
 *    The HAL initialises TIM3 with ARR=999 (1 kHz) and duty=0; the task
 *    reconfigures it to ARR=500 (2 kHz) only during the RTD sound window
 *    and silences it (duty=0) at all other times.
 *
 * ========================================================================= */
void vR2DLogicTask(void *argument)
{
    /*
     * Set to 1 for an active DC buzzer (most common in FSUK builds).
     * Set to 0 if using a passive piezo that requires a PWM tone.
     */
    vcu_data.testing_buzzer = BUZZER_TESTING; // change in vcu_saftey.h

    /* -----------------------------------------------------------------------
     * SAFE STATE ON STARTUP
     * Drive Enable is already LOW from GPIO init in main.c, but we set it
     * here again as a belt-and-suspenders measure. On any reset or watchdog
     * reboot this guarantees the inverter cannot be accidentally enabled.
     * --------------------------------------------------------------------- */
    HAL_GPIO_WritePin(DRIVE_ENABLE_GPIO_Port, DRIVE_ENABLE_Pin, GPIO_PIN_RESET);
    vcu_data.ready_to_drive_active = 0;

    /* Buzzer must be silent on startup. */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);

    for (;;)
    {
        /* -------------------------------------------------------------------
         * 1. READ INPUTS
         * ------------------------------------------------------------------ */
        uint8_t btn_pressed =
            (HAL_GPIO_ReadPin(RTD_BUTTON_GPIO_Port, RTD_BUTTON_Pin) == GPIO_PIN_SET);

        uint8_t brake_pressed =
            (vcu_data.adc_raw_pressure > HYDRAULIC_PRESS_THRESHOLD);

        /*
         * Rule EV4.11.8 – Read Shutdown Circuit sense pin.
         * SDC closed (normal) → upstream drives pin HIGH → sdc_closed = 1.
         * SDC open   (fault)  → pin floats → internal pull-DOWN pulls LOW
         *                     → sdc_closed = 0 → inverter disabled.
         * A broken sense wire also floats LOW via the pull-down — the VCU
         * treats this identically to a real SDC opening (fail-safe direction).
         */
        uint8_t sdc_closed =
            (HAL_GPIO_ReadPin(SDC_SENSE_GPIO_Port, SDC_SENSE_Pin) == GPIO_PIN_SET);
        vcu_data.shutdown_circuit_open = !sdc_closed;

        /* Expose raw button state for live-watch / telemetry debugging. */
        vcu_data.rtd_button_state = btn_pressed;

        /* -------------------------------------------------------------------
         * 2. FAULT SUPERVISOR – HIGHEST PRIORITY (checked every 20 ms loop)
         *
         *  Three independent faults can kill the inverter here:
         *
         *  (a) Rule EV4.11.8 – Shutdown Circuit opened:
         *        "The ready-to-drive mode must be left immediately when the
         *         shutdown circuit is opened."
         *        If the SDC sense pin reads LOW (circuit open OR wire broken),
         *        DRIVE_ENABLE is pulled LOW immediately. This is not debounced
         *        and has no grace period – the response must be instantaneous.
         *
         *  (b) Rules T11.8.9 / T11.8.8 – APPS implausibility:
         *        T11.8.9: >10 pp deviation between the two APPSs (or T11.9
         *        failure). T11.8.8: power shut down after > 100 ms persists.
         *        apps_fault_active flag set by Process_APPS_Safety_Logic.
         *
         *  (c) Rules EV2.3.1 / EV2.3.2 – Brake plausibility latch:
         *        Brake + throttle > 25% simultaneously for > 500 ms.
         *        brake_plausibility_active flag set by Process_APPS_Safety_Logic.
         *        Remains set until APPS drops below 5%.
         *
         *  This block runs BEFORE the state machine every loop iteration so
         *  that a fault detected during DRIVING causes an immediate transition
         *  to STANDBY with no possibility of the state machine re-enabling the
         *  inverter in the same cycle.
         * ------------------------------------------------------------------ */
        if (vcu_data.shutdown_circuit_open ||
            vcu_data.apps_fault_active     ||
            vcu_data.brake_plausibility_active)
        {
            if (vcu_data.ready_to_drive_active == 1)
            {
                /* Kill inverter immediately. */
                HAL_GPIO_WritePin(DRIVE_ENABLE_GPIO_Port,
                                  DRIVE_ENABLE_Pin, GPIO_PIN_RESET);
                vcu_data.ready_to_drive_active = 0;
            }
            /* Stay in this fault-holding loop until the fault is cleared.  */
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* -------------------------------------------------------------------
         * 3. STATE MACHINE
         * ------------------------------------------------------------------ */
        if (vcu_data.ready_to_drive_active == 0)
        {
            /* ════════════════════════ STANDBY ════════════════════════════ */

            /*
             * Rule EV4.11.7:
             * "The transition to R2D mode must only be possible during
             *  actuation of the mechanical brakes AND a simultaneous
             *  dedicated additional action."
             *
             * Both conditions must be true simultaneously.
             * Neither alone is sufficient (avoids accidental activation).
             */
            if (brake_pressed && btn_pressed)
            {
                /* -----------------------------------------------------------
                 * RTD SOUND SEQUENCE  (Rule EV4.12.1)
                 *
                 * "The vehicle must emit a characteristic sound continuously
                 *  for at least 1 s and a maximum of 3 s while entering R2D."
                 *
                 * We use exactly 2000 ms – compliant middle ground.
                 *
                 * TIM3 reconfigured here to 2 kHz (ARR = RTD_BUZZER_PWM_PERIOD):
                 *   72 MHz / (PSC+1=72) = 1 MHz tick
                 *   ARR = 500 → PWM frequency = 1 MHz / 500 = 2 kHz
                 * --------------------------------------------------------- */
            	HAL_GPIO_WritePin(SPEAKER_SDZ_GPIO_Port, SPEAKER_SDZ_Pin, RESET);
            	vTaskDelay(pdMS_TO_TICKS(5));
                __HAL_TIM_SET_AUTORELOAD(&htim3, RTD_SPEAKER_PWM_PERIOD);

                uint32_t duty;
                if (vcu_data.testing_buzzer)
                {
                    /*
                     * Active buzzer: saturate output HIGH.
                     * Setting CCR > ARR forces output permanently HIGH
                     * (100% duty) so the active buzzer's internal osc runs.
                     */
                    duty = RTD_SPEAKER_PWM_PERIOD + 1;
                }
                else
                {
                    /*
                     * Passive piezo: 50% duty square wave.
                     * This generates maximum acoustic output from a piezo
                     * resonator at its rated frequency (here 2 kHz).
                     */
                    duty = RTD_SPEAKER_PWM_PERIOD / 2;
                }
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty);

                /*
                 * Block this task for exactly RTD_SOUND_DURATION_MS.
                 * Using vTaskDelay here is correct – the fault supervisor
                 * will NOT run during this window. For a production system
                 * consider a shorter delay with repeated fault checks.
                 * RTD_SOUND_DURATION_MS = 2000 ms (EV4.12.1 compliant).
                 */
                vTaskDelay(pdMS_TO_TICKS(RTD_SOUND_DURATION_MS));

                /* Silence buzzer before enabling inverter. */
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
                HAL_GPIO_WritePin(SPEAKER_SDZ_GPIO_Port, SPEAKER_SDZ_Pin, SET);

                /* -----------------------------------------------------------
                 * ENABLE INVERTER
                 *
                 * EV4.11.6 defines ready-to-drive as the state in which the
                 * motor(s) will respond to APPS input. Pulling DRIVE_ENABLE
                 * HIGH here is what satisfies that definition — the vehicle
                 * now enters ready-to-drive mode as defined by EV4.11.6.
                 * The authorising gate (brake + button) was EV4.11.7 above.
                 *
                 * Drive Enable (PB15) pulled HIGH → DTI inverter enabled.
                 * The DTI manages its own torque curves and pedal mapping
                 * internally. The VCU's only authority is this pin.
                 * --------------------------------------------------------- */
                HAL_GPIO_WritePin(DRIVE_ENABLE_GPIO_Port,
                                  DRIVE_ENABLE_Pin, GPIO_PIN_SET);
                vcu_data.ready_to_drive_active = 1;
            }
            /* else: conditions not met – remain in standby silently. */
        }

        /*
         * ══════════════════════════ DRIVING ══════════════════════════════
         * DRIVE_ENABLE is HIGH. The DTI inverter is active and manages its
         * own torque output from its internal pedal inputs. The VCU has no
         * further role here except fault supervision at the top of this loop.
         * ══════════════════════════════════════════════════════════════════
         */

        /* 50 Hz supervisor loop (20 ms). */
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
