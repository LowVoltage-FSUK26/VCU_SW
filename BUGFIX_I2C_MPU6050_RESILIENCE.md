# Bug Report & Fix Guide: MPU-6050 I2C Resilience

## Context

The VCU runs FreeRTOS on an STM32F103. The MPU-6050 IMU is connected over I2C (DMA-backed) and is
read inside `vBrakeLightTask` at 100 Hz. The IMU is used to detect regenerative deceleration for
the brake light (Rule T6.3.1(c)). The same task also reads the ADC (APPS + brake pressure) and
runs all APPS plausibility safety logic.

**Observed symptoms before the fix:**

| Scenario | Symptom |
|---|---|
| Power on **without** MPU-6050 wired | `uwTick` freezes at 3, `vcu_data` stuck at defaults. Nothing works. Reconnecting MPU and restarting is the only recovery. |
| Power on **with** MPU-6050, then **disconnect** mid-run | Everything freezes. Reconnecting the MPU recovers it automatically after a moment. |

---

## Background: How Cortex-M Interrupt Priority Works

On STM32 (ARM Cortex-M), **lower priority number = higher actual priority**. This is the opposite
of what most people expect.

- Priority **0** = highest possible (preempts everything).
- Priority **5** = lower than 0, 1, 2, 3, 4.

FreeRTOS on STM32 defines a constant called `configMAX_SYSCALL_INTERRUPT_PRIORITY` (typically set
to **5** in this project). The rule is:

- Any ISR that calls a FreeRTOS API function ending in `FromISR` (e.g., `vTaskNotifyGiveFromISR`)
  **must** have a priority number **≥ configMAX_SYSCALL_INTERRUPT_PRIORITY** (i.e., numerically ≥ 5,
  meaning equal or lower actual priority).
- ISRs with priority number **< 5** (i.e., 0, 1, 2, 3, 4) are so high that FreeRTOS cannot mask
  them during critical sections. If they touch FreeRTOS data structures, they corrupt the kernel.

This matters for understanding Bug 3 below.

---

## Bug 1 — ADC and APPS Safety Logic Were Gated Behind I2C Success

### What was wrong

Inside `vBrakeLightTask`, the entire body of useful work — ADC snapshot, `Process_APPS_Safety_Logic()`,
and the brake light GPIO — was nested *inside* the block that only runs after the DMA I2C read
successfully completes:

```c
// BEFORE (broken structure)
if (HAL_I2C_Mem_Read_DMA(&hi2c1, ...) == HAL_OK)
{
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)) == pdTRUE)
    {
        vcu_data.adc_raw_apps1    = adc_dma_buffer[0];  // ← only runs if DMA succeeded
        vcu_data.adc_raw_apps2    = adc_dma_buffer[1];
        vcu_data.adc_raw_pressure = adc_dma_buffer[2];

        Process_APPS_Safety_Logic();  // ← only runs if DMA succeeded

        // ... brake light logic ...  // ← only runs if DMA succeeded
    }
    else
    {
        HAL_I2C_Init(&hi2c1);  // timeout recovery
    }
}
else
{
    HAL_I2C_Init(&hi2c1);  // error recovery
}
```

If the MPU-6050 is absent, the DMA either never starts or never completes. The task's only job
then becomes repeatedly resetting the I2C. `vcu_data` never updates. `adc_raw_apps1` stays 0.
`Process_APPS_Safety_Logic()` never runs. The R2D task reads stale values.

This is why `uwTick` appeared stuck — the HAL timebase (TIM1) was actually running fine, but
nothing was writing to `vcu_data`, making the debugger's live expression window look frozen.

### The fix

Move the ADC snapshot and `Process_APPS_Safety_Logic()` to the **top of the loop**, unconditionally,
before any I2C code is touched:

```c
// AFTER (fixed structure)
for (;;)
{
    // ALWAYS runs — no dependency on IMU whatsoever
    vcu_data.adc_raw_apps1    = adc_dma_buffer[0];
    vcu_data.adc_raw_apps2    = adc_dma_buffer[1];
    vcu_data.adc_raw_pressure = adc_dma_buffer[2];
    Process_APPS_Safety_Logic();

    // OPTIONAL — only attempted if IMU is known to be present
    if (imu_ok)
    {
        // ... DMA read + process IMU data ...
    }

    // Brake light decision (hydraulic always works; regen only if IMU calibrated)
    uint8_t hydraulic_active = (vcu_data.adc_raw_pressure > HYDRAULIC_PRESS_THRESHOLD);
    uint8_t regen_active = vcu_data.imu_available && is_calibrated && ...;
    // ...

    vTaskDelay(pdMS_TO_TICKS(10));
}
```

**Why this works:** The ADC runs on DMA in circular mode, completely independently of I2C. It is
always filling `adc_dma_buffer`. Snapshotting it and running APPS logic has never had any
dependency on the IMU; they were just accidentally coupled by code structure. Separating them
means a failed or missing MPU-6050 degrades gracefully: regen brake light detection is lost, but
hydraulic brake detection, APPS plausibility, and R2D logic all continue normally.

---

## Bug 2 — Pre-Scheduler Blocking I2C Writes Conflicted With Enabled I2C Interrupts

### What was wrong

In `main.c`, before `vTaskStartScheduler()`:

```c
// main.c (before fix)
MPU6050_Init();     // blocking I2C writes called here
HAL_ADC_Start_DMA(...);
vTaskStartScheduler();
```

And `MPU6050_Init()` in `vcu_safety.c` used plain blocking HAL calls:

```c
void MPU6050_Init(void)
{
    uint8_t data = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);  // blocking
    // ...two more blocking writes...
}
```

The problem: `MX_I2C1_Init()` runs before this and calls `HAL_I2C_Init()`, which in turn calls
`HAL_I2C_MspInit()`. Inside `HAL_I2C_MspInit()`, both `I2C1_EV_IRQn` and `I2C1_ER_IRQn` are
**already enabled** before `MPU6050_Init()` is called.

When `HAL_I2C_Mem_Write` runs in blocking (polling) mode and the MPU is absent:
1. The I2C peripheral sends a START + address byte.
2. It gets a NACK (no device on the bus).
3. The **ER interrupt fires** (priority 0) and `HAL_I2C_ER_IRQHandler` runs — it handles the
   NACK and changes the HAL state machine.
4. **Simultaneously**, the blocking polling loop inside `HAL_I2C_Mem_Write` also sees the NACK
   flag and tries to handle it too.
5. Both handlers race to generate a STOP condition and reset the state. The HAL state machine
   ends up in an undefined state. The hardware I2C BUSY flag can get permanently stuck.

After this, when `vBrakeLightTask` starts and calls `HAL_I2C_Mem_Read_DMA()`, the peripheral is
in a broken state. The `HAL_I2C_Init` recovery call the task uses (see Bug 3 below) is not
strong enough to fix it, so the task loops forever failing to read the IMU.

This only affects scenario 1 (no MPU at boot) because in scenario 2 the MPU was present during
boot, so all three writes succeeded cleanly and the I2C was never corrupted.

### The fix

Two changes:

**1. Remove `MPU6050_Init()` from `main.c`.**

```c
// main.c (after fix) — removed:
//   MPU6050_Init();
HAL_ADC_Start_DMA(...);
vTaskStartScheduler();
```

There is no reason to initialize the MPU before the scheduler. The task can do it. Moving this
into the task context also means we can use `vTaskDelay` for bus recovery (see below).

**2. Replace `MPU6050_Init()` with a private `MPU6050_TryInit()` that disables the I2C interrupts
around the blocking writes.**

```c
// vcu_safety.c (after fix)
static uint8_t MPU6050_TryInit(void)
{
    uint8_t data;
    HAL_StatusTypeDef status;

    // Disable EV/ER interrupts so only the blocking polling path handles NACKs.
    // Without this, the ISR and the polling loop both try to handle the same
    // NACK simultaneously, corrupting the HAL state machine.
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);

    data   = 0x00;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1,
                                I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    if (status == HAL_OK) {
        data   = 0x07;
        status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_SMPLRT_DIV,
                                    I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    }
    if (status == HAL_OK) {
        data   = MPU6050_ACCEL_RANGE_2G;
        status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_ACCEL_CONFIG,
                                    I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
    }

    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

    if (status != HAL_OK) {
        I2C_BusRecovery();  // clean up before returning
        return 0;
    }
    return 1;
}
```

**Why this works:** By temporarily silencing the EV/ER ISRs, the blocking polling mode is the
sole handler of the NACK. It generates a clean STOP, resets the state, and returns `HAL_ERROR`.
No double-handling, no corrupted state. If the MPU is absent, `MPU6050_TryInit` returns 0 and
the bus is left clean for future retry attempts.

---

## Bug 3 — I2C Recovery Used `HAL_I2C_Init` Alone (Not Enough)

### What was wrong

Both error branches in the original `vBrakeLightTask` called:

```c
HAL_I2C_Init(&hi2c1);
```

`HAL_I2C_Init` reinitializes the HAL software state but does **not** cycle the peripheral clock.
On the STM32F103, there is a well-documented silicon errata where the I2C hardware BUSY flag can
get stuck set even after an error is cleared in software. If BUSY is stuck, every subsequent call
to `HAL_I2C_Mem_Read_DMA` returns `HAL_BUSY` immediately, and the bus never recovers.

`HAL_I2C_DeInit` is needed first, because it calls `HAL_I2C_MspDeInit`, which:
- Calls `__HAL_RCC_I2C1_CLK_DISABLE()` — turns off the peripheral clock entirely.
- Calls `HAL_DMA_DeInit(hi2c->hdmarx)` — stops and de-links the DMA channel.
- Calls `HAL_NVIC_DisableIRQ(I2C1_EV_IRQn / ER_IRQn)` — disables interrupts.

After the clock is cycled off and back on, the hardware BUSY flag is guaranteed to clear. Then
`HAL_I2C_Init` + `HAL_I2C_MspInit` rebuilds everything from scratch: re-links DMA, re-enables
interrupts, re-configures the peripheral registers.

This explains the asymmetry between scenario 1 and scenario 2:

- **Scenario 2 (mid-run disconnect):** The I2C peripheral was in a healthy state when the MPU
  was removed. The BUSY flag was not stuck. A plain `HAL_I2C_Init` was enough to restart the
  peripheral, which is why reconnecting the MPU eventually worked.
- **Scenario 1 (no MPU at boot):** The pre-scheduler blocking writes (Bug 2) left the peripheral
  in a corrupted state with BUSY stuck. `HAL_I2C_Init` alone could not fix this. Nothing ever
  recovered.

### The fix

Add a dedicated `I2C_BusRecovery()` function that does DeInit → settle delay → Init:

```c
// vcu_safety.c (after fix)
static void I2C_BusRecovery(void)
{
    HAL_I2C_DeInit(&hi2c1);       // cycles the peripheral clock; clears BUSY
    vTaskDelay(pdMS_TO_TICKS(10)); // let the bus settle (must be in task context)
    HAL_I2C_Init(&hi2c1);         // rebuilds DMA linkage + re-enables IRQs
}
```

Replace both `HAL_I2C_Init(&hi2c1)` calls in the error paths with `I2C_BusRecovery()`.

> **Note:** `vTaskDelay` requires the FreeRTOS scheduler to be running. This function must only
> be called from a task (not from an ISR or from `main()` before `vTaskStartScheduler()`). Since
> it is only called from `vBrakeLightTask` and from `MPU6050_TryInit` (which is itself only called
> from the task), this is satisfied.

---

## Bug 4 — No Automatic Retry When MPU Is Absent at Boot

### What was wrong

Even if all the other bugs were fixed, if the MPU was absent at boot the system would simply
never attempt to initialize it again. There was no retry mechanism.

### The fix

When `imu_ok == 0`, increment a counter each loop iteration and call `MPU6050_TryInit()` every
50 iterations (~500 ms). If it succeeds, reset the calibration state and bring the IMU online:

```c
// vcu_safety.c — inside vBrakeLightTask, in the else (imu_ok == 0) branch
static uint8_t imu_retry_ctr = 0;
if (++imu_retry_ctr >= 50u)   // 50 × 10 ms = 500 ms
{
    imu_retry_ctr = 0;
    if (MPU6050_TryInit())
    {
        imu_ok = 1;
        vcu_data.imu_available = 1;
        // Reset calibration — new sensor needs a fresh tare
        is_calibrated = 0;
        cal_counter   = 0;
        y_offset      = 0.0f;
    }
}
```

This also handles the "connected mid-run after boot-without-MPU" case that previously required
a hard restart.

---

## Additional Issue — I2C Interrupt Priorities Outside FreeRTOS Safe Range

### What is wrong (not yet fixed in code — requires .ioc change)

In `stm32f1xx_hal_msp.c` (auto-generated by CubeIDE, do not edit manually):

```c
HAL_NVIC_SetPriority(I2C1_EV_IRQn, 0, 0);  // ← priority 0 = highest possible
HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
HAL_NVIC_SetPriority(I2C1_ER_IRQn, 0, 0);  // ← priority 0 = highest possible
HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
```

On Cortex-M, **lower number = higher actual priority**. Priority 0 is the highest possible.
FreeRTOS defines `configMAX_SYSCALL_INTERRUPT_PRIORITY` (typically **5** in this project).

FreeRTOS's critical sections work by masking all interrupts with priority **≥ 5** (numerically ≥ 5
= lower actual priority). Interrupts at priority 0–4 are **not maskable** by FreeRTOS and can
preempt the kernel mid-operation.

The I2C1_EV and I2C1_ER ISRs do not directly call FreeRTOS API, so this is not currently
crashing the system. But they can preempt the FreeRTOS kernel while it is in a critical section
modifying internal data structures, which is undefined behaviour and a latent source of hard-to-
reproduce bugs.

The `vTaskNotifyGiveFromISR` call (in `HAL_I2C_MemRxCpltCallback`) is triggered from the DMA
interrupt (DMA1_Channel7_IRQn, priority 5), which IS within the safe range. So the most dangerous
part is already correct — but the I2C EV/ER priorities should still be fixed.

### How to fix (in CubeIDE .ioc file)

1. Open `VCU_SW.ioc` in CubeIDE.
2. Go to **Pinout & Configuration → System Core → NVIC**.
3. Find `I2C1 event interrupt` and `I2C1 error interrupt`.
4. Set both preemption priorities to **5** (or higher number, e.g. 6 — but not lower than 5).
5. Save the `.ioc` and let CubeIDE regenerate `stm32f1xx_hal_msp.c`.

> Remember: on Cortex-M, "higher priority number" in the NVIC table = "lower actual hardware
> priority" = "safe for FreeRTOS to mask". A priority of 5 means the interrupt can be masked
> during FreeRTOS critical sections, which is what you want.

---

## Summary of All Changes Made

| File | Change | Reason |
|---|---|---|
| `Core/Src/main.c` | Removed `MPU6050_Init()` call before scheduler | Prevents blocking writes conflicting with enabled I2C ISRs (Bug 2) |
| `Core/Inc/vcu_safety.h` | Removed `MPU6050_Init()` prototype | Function is now private to `vcu_safety.c` |
| `Core/Inc/vcu_safety.h` | Added `uint8_t imu_available` to `VcuSensorData_t` | Lets the rest of the system and debugger observe IMU health |
| `Core/Src/vcu_safety.c` | Replaced `MPU6050_Init()` with `static MPU6050_TryInit()` returning `uint8_t` | Disables I2C ISRs around blocking writes; checks return values; returns pass/fail (Bug 2) |
| `Core/Src/vcu_safety.c` | Added `static I2C_BusRecovery()` | DeInit+Init cycles the peripheral clock to clear stuck BUSY flag (Bug 3) |
| `Core/Src/vcu_safety.c` | Moved ADC snapshot + `Process_APPS_Safety_Logic()` to top of task loop | Decouples safety-critical logic from IMU availability (Bug 1) |
| `Core/Src/vcu_safety.c` | Added `imu_ok` tracking + 500 ms retry loop | Auto-recovery when MPU reconnected or powered on late (Bug 4) |
| `Core/Src/vcu_safety.c` | `regen_active` now gated on `imu_available && is_calibrated` | Prevents false regen brake light when IMU is absent |
| `.ioc` / NVIC config | (Pending) Raise I2C1_EV and I2C1_ER priorities to ≥ 5 | Puts them inside FreeRTOS safe range (Additional Issue) |

---

## Testing Checklist

After applying these fixes, verify each scenario:

- [ ] **Boot without MPU-6050:** `uwTick` increments normally. `vcu_data.adc_raw_apps1/2` update
  when pedals are moved. `vcu_data.imu_available` reads 0. Brake light activates on hydraulic
  pressure. R2D sequence works normally.
- [ ] **Connect MPU after boot without MPU:** Within ~500 ms of connection, `vcu_data.imu_available`
  goes to 1. Calibration flash occurs. Regen brake light detection activates.
- [ ] **Boot with MPU, then disconnect mid-run:** `uwTick` continues. ADC/APPS updates continue.
  `vcu_data.imu_available` goes to 0 within one 20 ms DMA timeout cycle. System keeps running.
- [ ] **Reconnect MPU mid-run:** Within ~500 ms, `vcu_data.imu_available` goes back to 1.
  Calibration re-runs. System fully restored, no restart required.
- [ ] **Normal operation (MPU always present):** No regression — behavior identical to before.
