# IMU Calibration Flash Persistence — Implementation Plan

## The Problem

The MPU-6050 tare (`y_offset`) is currently recalculated from scratch on every boot by
accumulating 100 IMU samples (~1 second). The car must be stationary and flat during that window.
In competition, marshals may power the VCU on while the car's nose is raised to test the regen
brake light. The tare then captures a tilted angle as "zero", permanently biasing the deceleration
reading for that session. The only fix is a restart with the car flat — not always practical.

The solution is to **write the calibration offset to flash when it is first computed**, and
**read it back on every subsequent boot**. The car only needs to be calibrated once per
mounting session. Power cycles after that are instant — no wait, no ritual.

---

## Device Facts (Confirmed from Linker Script)

- **Device:** STM32F103C8Tx
- **Flash:** 64 KB total, starting at `0x08000000`
- **Page size:** 1 KB (0x400 bytes)
- **Pages:** 64 total (page 0 at `0x08000000` … page 63 at `0x0800FC00`)
- **Reserved calibration page:** Page 63 — `0x0800FC00` to `0x0800FFFF`

---

## Storage Layout

Only 12 bytes are needed on that 1 KB page:

```
Offset  Size   Field          Description
──────  ─────  ─────────────  ──────────────────────────────────────────────────
+0      4 B    magic          0xCAFEF103  ← sentinel, unique to this project
+4      4 B    y_offset_bits  the float stored as raw IEEE-754 bit pattern
+8      4 B    checksum       magic XOR y_offset_bits
```

The remaining ~1012 bytes of the page are unused (0xFF from erase).

### Why a magic number?

On a brand-new chip (or after a full flash erase during programming), the page is all `0xFF`.
Without the magic check, `0xFFFFFFFF` would be interpreted as a valid offset. The magic sentinel
ensures that if the page has never been written, `Cal_Load` returns "no data" and the normal
100-sample accumulation runs instead.

### Why a checksum?

If power is lost mid-write (e.g., during the ~40 ms erase), the page could be partially
programmed — magic written but `y_offset_bits` still `0xFF`. The XOR checksum catches this:
`magic ^ 0xFFFFFFFF ≠ 0xFFFFFFFF` (the stored checksum word), so the record is rejected and the
fallback auto-calibration runs. Safe.

---

## The Two Functions

### `Cal_Load(float *out)` → uint8_t

Reads the record from flash. Flash is memory-mapped on STM32 — you can just cast the page address
to a struct pointer and read normally, no unlock needed.

```
Steps:
  1. Cast 0x0800FC00 to a pointer to CalRecord_t.
  2. Check magic == 0xCAFEF103. If not → return 0.
  3. Recompute checksum = magic XOR y_offset_bits. If mismatch → return 0.
  4. memcpy y_offset_bits into *out as a float. Return 1.
```

The `memcpy` for the float is important. Reading a `uint32_t` and then casting directly to
`float*` is undefined behaviour in C (strict aliasing violation). `memcpy` is the standards-
compliant way to reinterpret bytes and GCC compiles it to a single register move at -O2.

### `Cal_Save(float y_offset)`

Erases the calibration page and writes a new record.

```
Steps:
  1. memcpy y_offset bytes into a uint32_t (same aliasing reason as above).
  2. HAL_FLASH_Unlock() — required before any write; flash is write-protected by default.
  3. HAL_FLASHEx_Erase() — erase page 63 (1 KB). Takes ~40 ms. CPU stalls here.
  4. HAL_FLASH_Program(WORD, addr+0,  magic)
     HAL_FLASH_Program(WORD, addr+4,  raw_float_bits)
     HAL_FLASH_Program(WORD, addr+8,  magic XOR raw_float_bits)
  5. HAL_FLASH_Lock() — re-locks flash.
```

`FLASH_TYPEPROGRAM_WORD` programs 32 bits (two half-words) in one call, which is fine on
STM32F103 medium-density. You must write to erased (0xFF) cells — you cannot overwrite a
previously programmed word without erasing the page first, which is why the erase comes before
the three writes.

---

## Integration into `vBrakeLightTask`

There are two touch points inside the task:

### 1. At task start, after `MPU6050_TryInit()`

```
imu_ok = MPU6050_TryInit();
vcu_data.imu_available = imu_ok;

if (imu_ok)
{
    if (Cal_Load(&y_offset))
    {
        is_calibrated = 1;
        // No 100-sample wait needed — blink brake light briefly to confirm
    }
}
```

If `Cal_Load` succeeds, `is_calibrated` is set to 1 immediately and the loop skips
the accumulation phase entirely. The car is ready for testing as soon as the IMU init
succeeds — typically within 2–3 seconds of power-on.

The optional brief brake light blink here would signal to the team "loaded from flash,
calibration skipped". Different from the calibration-complete flash (which means "just
calibrated fresh"). Worth distinguishing in practice.

### 2. When the 100-sample accumulation completes

```
y_offset     /= 100.0f;
is_calibrated = 1;
Cal_Save(y_offset);         ← add this line

// ... existing 200 ms brake light flash ...
```

`Cal_Save` is called once, synchronously, right after the average is computed. The 40 ms
stall during erase is invisible to the driver — the car is stationary and the next action
is the 200 ms brake light confirmation flash anyway.

---

## Mandatory Linker Script Change

**This is the only change that will cause trouble if skipped.**

Without it, the linker is free to place constants or string literals at `0x0800FC00`.
When `Cal_Save` erases the page, it destroys that data. The program could then crash or
produce wrong behaviour silently.

**File:** `STM32F103C8TX_FLASH.ld`

Change this line:

```
FLASH (rx) : ORIGIN = 0x8000000, LENGTH = 64K
```

To:

```
FLASH (rx) : ORIGIN = 0x8000000, LENGTH = 63K
```

This tells the linker the usable flash is 63 KB. Page 63 becomes invisible to it.
The calibration page sits safely above the linker's ceiling.

**Note:** If the linker reports that 63 KB is not enough for the program, you are out of
space and need to reduce code size before implementing this. Currently the project uses
well under 63 KB so there is no issue.

---

## Forced Recalibration (Recommended Addition)

Store the saved calibration is permanent — it survives every power cycle until deliberately
overwritten. To allow the team to trigger a fresh calibration without touching code:

**Suggested trigger:** Hold the RTD button for ≥ 3 seconds during the first 5 seconds after
boot (before `vTaskStartScheduler` or in the first few loop iterations). If detected, skip
`Cal_Load` and proceed with the 100-sample accumulation as normal. The new result overwrites
flash at completion.

This gives you:
- Normal boot: instant calibration from flash
- Deliberate recal: hold button 3 s → car must be flat → new tare → saved to flash

No code changes needed to the calibration math itself — just gate `Cal_Load` on whether the
button was held.

---

## The ~40 ms CPU Stall — Will It Cause Problems?

On STM32F103, while a flash page erase or word program is in progress, **no code can execute
from flash**. The CPU stalls until the operation completes. This means:

- FreeRTOS tick timer interrupt fires but the CPU cannot service it → the tick is delayed.
- All other task timings slip by up to 40 ms.
- The DMA (ADC, I2C) continue running in hardware — they are not affected.
- The RTOS resumes normally immediately after the write completes.

**Is this a problem?** No, for three reasons:

1. `Cal_Save` is only called once per calibration, which only runs when the car is
   **stationary** and **before R2D is active**. No safety-critical timing matters here.
2. 40 ms of tick slip means one or two task cycles are skipped. When the scheduler resumes,
   it catches up immediately. No state is lost.
3. There is no hardware watchdog (IWDG) configured in this project, so no reset risk.

If a watchdog is ever added later, the refresh must be called just before `Cal_Save` and the
watchdog timeout must be set to > 60 ms to cover the erase window.

---

## Pros and Cons

| | |
|---|---|
| **Pro** | Calibration survives all power cycles. Competition nose-lift test works correctly on every boot after initial setup. |
| **Pro** | Zero driver action required on normal boot. |
| **Pro** | Fallback to auto-calibrate is automatic if flash is blank or corrupt. |
| **Pro** | 12 bytes on a 1 KB page. Trivially small. |
| **Pro** | Flash rated for ~10,000 erase cycles. Writing once per test day for a full season ≈ ~100 writes. Never a concern. |
| **Con** | Linker script must be manually edited. If skipped, flash corruption is possible. |
| **Con** | 40 ms CPU stall at calibration time (harmless but worth knowing about). |
| **Con** | If the sensor is physically repositioned between events, the stored calibration is wrong. Team must know to trigger a recalibration. |
| **Con** | The stored float has no timestamp. You cannot tell from the record when it was written. |

---

## Files to Change Summary

| File | Change |
|---|---|
| `STM32F103C8TX_FLASH.ld` | `LENGTH = 64K` → `LENGTH = 63K` |
| `Core/Src/vcu_safety.c` | Add `#define CAL_FLASH_PAGE_ADDR`, `#define CAL_MAGIC`, `CalRecord_t`, `Cal_Load()`, `Cal_Save()` as private static items above the I2C helpers section |
| `Core/Src/vcu_safety.c` | In `vBrakeLightTask`, after `MPU6050_TryInit()`: call `Cal_Load` and set `is_calibrated = 1` if it succeeds |
| `Core/Src/vcu_safety.c` | In `vBrakeLightTask`, after `y_offset /= 100.0f`: call `Cal_Save(y_offset)` before the brake light flash |
| `Core/Inc/vcu_safety.h` | No changes needed — `Cal_Load` and `Cal_Save` are private to the `.c` file |
