# Spec Conflicts and Resolutions

This file records places where the emulator's modeled behavior once disagreed
with the reference documentation, plus the outcome. Each entry names the
asserting test so the resolution stays checked in CI.

Statuses: **resolved** (model and tests now match the spec citation),
**clarified** (no model change; a test or comment was corrected).

## Resolved conflicts

### FLASH ACR LATENCY is 4 bits wide

- **Spec:** RM0440 §3.7.1: FLASH_ACR LATENCY is bits 3:0 (values 0-15).
- **History:** the model masked LATENCY to 3 bits and reported `0x00040707`
  for an all-ones ACR write.
- **Now:** the full 4-bit field is stored (`0x0004070F`); the wait-state
  requirement is checked against the range-dependent table in
  `FlashWaitStateTableMatchesDatasheet`.
- **Asserted by:** `FlashPeripheralTest.AcrMasksWritesAndClearsCacheResetPulses`.

### FLASH DBG_SWEN is software-writable

- **Spec:** RM0440 §3.7.1: DBG_SWEN (ACR bit 18) is read-write, reset 1.
- **History:** the model treated bit 18 as sticky (`0x00040000` survived a
  zero word write).
- **Now:** a zero word write clears DBG_SWEN along with the other writable bits.
- **Asserted by:** `FlashPeripheralTest.AcrMasksWritesAndClearsCacheResetPulses`.

### RCC HSION/HSIRDY are hardware-enforced while HSI is the system clock

- **Spec:** RM0440 §7.4.1: HSION is forced while HSI16 is SYSCLK directly or
  indirectly, and HSIRDY follows.
- **History:** the model cleared HSION/HSIRDY on any CR write.
- **Now:** clearing HSION is ignored while HSI16 is selected; HSE and PLL
  remain ordinary software enables.
- **Asserted by:** `PeripheralTest.RccReadyFlagsMirrorEnableAndHonorAbsentHse`,
  `RccClockTest.LegacyReadyFlagsMirrorEnableBits`.

### RCC SWS reflects the clock actually used

- **Spec:** RM0440 §7.4.3: SWS is hardware-driven; with no HSE the switch
  cannot complete, so SWS stays 01 (HSI16).
- **History:** the model reported SWS=10 (`0x08`) on the failed switch.
- **Now:** SWS tracks the active clock (`0x04` for the forced HSI16 case).
- **Asserted by:** `PeripheralTest.RccSysclkPllCalculationIsExplicitlyPermissive`.

### PWR VOSF observes the regulator transition delay

- **Spec:** RM0440 §6.4.1: VOSF stays set until the regulator reaches the
  requested range.
- **History:** the model completed every VOS change immediately.
- **Now:** a configurable scaling delay holds VOSF (default: immediate when
  no delay is configured).
- **Asserted by:** `PeripheralTest.PwrVoltageScalingFlagTracksRegulatorTiming`.

## Clarified (no model change)

### WWDG prescaler field in `WwdgEarlyWakeupPrecedesResetAndClears`

- The test programs CFR `0x20 | (1 << 7) | (1 << 9)` (W=0x20, EWI set) and
  the comment claimed `WDGTB=/2`. The programmed prescaler field actually
  selects index 0 (`/1`): `WwdgPeripheral` reads the prescaler from CFR bits
  13:11 per the STM32G474 CMSIS definitions (`WWDG_CFR_WDGTB_Pos = 11`), and
  bits 13:11 of the programmed value are 0. The asserted 256 us tick
  (`4096 * 1 / 16 MHz`) matches the `/1` path.
- **Action taken:** comment corrected to `WDGTB=0 (/1)`; no model change.

### cpu_step PKHBT expectation (historical note, removed)

- An old expectation (`0xAAAA6780`) for `PKHBT r6, r7, r8, LSL #4` did not
  match ARMv7-M A7.7.93 (low halfword from Rn, shifted high halfword from
  Rm). The correct `0x2345FFFF` is asserted directly in
  `CpuStepTest.ExecutesDspPackingParallelAndBitfieldAdditions`.

### VCVT rounding mode (historical note, corrected in place)

- Old expectations (`-13`/`256`) for the hard-float fixture's
  `(int32_t)value` / `(uint32_t)value` casts assumed rounding-to-nearest.
  The compiler emits plain `VCVT.S32.F32` / `VCVT.U32.F32` (no `R` suffix),
  which always round toward zero per DDI0403 A7.7.228, independent of
  FPSCR.RMode (`-12.75 -> -12`, `255.75 -> 255`).
- **Asserted by:** `HardFloatFirmwareTest` truncation checks.

### rcc_clock PLL test configurations (historical notes, kept in place)

- `PllQFeedsFdcanWhilePllRRemainsIndependent` previously used N=24
  (384 MHz VCO, above the 344 MHz limit) and expected 192 MHz; it now uses
  N=10 (160 MHz VCO, Q=/2 = 80 MHz).
