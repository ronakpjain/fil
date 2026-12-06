# Thumb instruction coverage

This document describes the decoder and executor currently in this repository. It is a supported-subset statement, not a claim of complete ARMv7E-M or Cortex-M4F conformance. An instruction is supported only when its exact encoding matches a decoder row and the executor accepts its operand restrictions.

## Coverage labels

- **Unit covered** means representative encodings and semantics are exercised by the required CPU tests.
- **Implemented** means code exists, but every encoding and architectural corner case does not necessarily have a dedicated test.

## 16-bit Thumb families

| Family | Implemented forms | Evidence and limits |
|---|---|---|
| Shifts | `LSL`, `LSR`, `ASR` immediate and register; `ROR` register | Unit covered, including shift amounts 0, 32, and greater than 32. |
| Arithmetic | `ADD`, `ADC`, `SUB`, `SBC`, `RSB`, `CMP`, `CMN` | Unit covered for flags and representative register/immediate forms. Includes high-register ADD/CMP and SP/PC address generation. |
| Logical and move | `MOV`, `AND`, `ORR`, `EOR`, `BIC`, `MVN`, `TST` | Unit covered through startup and wide-ALU slices. |
| Multiply | `MUL` | Unit covered for low 32-bit product and flag behavior. |
| Extend | `SXTB`, `SXTH`, `UXTB`, `UXTH` | Representative byte forms unit covered. |
| Byte reversal | `REV`, `REV16`, `REVSH` | Implemented for low-register 16-bit forms; representative `REV16` semantics are unit covered. |
| Loads and stores | `LDR`, `STR`, `LDRB`, `STRB`, `LDRH`, `STRH`, `LDRSB`, `LDRSH` | Literal, SP-relative, immediate, and register-offset families are implemented. Byte/halfword semantics and PC loads are unit covered. |
| Multiple transfer | `PUSH`, `POP`, `LDM`, `STM` | Unit covered for register ordering, writeback, PC return, and EXC_RETURN markers. |
| Control flow | conditional and unconditional `B`, `BLX` register, `BX`, `CBZ`, `CBNZ` | Branch displacement, `BL`/`BX` calls, and Thumb-target validation are unit covered. `BL` itself is a 32-bit encoding. |
| Predication | `IT` | True and false slots plus IT-state advancement are unit covered. Implicit flag suppression inside an IT block is implemented; nested IT is rejected. |
| System and hints | `SVC`, `CPSIE`, `CPSID`, `NOP`, `WFI`, `WFE`, `SEV`, `BKPT` | SVC and mask changes are unit covered. Hints have simplified behavior described below; BKPT is a host stop boundary. |

## 32-bit Thumb-2 families

| Family | Implemented forms | Evidence and limits |
|---|---|---|
| Immediate construction | `MOVW`, `MOVT` | Decode and execution unit covered. |
| Data processing | `AND`, `BIC`, `ORR`, `ORN`, `EOR`, `ADD`, `ADC`, `SBC`, `SUB`, `RSB` | Modified-immediate and shifted-register forms are implemented, including `TST`, `CMP`, `CMN`, `MOV`, and `MVN` aliases. Plain-immediate `ADDW`/`SUBW` are also implemented. Real SystemInit `ORR.W`, shifted CMP/MOV, and `ADDW` encodings are unit covered. |
| Register shifts | `LSL`, `LSR`, `ASR`, `ROR` | Register-controlled wide forms are implemented; representative `LSL.W` is unit covered. `RRX` is available through shifted data-processing operand decoding. |
| Multiply/divide | `MUL`, `MLA`, `MLS`, `UMULL`, `SMULL`, `SMLAL`, `UMLAL`, `UDIV`, `SDIV` | Real firmware encodings and results are unit covered. SMLAL/UMLAL accumulate into the 64-bit Rd:Ra pair. Divide by zero currently produces zero. |
| Parallel/select | `UADD8`, `UADD16`, `SADD8`, `SADD16`, `USUB8`, `USUB16`, `SSUB8`, `SSUB16`, `SASX`, `SSAX`, `UASX`, `USAX`, `SEL`, `USAD8`, `USADA8` | Per-byte/per-halfword operations, APSR.GE lane flags, and exchange forms are unit covered. USAD8/USADA8 sum byte absolute differences. |
| Saturating | `SSAT`, `USAT`, `QADD`, `QSUB`, `QDADD`, `QDSUB` | Bit-width saturation, optional LSL/ASR source shift, and the APSR.Q sticky flag are unit covered. |
| Packing | `PKHBT`, `PKHTB` | Halfword packing with LSL/ASR source shifts is unit covered. |
| Bit and extend | `CLZ`, `RBIT`, `UBFX`, `SBFX`, `BFI`, `BFC`, `SXTB`, `SXTH`, `UXTB`, `UXTH` | Representative real encodings are unit covered; wide extend supports rotations by multiples of eight. SBFX sign-extends the extracted field and BFI preserves bits outside the field. |
| Exclusive access | `LDREX`, `LDREXB`, `LDREXH`, `STREX`, `STREXB`, `STREXH`, `CLREX` | Byte/halfword/word monitor semantics, status 0/1 results, alignment faults, and monitor clearing on stores and exception entry are unit covered. |
| Loads and stores | wide `LDR`, `STR`, `LDRB`, `STRB`, `LDRH`, `STRH`, `LDRSB`, `LDRSH`, plus `LDRD`, `STRD` | Selected literal, 12-bit immediate, register-offset, pre-index, post-index, and writeback forms are implemented. Real doubleword stack forms are unit covered. |
| Multiple transfer | wide `PUSH`, `POP`, `LDM`, `STM` | Implemented for accepted register lists and increment-after/decrement-before forms. EXC_RETURN through POP/LDM is recognized. |
| Branch | conditional and unconditional `B.W`, `BL`, `BLX` immediate and register, `TBB`, `TBH` | Decode and execution are unit covered for representative branches. Table branches perform byte/halfword data reads and branch to `PC+4 + 2*entry`. Immediate `BLX` links and validates the Thumb target bit. |
| Special registers | `MRS`, `MSR` | Supported registers are IPSR for reads; MSP, PSP, PRIMASK, BASEPRI, BASEPRI_MAX, FAULTMASK, and CONTROL as applicable. Representative FreeRTOS forms are unit covered. |
| Ordering | `DMB`, `DSB`, `ISB`, `CLREX`, wide `NOP`, `PLD`/`PLI` hints | Decoded and unit covered as deterministic no-ops in this single-threaded model; CLREX additionally clears the exclusive monitor. |
| FP loads/stores | `VLDR`, `VSTR`, `VSTM`, `VLDM` | Positive/negative base and PC-relative scalar transfers are implemented for S registers and D-register bit pairs. S-register lists and D-register `VPUSH`/`VPOP` aliases use adjacent S-register storage. FreeRTOS `VSTMDB {s16-s31}` and `VLDMIA {s16-s31}` context forms are unit covered. |
| FP moves | `VMOV` core-to-S, S-to-core, S-to-S, and modified immediate; `VMRS`/`VMSR` FPSCR | Core/S bit transfers, immediate expansion, and `VMRS Rt,FPSCR`/`VMSR FPSCR,Rt` are unit covered in a real scalar pipeline; `VMRS APSR_nzcv,FPSCR` remains supported. Core-register pairs are not implemented. |
| FP arithmetic | `VADD.F32`, `VSUB.F32`, `VMUL.F32`, `VNMUL.F32`, `VDIV.F32`, `VFMA.F32`, `VFMS.F32`, `VFNMS.F32`, `VNEG.F32`, `VABS.F32`, `VSQRT.F32` | Implemented with host `float`/`std::fma` operations. Add, subtract, multiply, and divide are directly unit covered; the other listed operations share the same FPSCR rounding/flush path. |
| FP convert/compare | signed/unsigned `VCVT` between F32 and 32-bit integer bits, `VCMP`/`VCMPE` with S register or zero, `VMRS APSR_nzcv,FPSCR` | Representative signed and unsigned conversions, compare flags, and APSR flag transfer are unit covered. `VCVT` honors FPSCR.RMODE and accumulates IOC/DZC/OFC/UFC/IXC status. |

## CPU and exception semantics

The core implements architectural PC reads, Thumb-target validation, APSR N/Z/C/V updates, IT state, MSP/PSP selection, PRIMASK/BASEPRI/FAULTMASK masking, and deterministic fetch/data bus faults. FP state is stored as S0-S31; D0-D15 memory transfers alias adjacent S-register bits. Instruction-class costs, taken-branch refill, and board-level flash-fetch stalls determine charged cycles; see the [timing model](real_timing_audit.md).

The core maintains one local exclusive monitor per CPU, arms it on `LDREX*`, consumes it on a matching `STREX*` (returning 0 on success, 1 on failure), and clears it on any store, `CLREX`, or exception entry. `SEV` sets a local event register; `WFE` consumes it. Without a pending event the single-threaded model retires `WFE` instead of suspending, so a board can drive wakeups through `setEventRegister()`.

At board level, SVC enters exception 11, pending SysTick/PendSV/NVIC exceptions vector through VTOR, and `BX`, `POP`, or `LDM` with a recognized EXC_RETURN restores a frame. Basic integer frames and extended frames containing S0-S15 plus FPSCR are unit covered. `CONTROL.FPCA` is claimed automatically on FP register-file access when `FPCCR.ASPEN` is set (reset leaves `FPCCR` clear, matching silicon; firmware opts in explicitly). With `FPCCR.LSPEN`, entry reserves the FP area and defers pushing until handler code first touches the FP file (`VMRS` excluded), and returns skip the unread area; a nested entry while one reservation is pending stacks eagerly. Lazy multi-level nesting beyond that and `FPCCR.LSPACT` reads are not modeled. FreeRTOS-style manual S16-S31 transfers are covered separately by VSTM/VLDM.

When an SCB is attached, decode failures (`UNDEFINSTR`), invalid state (`INVSTATE`), CPACR-disabled FPU use (`NOCP`), unaligned exclusive accesses (`UNALIGNED`), and bus faults set the corresponding CFSR bit. Usage/Bus fault enable bits in SHCSR select the architectural vector; disabled handlers escalate to HardFault with `HFSR.FORCED`. Stacked PC is the faulting instruction, which the board-side exception controller frames. Without an SCB (unit-level execution) the historical structured stop diagnostics remain.

The standalone `tools/audit_instructions.sh` accepts ARM ELF files. It uses
`arm-none-eabi-objdump -d` as the code/data boundary and
checks that `fil disasm-window` agrees on instruction address, raw halfwords, width,
and supported status. The JSON report records per-ELF counts, input hashes, and tool
versions; it does not treat instructions absent from those binaries as covered.

The audit intentionally avoids mnemonic-alias and operand normalization, so it
complements rather than replaces execution tests. See the
[firmware instruction audit](testing.md#firmware-instruction-audit) for usage.

## Intentional simplifications

- `SEV` sets and `WFE` consumes a local event register; with no event pending, `WFE` retires instead of suspending because no board wake scheduler is wired into the instruction.
- `WFI` does not suspend; the board observes interrupt state at instruction boundaries.
- `DMB`, `DSB`, `ISB`, `CLREX` (monitor side effect only), and prefetch hints are no-ops because execution and device callbacks are single-threaded and ordered.
- `BKPT` stops the emulator instead of entering DebugMonitor.
- Timing is approximate rather than cycle-accurate. Instruction-class costs and flash-fetch stalls are modeled, but data-memory target latency, bus contention, and complete pipeline/cache effects are not.
- CPACR gates CP10/CP11 only after firmware writes CPACR; an unwritten CPACR keeps the historical permissive behavior so fixtures without FPU setup still run.
- Scalar FP arithmetic uses the host's IEEE-754 `float` operations. FPSCR.RMODE, FZ, DN, and the IOC/DZC/OFC/UFC/IXC cumulative flags are modeled on the interpreter path; host exception detection is supplemented by explicit invalid/divide-by-zero classification. Signaling-NaN distinctions and NaN payload preservation when DN is clear are not modeled. `VCVT` out-of-range signed values produce `0x80000000`, unsigned values clamp; both set IOC.
- Unaligned exclusive accesses trap; general unaligned-access trapping through `CCR.UNALIGN_TRP` and privilege checks for special-register operations are not enforced.
- With an SCB attached, decode/state/CPACR/unaligned/bus failures raise CFSR bits and request UsageFault, BusFault, or HardFault (SHCSR-selected, FORCED escalation). Without an SCB they remain structured host stops.
- Extended floating-point exception frames are eager unless `FPCCR.LSPEN` requests lazy reservation; multi-level lazy nesting is simplified as described above.

## Unsupported instruction areas

Unsupported encodings fail as `unimplemented-instruction`; they are not treated as NOPs. Notable unsupported areas include:

- double-precision FP arithmetic, core-register-pair FP moves, fixed-point conversions, and FP encodings not listed above;
- signed or accumulating halfword multiplies (`SMULxy`/`SMLAx`/`SMLALxy` etc.) beyond `SMLAL`/`UMLAL`;
- SIMD and saturating families other than the listed byte/halfword parallel add/subtract, exchange, `SSAT`/`USAT`, and QADD/QSUB families (for example `SHADD8`, `UQADD16`, `USAT16`, `SSAT16`);
- `SXTAB`/`UXTAB`/`SXTAH`/`UXTAH` accumulating extends and `REV`-style byte permutations beyond `REV`/`REV16`/`REVSH`;
- coprocessor encodings outside the listed FPU subset, cache-maintenance operations, and MPU behavior;
- acquire/release load/store ordering attributes (not encodable in ARMv7E-M; use DMB/DSB around ordinary accesses);
- unprivileged memory permission enforcement and debug instruction semantics.

Tests live in `tests/unit/decoder_test.cpp`, `tests/unit/alu_test.cpp`,
`tests/unit/cpu_step_test.cpp`, `tests/unit/cortexm_test.cpp`,
`tests/unit/exceptions_test.cpp`, and `tests/unit/startup_runtime_test.cpp`. The last
test runs the committed `startup_runtime.elf` reset handler through `.data` copying,
`.bss` zeroing, `main`, and its `BKPT` boundary.
