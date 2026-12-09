# Roadmap

`fil` already provides deterministic Cortex-M4F execution, an STM32G474 memory and
peripheral model, single-board runs, and fixed-order multi-board CAN simulation.
This roadmap lists deliberate gaps; it is not a release schedule.

## Near-term priorities

1. **Broaden instruction tests.** Add execution cases for implemented VFP, DSP, and
   addressing forms that currently have decode-only evidence.
2. **Deepen peripheral behavior.** EXTI/SYSCFG routing and USART/SPI DMA requests
   are now modelled (see peripheral coverage); prioritize remaining register
   semantics exercised by real firmware, especially watchdog reset integration
   and timer PWM/capture-compare behavior.
3. **Improve fault fidelity.** Convert more decode and memory failures into modeled
   UsageFault, BusFault, and HardFault escalation while retaining clear diagnostics.
4. **Measure scheduler changes.** Benchmark scheduler changes across representative
   workloads and preserve exact traces and modeled instruction/cycle counts.
5. **Broaden firmware validation.** Run the standalone decoder audit against
   representative ARM ELFs and turn uncovered behavior into focused tests.

## Native JIT priorities

- Reduce compilation and dispatch overhead on representative firmware before
  expanding coverage.
- Preserve register, flag, PC, and cycle accounting across partial-block exits.
- Compare native execution with checked runs at event, interrupt, and
  instruction-budget boundaries.

## Candidate extensions

- Cortex-M event-latch behavior for `WFI`, `WFE`, and `SEV`;
- exclusive accesses and additional ARMv7E-M DSP/SIMD instructions;
- FPSCR modes, exception status, and more complete floating-point edge behavior;
- GPIO alternate functions and pull-resistor electrical behavior;
- richer timer capture/compare and PWM behavior (CCMR/CCER/CCR/BDTR time-based
  compare scheduling beyond EGR software triggers);
- USART/SPI transfer timing (baud-derived delays) beyond functional DMA handshakes;
- CAN arbitration, serialization delay, error state, and additional M_CAN queues;
- optional automatic MCU reset/restart after watchdog or AIRCR reset requests.

## Scope rules

- Add behavior from architectural state, MMIO, configuration, and firmware inputs;
  never recognize application symbols, task names, source paths, or fixed PCs.
- Prefer explicit unsupported diagnostics over permissive guesses.
- Keep same-time ordering and traces deterministic.
- Add focused unit tests before relying on an external firmware acceptance case.
- Treat instruction-level timing as a regression model, not hardware cycle accuracy.

The current support boundary is defined by
[Thumb instruction coverage](thumb_instruction_coverage.md) and
[STM32G4 peripheral coverage](stm32g4_peripheral_coverage.md).
