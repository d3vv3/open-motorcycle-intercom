# Third-Party Notices

OpenHelmet maintains a trimmed fork of [embassy-nrf-esb](https://github.com/Raymond8196/embassy-nrf-esb)
under MIT OR Apache-2.0. The original licenses are included here.

This file lists third-party works whose source code, patterns, or binaries are
incorporated into or linked with `embassy-nrf-esb`. Each entry preserves the
attribution required by the upstream license.

## esb-ng (source-level derivation)

Portions of the following files are adapted from the `esb-ng` crate:

- `src/timer.rs` — TIMER peripheral abstraction (esb-ng `src/peripherals.rs` lines 500–684)
- `src/radio.rs` — RADIO peripheral register layer (esb-ng `src/peripherals.rs`)
- `src/isr.rs` — RADIO ISR handler / TIMER ISR race-prevention pattern (esb-ng `irq.rs`)

Upstream:

    esb-ng — https://github.com/jamesmunns/esb
    Copyright (c) James Munns and esb-ng contributors
    Licensed under MIT OR Apache-2.0

The adapted code has been ported to `nrf-pac` 0.3 and `embassy-nrf` 0.10 APIs;
register sequences and timing semantics follow the upstream implementation.

## ESB protocol / Trademark notice

"Enhanced ShockBurst" and "ESB" are trademarks of Nordic Semiconductor ASA.
This library is an independent, clean-room-by-reference Rust implementation
compatible with Nordic's ESB radio protocol. It is **not** affiliated with,
endorsed by, or maintained by Nordic Semiconductor ASA.
