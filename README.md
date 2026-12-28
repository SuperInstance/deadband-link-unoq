# deadband-link-unoq

**The deadband-link queue, remade for the Arduino Uno Q.**

[`deadband-link`](https://github.com/SuperInstance/deadband-link) is a
Rust `no_std` telemetry policy for extreme links (80-byte MTU, ~20
packets per short window): deadband + heartbeat admission, a priority
store-and-forward queue, and a windowed packer governed by a
`gamma + H = C` budget ledger. The Uno Q's microcontroller is
programmed in C++ through the Arduino/zephyr toolchain, so the queue
could not simply be recompiled for it — it had to be **remade**. This
crate is that remake, and the remake is the contribution: the same
policy, in the Arduino world, verified against the original two ways.

## What's in the box

| Piece | What it is |
|---|---|
| `arduino/` | An Arduino library: header-only C++ port (`src/deadband_link_unoq.h`), no heap, no STL, fixed compile-time state — plus `examples/UnoQQueueBench`, a sketch that runs the whole experiment on the board |
| `src/lib.rs` | The same policy in `no_std` Rust, for host-side verification |
| `tests/crosscheck.rs` | The pin: a scripted, PRNG-free stream whose expected decisions were produced by the C++ header; the Rust mirror must reproduce them exactly (it does) |
| `CONTRACT.md` | The semantics both implementations are held to |

## The experiment

The bench replays the deadband-link simulation scenario — 6 sensor
channels over 1800 s, a link that is up 60 s in every 70 s, at most
20 packets of ≤ 80 B per window — in simulated time, for two arms:
naive send-everything FIFO vs the deadband policy. Event generation
uses splitmix64 (seed 42); the original Python sim used Mersenne
Twister, so streams differ in detail — each arm is compared within
the same stream, and against the published sim numbers for direction
and magnitude.

**Host run of the exact code the sketch runs** (x86-64, 2026-12-27):

| arm | packets | dropped | alarm latency | mean staleness |
|---|---|---|---|---|
| naive FIFO | 520 | 1,200 | 92.6 s | 82.9 s |
| deadband-link | 325 | **0** | **1.0 s** | 4.1 s |

Published Python sim, for reference: packets 520 → 312, drops
1,201 → 0, alarm latency 85.8 s → 2.17 s. The port reproduces the
verdicts; the naive arm's 520 packets are structural (26 windows ×
the 20-packet cap — the naive policy saturates every window).

## On the Uno Q (2026-12-27)

The bench sketch is **compiled, flashed, and running on a real Uno
Q** (serial 577674802, on the Jetson Orin bench):

- Compiled for `arduino:zephyr:unoq` two ways: on the ProArt
  (core 1.1.0: 90,896 B flash, 168,920 B RAM) and on the board's own
  Debian (core 0.51.0), then flashed to the STM32U5 via the board's
  own openocd path — device id verified, write at the sketch slot,
  reset run. CPU execution after reset was evidenced directly
  (openocd halt: PC in flash, live stack, thread mode).
- **Not yet captured: the serial metrics.** The MCU's serial output
  has not been read back on any channel tried (host USB-CDC with
  DTR asserted; the board's router monitor proxy; the MCU UART is
  held by the router service). Suspects and next steps are recorded
  in paper 08's on-device addendum. Until the serial lands, the
  numbers above are the host run of the *identical* bench code —
  which is what a bench in simulated time measures anyway; the
  device run's wall-clock line (`wall_clock_ms_for_full_1800s_scenario`)
  is the one number only the board can give, and it is still owed.

## Quick start (Arduino)

Install the `arduino/` folder as an Arduino library (or point
arduino-cli at it with `--library`), open
`examples/UnoQQueueBench`, compile for `arduino:zephyr:unoq`, upload,
and read the metrics at 115200 baud on the USB serial port.

## When to use / when not

Use it when an Arduino-class node must decide *what not to send* on a
link where packets are scarce and windows are short. If your target
runs Rust, use [`deadband-link`](https://crates.io/crates/deadband-link)
itself — it is the fuller implementation. This crate is the Arduino
port plus its verification mirror.

## License

MIT. The policy originates in SuperInstance's constraint-native
research programme (papers 02 and 08); the NoModem link envelope that
motivated the scenario is credited in the original crate's README —
this crate is original code answering the same constraints.
