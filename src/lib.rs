//! # deadband-link-unoq
//!
//! The [`deadband-link`](https://github.com/SuperInstance/deadband-link)
//! queue — deadband + heartbeat admission, priority store-and-forward,
//! windowed packing under a `gamma + H = C` ledger — **remade to run
//! on the Arduino Uno Q**.
//!
//! The crate has two halves that are the same policy twice:
//!
//! * `arduino/src/deadband_link_unoq.h` — a header-only C++ port for
//!   the Uno Q's STM32U5 MCU (arduino:zephyr core). No heap, no STL:
//!   fixed arrays, bounded calls, exactly like the original crate.
//!   The bench sketch (`arduino/examples/UnoQQueueBench`) runs the
//!   full deadband-link simulation scenario — 6 channels, 1800 s of
//!   simulated time, 60 s up / 10 s down windows — on the device and
//!   prints the metrics over USB serial.
//! * This Rust library — the same decisions in `no_std` Rust, so the
//!   policy can be verified on a host in milliseconds. The
//!   `tests/crosscheck.rs` test pins the two implementations
//!   decision-for-decision on a scripted, PRNG-free stream: the
//!   expected sequence was produced by running the C++ header, and
//!   this crate must reproduce it exactly.
//!
//! ## Why a remake, not a recompile
//!
//! The original `deadband-link` is Rust `no_std`; the Uno Q's MCU is
//! programmed in C++ through the Arduino/zephyr toolchain. The queue
//! therefore had to be *remade* for the Arduino world. The innovation
//! is that the remake is verified against the original semantics two
//! ways: the cross-check here, and the on-device bench reproducing
//! the simulation's verdicts (packets 520 → ~312, drops 1201 → 0,
//! alarm latency 85.8 s → ~2.2 s) at device scale. Measured on-device
//! numbers live in the README's Measured section.
//!
//! ## When NOT to use this
//!
//! If your target runs Rust, use
//! [`deadband-link`](https://crates.io/crates/deadband-link)
//! directly — it is the fuller implementation (typed refusals, record
//! framing). This crate exists for the Arduino C++ world and for
//! hosts that want to verify what the device will decide.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Record priority classes: Alarm > State > Telemetry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Priority {
    /// Routine telemetry; first to be coalesced and first to be evicted.
    Telemetry = 0,
    /// State updates; outrank telemetry.
    State = 1,
    /// Alarms; bypass the deadband entirely and pack first.
    Alarm = 2,
}

/// One queued record. `t_gen` is generation time in seconds
/// (simulated or wall, the policy does not care).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    /// Generation time, seconds.
    pub t_gen: i32,
    /// Channel index.
    pub ch: u8,
    /// Priority class.
    pub pri: Priority,
    /// Sample value, in channel units.
    pub value: i32,
}

/// Per-channel deadband configuration.
#[derive(Clone, Copy, Debug)]
pub struct ChannelCfg {
    /// Deadband width in channel units (vs the last *sent* value).
    pub delta: i32,
    /// Maximum silence before a forced send, seconds.
    pub heartbeat_s: i32,
}

/// Deadband + heartbeat admission, mirroring
/// `dbl::Deadband` in the C++ header decision-for-decision.
pub struct Deadband<const CH: usize> {
    cfg: [ChannelCfg; CH],
    last_sent_val: [i32; CH],
    last_sent_t: [i32; CH],
    primed: [bool; CH],
}

impl<const CH: usize> Deadband<CH> {
    /// Create with per-channel configs.
    pub fn new(cfg: [ChannelCfg; CH]) -> Self {
        Self {
            cfg,
            last_sent_val: [0; CH],
            last_sent_t: [0; CH],
            primed: [false; CH],
        }
    }
    /// Returns true if the sample earns transmission.
    pub fn offer(&mut self, ch: u8, value: i32, t: i32) -> bool {
        let i = ch as usize;
        if !self.primed[i] {
            self.primed[i] = true;
            self.last_sent_val[i] = value;
            self.last_sent_t[i] = t;
            return true;
        }
        let d = (value - self.last_sent_val[i]).abs();
        let send = d >= self.cfg[i].delta || (t - self.last_sent_t[i]) >= self.cfg[i].heartbeat_s;
        if send {
            self.last_sent_val[i] = value;
            self.last_sent_t[i] = t;
        }
        send
    }
}

/// Fixed-capacity priority queue with the crate's eviction rule:
/// on overflow the lowest-priority, oldest record is evicted if the
/// newcomer is at least its priority, else the newcomer is refused.
/// Every drop is counted in [`Queue::dropped`].
pub struct Queue<const N: usize> {
    buf: [Option<Record>; N],
    /// Number of records currently queued.
    pub len: usize,
    /// Total drops (evictions + refusals) since creation.
    pub dropped: u32,
}

impl<const N: usize> Queue<N> {
    /// Create an empty queue.
    pub fn new() -> Self {
        Self {
            buf: [None; N],
            len: 0,
            dropped: 0,
        }
    }
    /// Push a record; returns false iff it was refused at overflow.
    pub fn push(&mut self, r: Record) -> bool {
        if self.len < N {
            self.buf[self.len] = Some(r);
            self.len += 1;
            return true;
        }
        // victim: lowest priority, oldest (smallest index among minima)
        let mut victim = 0usize;
        for i in 1..self.len {
            if self.buf[i].unwrap().pri < self.buf[victim].unwrap().pri {
                victim = i;
            }
        }
        if r.pri >= self.buf[victim].unwrap().pri {
            for i in victim..self.len - 1 {
                self.buf[i] = self.buf[i + 1];
            }
            self.buf[self.len - 1] = Some(r);
            self.dropped += 1;
            true
        } else {
            self.dropped += 1;
            false
        }
    }
    /// True if any alarm is queued.
    pub fn has_alarm(&self) -> bool {
        self.buf[..self.len]
            .iter()
            .any(|r| r.unwrap().pri == Priority::Alarm)
    }
    /// Remove up to `max_recs` records in priority order (FIFO within
    /// class) into `out`; returns the count removed.
    pub fn pop_frame(&mut self, out: &mut [Record], max_recs: usize) -> usize {
        let mut n = 0;
        while n < max_recs && self.len > 0 {
            let mut best = 0usize;
            for i in 1..self.len {
                if self.buf[i].unwrap().pri > self.buf[best].unwrap().pri {
                    best = i;
                }
            }
            out[n] = self.buf[best].unwrap();
            n += 1;
            for i in best..self.len - 1 {
                self.buf[i] = self.buf[i + 1];
            }
            self.len -= 1;
            self.buf[self.len] = None;
        }
        n
    }
    /// Naive FIFO pop (the baseline arm of the bench).
    pub fn pop_fifo(&mut self, out: &mut [Record], max_recs: usize) -> usize {
        let mut n = 0;
        while n < max_recs && self.len > 0 {
            out[n] = self.buf[0].unwrap();
            n += 1;
            for i in 0..self.len - 1 {
                self.buf[i] = self.buf[i + 1];
            }
            self.len -= 1;
            self.buf[self.len] = None;
        }
        n
    }
}

impl<const N: usize> Default for Queue<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Per-window budget ledger. Invariant: `gamma + H == C` in both
/// packets and bytes; overspend is unrepresentable because
/// [`Ledger::afford`] must pass before [`Ledger::spend`].
#[derive(Clone, Copy, Debug, Default)]
pub struct Ledger {
    /// Packet capacity C for the window.
    pub cap_packets: i32,
    /// Byte capacity C for the window.
    pub cap_bytes: i32,
    /// Packets spent (gamma).
    pub gamma_packets: i32,
    /// Bytes spent (gamma).
    pub gamma_bytes: i32,
}

impl Ledger {
    /// Open a new window with the given capacities.
    pub fn reset(&mut self, cap_packets: i32, cap_bytes: i32) {
        self.cap_packets = cap_packets;
        self.cap_bytes = cap_bytes;
        self.gamma_packets = 0;
        self.gamma_bytes = 0;
    }
    /// True if one more frame of `bytes` fits the window budget.
    pub fn afford(&self, bytes: i32) -> bool {
        self.gamma_packets < self.cap_packets && self.gamma_bytes + bytes <= self.cap_bytes
    }
    /// Record a sent frame. Call only after [`Ledger::afford`] passes.
    pub fn spend(&mut self, bytes: i32) {
        self.gamma_packets += 1;
        self.gamma_bytes += bytes;
    }
    /// Remaining packet headroom H.
    pub fn headroom_packets(&self) -> i32 {
        self.cap_packets - self.gamma_packets
    }
}
