// deadband_link_unoq.h — header-only C++ port of the deadband-link policy
// (SuperInstance/deadband-link, Rust, no_std) for Arduino-class MCUs,
// written for the Arduino Uno Q (STM32U5) but portable to any Arduino
// core with a C++11 compiler. No heap, no STL containers: all state is
// fixed-size arrays sized at compile time, mirroring the Rust crate.
//
// Policy (identical semantics to the Rust crate + experiments/sim.py):
//   1. Deadband coalescing per channel: a sample earns a queue slot only
//      by moving >= delta from the last *sent* value, or when the
//      channel heartbeat expires. Alarms bypass the deadband.
//   2. Priority store-and-forward queue: Alarm > State > Telemetry.
//      On overflow, the lowest-priority oldest record is evicted if the
//      newcomer is at least its priority; otherwise the newcomer drops.
//      Every drop is counted, never silent.
//   3. Windowed packer + ledger: per link window, at most PKT_CAP
//      frames of <= MTU bytes; records are never split across frames;
//      the deadband arm batches (send on alarm queued, full frame, or
//      final-5s flush) so saved packets are not wasted on trickle.
//   Ledger invariant: gamma (spent) + H (headroom) == C (capacity),
//   tracked in both packets and bytes, per window.
//
// This header is the on-device half of the deadband-link-unoq crate.
// The Rust half (src/lib.rs in the crate) mirrors it decision-for-
// decision; tests/crosscheck.rs proves the two agree on a scripted
// stream. The bench in examples/ runs the deadband-link simulation
// scenario (6 channels, 1800 s, 60 s up / 10 s down windows) in
// simulated time on the device itself.

#ifndef DEADBAND_LINK_UNOQ_H
#define DEADBAND_LINK_UNOQ_H

#include <stdint.h>
#include <stddef.h>

namespace dbl {

enum Priority : uint8_t { PRI_TELEMETRY = 0, PRI_STATE = 1, PRI_ALARM = 2 };

struct Record {
  int32_t  t_gen;   // generation time, simulated seconds
  uint8_t  ch;
  uint8_t  pri;
  int32_t  value;
};

struct ChannelCfg {
  int32_t  delta;        // deadband width, in channel units
  int32_t  heartbeat_s;  // max silence before a forced send
};

template <size_t CH>
struct Deadband {
  ChannelCfg cfg[CH];
  int32_t  last_sent_val[CH];
  int32_t  last_sent_t[CH];
  bool     primed[CH];

  void init(const ChannelCfg cfgs[CH]) {
    for (size_t i = 0; i < CH; i++) { cfg[i] = cfgs[i]; primed[i] = false; }
  }
  // Returns true if the sample earns transmission.
  bool offer(uint8_t ch, int32_t value, int32_t t) {
    if (!primed[ch]) {
      primed[ch] = true; last_sent_val[ch] = value; last_sent_t[ch] = t;
      return true;
    }
    int32_t d = value - last_sent_val[ch]; if (d < 0) d = -d;
    bool send = (d >= cfg[ch].delta) || ((t - last_sent_t[ch]) >= cfg[ch].heartbeat_s);
    if (send) { last_sent_val[ch] = value; last_sent_t[ch] = t; }
    return send;
  }
};

// Fixed-capacity priority queue with the crate's eviction rule.
template <size_t N>
struct Queue {
  Record   buf[N];
  size_t   len;
  uint32_t dropped;
  Queue() : len(0), dropped(0) {}
  // Returns true if queued. On overflow applies the eviction rule and
  // counts every drop (evicted or refused) in `dropped`.
  bool push(const Record& r) {
    if (len < N) { buf[len++] = r; return true; }
    // find lowest priority, oldest (smallest index among minima)
    size_t victim = 0;
    for (size_t i = 1; i < len; i++) if (buf[i].pri < buf[victim].pri) victim = i;
    if (r.pri >= buf[victim].pri) {
      for (size_t i = victim; i + 1 < len; i++) buf[i] = buf[i + 1];
      buf[len - 1] = r;
      dropped++;
      return true;
    }
    dropped++;
    return false;
  }
  bool has_alarm() const {
    for (size_t i = 0; i < len; i++) if (buf[i].pri == PRI_ALARM) return true;
    return false;
  }
  // Remove up to `max_recs` records in priority order (FIFO within
  // class) into out[]; returns count removed.
  size_t pop_frame(Record* out, size_t max_recs) {
    size_t n = 0;
    while (n < max_recs && len > 0) {
      size_t best = 0;
      for (size_t i = 1; i < len; i++) if (buf[i].pri > buf[best].pri) best = i;
      out[n++] = buf[best];
      for (size_t i = best; i + 1 < len; i++) buf[i] = buf[i + 1];
      len--;
    }
    return n;
  }
  // Naive FIFO pop (baseline arm).
  size_t pop_fifo(Record* out, size_t max_recs) {
    size_t n = 0;
    while (n < max_recs && len > 0) { out[n++] = buf[0]; for (size_t i = 0; i + 1 < len; i++) buf[i] = buf[i + 1]; len--; }
    return n;
  }
};

// Per-window ledger: gamma + H == C in packets and bytes.
struct Ledger {
  int32_t cap_packets, cap_bytes;
  int32_t gamma_packets, gamma_bytes;
  Ledger() : cap_packets(0), cap_bytes(0), gamma_packets(0), gamma_bytes(0) {}
  void reset(int32_t cp, int32_t cb) { cap_packets = cp; cap_bytes = cb; gamma_packets = 0; gamma_bytes = 0; }
  bool afford(int32_t bytes) const {
    return gamma_packets + 1 <= cap_packets && gamma_bytes + bytes <= cap_bytes;
  }
  void spend(int32_t bytes) { gamma_packets++; gamma_bytes += bytes; }
  int32_t headroom_packets() const { return cap_packets - gamma_packets; }
};

} // namespace dbl
#endif
