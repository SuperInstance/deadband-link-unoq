// bench.h — the deadband-link simulation scenario (experiments/sim.py
// of SuperInstance/deadband-link) replicated in C++ for host and
// on-device runs. Simulated time: the loop advances in 1 s ticks over
// generated events; nothing here reads a wall clock, so the Uno Q runs
// the full 1800 s scenario as fast as the MCU can iterate.
//
// PRNG note (stated plainly): the Python sim uses random.Random(42)
// (Mersenne Twister). This port uses splitmix64 with seed 42 and
// distribution-equivalent draws. Event streams therefore differ in
// detail from the Python run; the comparison that matters is
// naive-vs-deadband within the same generated stream, plus the
// direction and rough magnitude against the published sim numbers
// (packets 520 -> 312, drops 1201 -> 0, alarm latency 85.8 s -> 2.2 s).

#ifndef DBL_BENCH_H
#define DBL_BENCH_H

#include "deadband_link_unoq.h"

namespace dblbench {

static const int32_t DUR = 1800;
static const int32_t WINDOW_UP = 60;
static const int32_t CYCLE = 70;
static const int32_t PKT_PER_WINDOW = 20;
static const int32_t MTU = 80;
static const int32_t FRAME_HEADER = 2;
static const int32_t REC_BYTES = 13;
static const int32_t PER_FRAME = (MTU - FRAME_HEADER) / REC_BYTES; // 6
static const size_t  QUEUE_CAP = 256;

struct SplitMix {
  uint64_t s;
  explicit SplitMix(uint64_t seed) : s(seed) {}
  uint64_t next() {
    uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }
  int32_t below(int32_t n) { return (int32_t)(next() % (uint64_t)n); }        // 0..n-1
  int32_t range(int32_t lo, int32_t hi) { return lo + below(hi - lo + 1); }   // inclusive
  bool prob(double p) { return (next() % 1000000) < (uint32_t)(p * 1000000.0); }
};

// Channel table: period_s, delta, heartbeat_s, kind
// 0 temp walk_slow(200) d5 hb120 p10 | 1 humidity walk_slow(500) d4 hb120 p10
// 2 gps steps(0) d3 hb60 p5 | 3 pressure walk_vslow(1000) d2 hb180 p10
// 4 vitals fast(70) d6 hb30 p1 | 5 accel burst(0) d40 hb30 p1
struct Event { int32_t t; uint8_t ch; int32_t value; uint8_t pri; };

static const size_t MAX_EVENTS = 8192;

struct EventList {
  Event ev[MAX_EVENTS];
  size_t n;
  EventList() : n(0) {}
  void add(int32_t t, uint8_t ch, int32_t v, uint8_t pri) {
    if (n < MAX_EVENTS) { ev[n].t = t; ev[n].ch = ch; ev[n].value = v; ev[n].pri = pri; n++; }
  }
  void sort() { // insertion sort, stable (n is a few thousand)
    for (size_t i = 1; i < n; i++) {
      Event k = ev[i]; size_t j = i;
      while (j > 0 && ev[j - 1].t > k.t) { ev[j] = ev[j - 1]; j--; }
      ev[j] = k;
    }
  }
};

inline void gen_events(EventList& out, uint64_t seed) {
  SplitMix rng(seed);
  // per-channel generators, mirroring sim.py gen_series
  { // 0 temp walk_slow from 200
    int32_t v = 200;
    for (int32_t t = 0; t < DUR; t += 10) { int32_t c = rng.below(4); v += (c == 0 ? -1 : (c == 3 ? 1 : 0)); out.add(t, 0, v, dbl::PRI_TELEMETRY); }
  }
  { // 1 humidity walk_slow from 500
    int32_t v = 500;
    for (int32_t t = 0; t < DUR; t += 10) { int32_t c = rng.below(4); v += (c == 0 ? -1 : (c == 3 ? 1 : 0)); out.add(t, 1, v, dbl::PRI_TELEMETRY); }
  }
  { // 2 gps steps from 0
    int32_t v = 0; const int32_t steps[7] = {0,0,0,0,1,2,8};
    for (int32_t t = 0; t < DUR; t += 5) { v += steps[rng.below(7)]; out.add(t, 2, v, dbl::PRI_TELEMETRY); }
  }
  { // 3 pressure walk_vslow from 1000
    int32_t v = 1000; const int32_t mv[5] = {0,0,0,1,-1};
    for (int32_t t = 0; t < DUR; t += 10) { v += mv[rng.below(5)]; out.add(t, 3, v, dbl::PRI_TELEMETRY); }
  }
  { // 4 vitals fast from 70
    int32_t v = 70;
    for (int32_t t = 0; t < DUR; t += 1) { v += rng.range(-9, 9); out.add(t, 4, v, dbl::PRI_TELEMETRY); }
  }
  { // 5 accel burst from 0
    int32_t v = 0;
    for (int32_t t = 0; t < DUR; t += 1) { v = rng.prob(0.8) ? rng.range(0, 30) : rng.range(60, 160); out.add(t, 5, v, dbl::PRI_TELEMETRY); }
  }
  { // alarms on channel 0, mean gap ~300 s
    int32_t t = rng.range(60, 240);
    while (t < DUR) { out.add(t, 0, 999, dbl::PRI_ALARM); t += rng.range(180, 420); }
  }
  out.sort();
}

struct Metrics {
  int32_t  packets;
  int32_t  delivered;
  int32_t  suppressed;
  int32_t  dropped;
  int32_t  undelivered_end;
  int32_t  alarms_delivered, alarms_total;
  double   mean_staleness_s;
  double   alarm_mean_latency_s;
  int32_t  windows, windows_exhausted;
};

inline Metrics run_arm(const EventList& events, bool use_deadband) {
  static const dbl::ChannelCfg CFGS[6] = {
    {5, 120}, {4, 120}, {3, 60}, {2, 180}, {6, 30}, {40, 30}
  };
  dbl::Deadband<6> db; db.init(CFGS);
  dbl::Queue<QUEUE_CAP> q;
  dbl::Ledger ledger;
  Metrics m = {0, 0, 0, 0, 0, 0, 0, 0.0, 0.0, 0, 0};
  for (size_t i = 0; i < events.n; i++) if (events.ev[i].pri == dbl::PRI_ALARM) m.alarms_total++;

  int64_t tel_lat_sum = 0; int32_t tel_lat_n = 0;
  int64_t alm_lat_sum = 0;
  size_t ei = 0;
  int32_t cur_window = -1;
  bool prev_exhausted = false;

  for (int32_t t = 0; t < DUR; t++) {
    int32_t cycle_start = (t / CYCLE) * CYCLE;
    bool in_window = (t - cycle_start) < WINDOW_UP;
    while (ei < events.n && events.ev[ei].t <= t) {
      const Event& e = events.ev[ei++];
      if (use_deadband && e.pri != dbl::PRI_ALARM && !db.offer(e.ch, e.value, e.t)) { m.suppressed++; continue; }
      dbl::Record r = {e.t, e.ch, e.pri, e.value};
      q.push(r);
    }
    m.dropped = (int32_t)q.dropped;
    if (in_window) {
      int32_t widx = t / CYCLE;
      if (widx != cur_window) {
        cur_window = widx;
        ledger.reset(PKT_PER_WINDOW, PKT_PER_WINDOW * MTU);
        m.windows++;
        if (prev_exhausted) m.windows_exhausted++;
        prev_exhausted = false;
      }
      bool send_now = q.len > 0;
      if (use_deadband && q.len > 0) {
        int32_t pos = t - cycle_start;
        send_now = q.has_alarm() || (int32_t)q.len >= PER_FRAME || pos >= WINDOW_UP - 5;
      }
      int32_t frame_bytes = FRAME_HEADER + PER_FRAME * REC_BYTES;
      if (send_now && ledger.afford(frame_bytes)) {
        dbl::Record out[PER_FRAME];
        size_t got = use_deadband ? q.pop_frame(out, PER_FRAME) : q.pop_fifo(out, PER_FRAME);
        int32_t bytes = FRAME_HEADER + (int32_t)got * REC_BYTES;
        ledger.spend(bytes);
        m.packets++;
        if (ledger.headroom_packets() <= 0) prev_exhausted = true;
        for (size_t i = 0; i < got; i++) {
          int32_t lat = (t + 1) - out[i].t_gen;
          m.delivered++;
          if (out[i].pri == dbl::PRI_ALARM) { alm_lat_sum += lat; m.alarms_delivered++; }
          else { tel_lat_sum += lat; tel_lat_n++; }
        }
        // 1 s per packet: the sim advances t by 1 and `continue`s;
        // here the loop's t++ is that second.
      }
    }
  }
  if (prev_exhausted) m.windows_exhausted++;
  m.undelivered_end = (int32_t)q.len;
  m.mean_staleness_s = tel_lat_n ? (double)tel_lat_sum / tel_lat_n : 0.0;
  m.alarm_mean_latency_s = m.alarms_delivered ? (double)alm_lat_sum / m.alarms_delivered : 0.0;
  return m;
}

} // namespace dblbench
#endif
