// UnoQQueueBench — the deadband-link queue, remade for the Arduino
// Uno Q (STM32U5 MCU side, arduino:zephyr core).
//
// Runs the deadband-link simulation scenario (6 sensor channels,
// 1800 s, 60 s up / 10 s down link windows, 20 x 80 B packets per
// window) in simulated time on the device, for both policies:
//   naive_fifo    — send everything, FIFO, drop-oldest
//   deadband_link — deadband + heartbeat admission, priority
//                   store-and-forward, batched packer, window ledger
// and prints the metrics table over Serial (USB CDC, 115200).
//
// The scenario code is the same bench.h compiled by the host harness
// in the deadband-link-unoq crate, so host and device numbers are
// directly comparable. Event generation uses splitmix64 (seed 42);
// the original Python sim used Mersenne Twister — streams differ in
// detail, policies are compared within the same stream.
//
// Memory: EventList is 8192 x 12 B = 96 KiB static; the queue is
// 256 x 12 B. Comfortable in the Uno Q's SRAM.

#include <deadband_link_unoq.h>
#include <bench.h>

static dblbench::EventList events; // static storage, not stack

static void print_metrics(const char* name, const dblbench::Metrics& m) {
  Serial.print(name);
  Serial.print(" packets=");       Serial.print(m.packets);
  Serial.print(" delivered=");     Serial.print(m.delivered);
  Serial.print(" suppressed=");    Serial.print(m.suppressed);
  Serial.print(" dropped=");       Serial.print(m.dropped);
  Serial.print(" undelivered_end="); Serial.print(m.undelivered_end);
  Serial.print(" mean_staleness_s="); Serial.print(m.mean_staleness_s, 2);
  Serial.print(" alarm_mean_latency_s="); Serial.print(m.alarm_mean_latency_s, 2);
  Serial.print(" alarms=");        Serial.print(m.alarms_delivered);
  Serial.print("/");               Serial.print(m.alarms_total);
  Serial.print(" windows=");       Serial.print(m.windows);
  Serial.print(" windows_exhausted="); Serial.print(m.windows_exhausted);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { /* wait for USB CDC */ }
  Serial.println("UNOQ-QUEUE-BENCH v1");
  unsigned long t0 = millis();
  dblbench::gen_events(events, 42);
  Serial.print("events="); Serial.print(events.n);
  Serial.print(" duration="); Serial.print(dblbench::DUR);
  Serial.println("s (simulated time)");
  print_metrics("naive_fifo   ", dblbench::run_arm(events, false));
  print_metrics("deadband_link", dblbench::run_arm(events, true));
  unsigned long t1 = millis();
  Serial.print("wall_clock_ms_for_full_1800s_scenario=");
  Serial.println(t1 - t0);
  Serial.println("BENCH-DONE");
}

void loop() {
  // Idle heartbeat: one line per 10 s so a monitor can tell the
  // board is alive after the bench.
  static unsigned long last = 0;
  if (millis() - last >= 10000) {
    last = millis();
    Serial.println("ALIVE");
  }
}
