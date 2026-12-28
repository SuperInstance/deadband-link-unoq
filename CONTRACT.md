# CONTRACT — deadband-link-unoq

What a caller may rely on, and what the implementations refuse to do.
Two implementations, one policy: the C++ header
(`arduino/src/deadband_link_unoq.h`) and the Rust mirror (`src/lib.rs`).
`tests/crosscheck.rs` pins them decision-for-decision on a scripted
stream; any semantic change must update both and the pin.

## Semantics (both implementations)

- **Deadband admission.** A sample is admitted iff it is the channel's
  first sample, or `|value − last_sent| >= delta`, or
  `t − last_sent_t >= heartbeat_s`. Admission updates `last_sent*` to
  the admitted sample. Comparison is against the last **sent** value,
  never the last seen value.
- **Alarms bypass.** Priority `Alarm` records skip the deadband check
  entirely (the caller routes them straight to the queue).
- **Queue eviction.** On overflow: the victim is the lowest-priority,
  oldest record. If the newcomer's priority is >= the victim's, the
  victim is evicted and the newcomer queued; otherwise the newcomer is
  refused. Either way `dropped` increments by exactly 1. Drops are
  counted, never silent, never panics.
- **Frame packing.** `pop_frame` removes up to `max_recs` records,
  highest priority first, FIFO within a class. Records are never
  split. `pop_fifo` is the naive baseline order.
- **Ledger.** Per window: `gamma + H == C` in packets and in bytes.
  `spend` may only be called after `afford` returns true; the API has
  no path that overspends a window.

## Bounds

- No heap allocation, no recursion, no unbounded loops: every call is
  O(N) in the compile-time queue capacity or O(1).
- Queue capacity, channel count and MTU are compile-time parameters.
  The bench configuration (6 channels, queue 256, MTU 80) uses
  256 × 12 B of queue state plus 96 KiB of static event storage in
  the bench sketch (the policy itself needs no event storage).

## Refusals / non-goals

- No wall-clock assumptions: all times are caller-supplied seconds.
- No radio, no serial, no OS calls in the policy code. The sketch's
  `Serial` use is confined to the example.
- The bench's event generator (splitmix64) is a *scenario*, not part
  of the policy contract; its streams differ in detail from the
  Python reference sim (Mersenne Twister) by design and by statement.
