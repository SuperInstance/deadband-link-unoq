//! Cross-implementation pin: the scripted, PRNG-free stream below is
//! pushed through this Rust mirror, and the expected decision for
//! every sample was produced by running the C++ header
//! (`arduino/src/deadband_link_unoq.h`, driver: scripted.cpp in the
//! crate's development notes). If the two implementations ever drift,
//! this test fails on the exact sample where they diverge.

use deadband_link_unoq::{ChannelCfg, Deadband, Priority, Queue, Record};

#[test]
fn rust_mirror_matches_cpp_header_on_scripted_stream() {
    let cfgs = [
        ChannelCfg {
            delta: 5,
            heartbeat_s: 120,
        },
        ChannelCfg {
            delta: 3,
            heartbeat_s: 60,
        },
        ChannelCfg {
            delta: 40,
            heartbeat_s: 30,
        },
    ];
    let mut db = Deadband::<3>::new(cfgs);
    let mut q = Queue::<8>::new();

    // (t, ch, value, pri, expected_send, expected_queue_len_after)
    let script: [(i32, u8, i32, Priority, bool, Option<usize>); 14] = [
        (0, 0, 200, Priority::Telemetry, true, Some(1)),
        (10, 0, 202, Priority::Telemetry, false, None),
        (20, 0, 206, Priority::Telemetry, true, Some(2)),
        (30, 0, 207, Priority::Telemetry, false, None),
        (140, 0, 207, Priority::Telemetry, true, Some(3)), // heartbeat: 140-20 >= 120
        (150, 0, 100, Priority::Alarm, true, Some(4)),     // alarms bypass
        (0, 1, 0, Priority::Telemetry, true, Some(5)),
        (5, 1, 2, Priority::Telemetry, false, None),
        (10, 1, 5, Priority::Telemetry, true, Some(6)),
        (70, 1, 5, Priority::Telemetry, true, Some(7)), // heartbeat: 70-10 >= 60
        (0, 2, 10, Priority::Telemetry, true, Some(8)),
        (1, 2, 20, Priority::Telemetry, false, None),
        (2, 2, 90, Priority::Telemetry, true, Some(8)), // overflow: evicts oldest (ch0 v200)
        (3, 2, 95, Priority::Telemetry, false, None),
    ];
    for (t, ch, v, pri, expect_send, expect_len) in script {
        let send = pri == Priority::Alarm || db.offer(ch, v, t);
        assert_eq!(send, expect_send, "t={t} ch={ch} v={v}");
        if send {
            assert!(q.push(Record {
                t_gen: t,
                ch,
                pri,
                value: v
            }));
            assert_eq!(q.len, expect_len.unwrap(), "t={t} ch={ch} v={v}");
        }
    }
    assert_eq!(q.dropped, 1);

    // Frame: alarm first, then FIFO within telemetry — and the evicted
    // ch0/v200 record is gone.
    let mut out = [Record {
        t_gen: 0,
        ch: 0,
        pri: Priority::Telemetry,
        value: 0,
    }; 8];
    let n = q.pop_frame(&mut out, 8);
    assert_eq!(n, 8);
    let got: Vec<(u8, i32, Priority)> = out[..n].iter().map(|r| (r.ch, r.value, r.pri)).collect();
    assert_eq!(
        got,
        vec![
            (0, 100, Priority::Alarm),
            (0, 206, Priority::Telemetry),
            (0, 207, Priority::Telemetry),
            (1, 0, Priority::Telemetry),
            (1, 5, Priority::Telemetry),
            (1, 5, Priority::Telemetry),
            (2, 10, Priority::Telemetry),
            (2, 90, Priority::Telemetry),
        ]
    );
}
