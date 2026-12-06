//! The pilot in lockstep (scensim #201 part a): the ego's control is applied on a named frame.
//!
//! Free-running, acb applies a control command when it arrives, and the world server's next
//! tick races it: the same scenario replayed lands the pilot's first throttle on frame 0 or 1.
//! In lockstep acb is a follower of the world server's tick gate (scensim_carla_world
//! `tick_gate.rs`). For each frame k it
//!
//! 1. publishes the frame's clock, odometry, status and sensors, as free-running;
//! 2. waits, bounded, for the control the pilot stamped with frame k's stamp (the pilot copies
//!    the odometry's header stamp, so the match is exact integer nanoseconds);
//! 3. applies it synchronously, so CARLA holds it before acb answers;
//! 4. sends `DONE <k>` to the gate, which holds tick k + 1 until then.
//!
//! acb sends no commands on the gate: the ego is not a COMMANDED body, so the gate's owner rule
//! never sees it. A control stamped for a later frame is kept for that frame; one for an earlier
//! frame is stale and dropped. A wait that runs out keeps the last control, logs a miss and
//! answers the gate anyway: a miss makes the run an error run (`pilot_lag`, scensim), it does
//! not stop the simulation.

use std::{
    collections::BTreeMap,
    io::Write,
    net::UdpSocket,
    time::{Duration, Instant},
};

/// A ROS stamp as integer nanoseconds: what the pilot copies and acb matches, never a float.
pub fn stamp_ns(t: &builtin_interfaces::msg::Time) -> i64 {
    t.sec as i64 * 1_000_000_000 + t.nanosec as i64
}

/// Controls by the stamp of the frame they answer.
#[derive(Debug)]
pub struct ControlQueue<T> {
    by_stamp: BTreeMap<i64, T>,
    /// controls that arrived for a frame already answered, dropped
    pub stale: u64,
}

impl<T> Default for ControlQueue<T> {
    fn default() -> Self {
        Self {
            by_stamp: BTreeMap::new(),
            stale: 0,
        }
    }
}

impl<T> ControlQueue<T> {
    /// A control for the frame stamped `stamp`; a second one for the same frame replaces the
    /// first (the newest answer to a frame is the pilot's answer).
    pub fn push(&mut self, stamp: i64, item: T) {
        self.by_stamp.insert(stamp, item);
    }

    /// The control stamped exactly `stamp`, if it is here. Older ones are dropped as stale;
    /// later ones stay for their frames.
    pub fn take(&mut self, stamp: i64) -> Option<T> {
        let later = self.by_stamp.split_off(&stamp);
        self.stale += self.by_stamp.len() as u64;
        self.by_stamp = later;
        self.by_stamp.remove(&stamp)
    }

    /// Drops what answers frames up to `stamp` (a frame answered without its control).
    pub fn forget_through(&mut self, stamp: i64) {
        let later = self.by_stamp.split_off(&(stamp + 1));
        self.stale += self.by_stamp.len() as u64;
        self.by_stamp = later;
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.by_stamp.len()
    }

    pub fn is_empty(&self) -> bool {
        self.by_stamp.is_empty()
    }
}

/// One frame's answer, as the per-frame log writes it.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameAnswer {
    pub frame: u64,
    pub stamp_ns: i64,
    /// the stamp of the control applied before `DONE`, None on a miss
    pub applied_ns: Option<i64>,
    pub wait_ms: f64,
    pub miss: bool,
}

/// What a frame's answer does with the outside world: the ROS spin that delivers controls,
/// the synchronous apply, and the gate.
pub trait Port<T> {
    /// Runs the ready ROS callbacks, which push controls into the shared queue.
    fn poll(&mut self);
    /// Applies the control synchronously: CARLA holds it when this returns.
    fn apply(&mut self, control: T) -> crate::error::Result<()>;
    /// `DONE <frame>`.
    fn done(&mut self, frame: u64) -> crate::error::Result<()>;
}

/// Frame `frame`'s answer: wait up to `bound` for the control stamped `stamp`, apply it, then
/// tell the gate. A control for a later frame that arrives first stays queued.
pub fn answer_frame<T, P: Port<T>>(
    port: &mut P,
    queue: &std::sync::Mutex<ControlQueue<T>>,
    frame: u64,
    stamp: i64,
    bound: Duration,
) -> crate::error::Result<FrameAnswer> {
    let start = Instant::now();
    let control = loop {
        if let Some(c) = queue.lock().unwrap().take(stamp) {
            break Some(c);
        }
        if start.elapsed() >= bound {
            queue.lock().unwrap().forget_through(stamp);
            break None;
        }
        port.poll();
    };
    let wait_ms = start.elapsed().as_secs_f64() * 1e3;
    let miss = control.is_none();
    if let Some(c) = control {
        port.apply(c)?;
    }
    port.done(frame)?;
    Ok(FrameAnswer {
        frame,
        stamp_ns: stamp,
        applied_ns: (!miss).then_some(stamp),
        wait_ms,
        miss,
    })
}

/// acb's side of the tick gate: `HELLO`, `DONE <frame>`, `BYE`, no commands.
pub struct GateFollower {
    socket: UdpSocket,
}

impl GateFollower {
    /// Joins the gate at `addr` (`host:port`, scensim's `SCENSIM_TICK_GATE`).
    pub fn join(addr: &str) -> crate::error::Result<Self> {
        let io = |e: std::io::Error| crate::error::BridgeError::Other(Box::new(e));
        let socket = UdpSocket::bind("127.0.0.1:0")
            .or_else(|_| UdpSocket::bind("0.0.0.0:0"))
            .map_err(io)?;
        socket.connect(addr).map_err(io)?;
        let me = Self { socket };
        me.send("HELLO")?;
        Ok(me)
    }

    fn send(&self, text: &str) -> crate::error::Result<()> {
        self.socket
            .send(text.as_bytes())
            .map_err(|e| crate::error::BridgeError::Other(Box::new(e)))?;
        Ok(())
    }

    pub fn done(&self, frame: u64) -> crate::error::Result<()> {
        self.send(&format!("DONE {frame}"))
    }

    pub fn leave(&self) {
        let _ = self.send("BYE");
    }
}

impl Drop for GateFollower {
    fn drop(&mut self) {
        self.leave();
    }
}

/// One vehicle session's lockstep: the shared control queue, the gate (joined on the pilot's
/// first control, so the gate never waits for a pilot that has not started), the client the
/// controls go through synchronously, the bound and the log.
pub struct Session {
    pub queue: std::sync::Arc<std::sync::Mutex<crate::vehicle_control::LockstepQueue>>,
    gate_addr: String,
    gate: Option<GateFollower>,
    pub client: std::sync::Mutex<carla::client::Client>,
    pub bound: Duration,
    log: Option<FrameLog>,
    pub frames: u64,
    pub misses: u64,
}

impl Session {
    pub fn start(
        gate_addr: &str,
        client: carla::client::Client,
        wait_ms: f64,
        log_path: &str,
    ) -> crate::error::Result<Self> {
        let log = if log_path.is_empty() {
            None
        } else {
            Some(FrameLog::create(std::path::Path::new(log_path))?)
        };
        Ok(Self {
            queue: Default::default(),
            gate_addr: gate_addr.to_string(),
            gate: None,
            client: std::sync::Mutex::new(client),
            bound: Duration::from_secs_f64(wait_ms.max(0.0) / 1e3),
            log,
            frames: 0,
            misses: 0,
        })
    }

    /// Whether acb has joined the gate: from the pilot's first control on.
    pub fn joined(&mut self) -> crate::error::Result<bool> {
        if self.gate.is_none() && !self.queue.lock().unwrap().is_empty() {
            self.gate = Some(GateFollower::join(&self.gate_addr)?);
            tracing::info!(
                "Lockstep: the pilot's first control is here; following the tick gate at {} \
                 (scensim #201)",
                self.gate_addr
            );
        }
        Ok(self.gate.is_some())
    }

    pub fn done(&self, frame: u64) -> crate::error::Result<()> {
        match &self.gate {
            Some(g) => g.done(frame),
            None => Ok(()),
        }
    }

    pub fn record(&mut self, a: &FrameAnswer) {
        self.frames += 1;
        self.misses += a.miss as u64;
        if a.miss {
            tracing::warn!(
                "Lockstep: no control stamped for frame {} ({} ns) within {:.0} ms; the gate \
                 was answered with the last one (a pilot_lag miss)",
                a.frame,
                a.stamp_ns,
                a.wait_ms
            );
        }
        let stale = self.queue.lock().unwrap().stale;
        if let Some(log) = self.log.as_mut() {
            if let Err(e) = log.write(a, stale) {
                tracing::warn!("Lockstep log write failed: {e}");
            }
        }
    }
}

/// The per-frame log (JSON lines): each frame's answer, read by scensim into the run's
/// `pilots.<entity>.lockstep`.
pub struct FrameLog {
    out: std::fs::File,
}

impl FrameLog {
    pub fn create(path: &std::path::Path) -> crate::error::Result<Self> {
        Ok(Self {
            out: std::fs::File::create(path)
                .map_err(|e| crate::error::BridgeError::Other(Box::new(e)))?,
        })
    }

    pub fn write(&mut self, a: &FrameAnswer, stale: u64) -> crate::error::Result<()> {
        let line = format!(
            "{{\"frame\":{},\"stamp_ns\":{},\"applied_ns\":{},\"wait_ms\":{:.3},\"miss\":{},\"stale\":{}}}",
            a.frame,
            a.stamp_ns,
            a.applied_ns.map_or("null".to_string(), |s| s.to_string()),
            a.wait_ms,
            a.miss,
            stale
        );
        writeln!(self.out, "{line}").map_err(|e| crate::error::BridgeError::Other(Box::new(e)))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use std::sync::{Arc, Mutex};

    type Q = Arc<Mutex<ControlQueue<&'static str>>>;

    /// A port whose spin delivers scripted controls, one batch per poll.
    struct Script {
        queue: Q,
        deliveries: Vec<Vec<(i64, &'static str)>>,
        events: Vec<String>,
    }

    impl Port<&'static str> for Script {
        fn poll(&mut self) {
            if !self.deliveries.is_empty() {
                for (s, c) in self.deliveries.remove(0) {
                    self.queue.lock().unwrap().push(s, c);
                }
            }
        }
        fn apply(&mut self, control: &'static str) -> crate::error::Result<()> {
            self.events.push(format!("apply {control}"));
            Ok(())
        }
        fn done(&mut self, frame: u64) -> crate::error::Result<()> {
            self.events.push(format!("DONE {frame}"));
            Ok(())
        }
    }

    const K: i64 = 1_000_050_000_000;
    const K1: i64 = 1_000_100_000_000;

    #[test]
    fn done_comes_after_the_k_stamped_control_is_applied() {
        let q: Q = Arc::default();
        let mut port = Script {
            queue: q.clone(),
            deliveries: vec![vec![], vec![(K, "k")]],
            events: vec![],
        };
        let a = answer_frame(&mut port, &q, 7, K, Duration::from_secs(1)).unwrap();
        assert_eq!(port.events, vec!["apply k", "DONE 7"]);
        assert_eq!(a.applied_ns, Some(K));
        assert!(!a.miss);
    }

    #[test]
    fn a_control_for_k_plus_1_that_arrives_first_waits_for_its_frame() {
        // 118's case: the pilot publishes k + 1 before acb has finished k
        let q: Q = Arc::default();
        let mut port = Script {
            queue: q.clone(),
            deliveries: vec![vec![(K1, "k+1")], vec![(K, "k")]],
            events: vec![],
        };
        answer_frame(&mut port, &q, 7, K, Duration::from_secs(1)).unwrap();
        assert_eq!(port.events, vec!["apply k", "DONE 7"]);
        assert_eq!(q.lock().unwrap().len(), 1);
        answer_frame(&mut port, &q, 8, K1, Duration::from_secs(1)).unwrap();
        assert_eq!(
            port.events,
            vec!["apply k", "DONE 7", "apply k+1", "DONE 8"]
        );
        assert!(q.lock().unwrap().is_empty());
        assert_eq!(q.lock().unwrap().stale, 0);
    }

    #[test]
    fn a_miss_answers_the_gate_without_applying_and_drops_the_late_one() {
        let q: Q = Arc::default();
        let mut port = Script {
            queue: q.clone(),
            deliveries: vec![],
            events: vec![],
        };
        let a = answer_frame(&mut port, &q, 7, K, Duration::from_millis(5)).unwrap();
        assert!(a.miss);
        assert_eq!(a.applied_ns, None);
        assert_eq!(port.events, vec!["DONE 7"]);
        let mut q = q.lock().unwrap();
        q.push(K, "late k"); // arrives after frame k was answered
        q.push(K1, "k+1");
        assert_eq!(q.take(K1), Some("k+1"));
        assert_eq!(q.stale, 1);
    }

    #[test]
    fn the_match_is_exact_never_the_newest() {
        let mut q = ControlQueue::default();
        q.push(K - 1, "one ns early");
        assert_eq!(q.take(K), None);
        assert_eq!(q.stale, 1);
    }

    #[test]
    fn stamps_are_integer_nanoseconds() {
        let t = builtin_interfaces::msg::Time {
            sec: 1000,
            nanosec: 50_000_000,
        };
        assert_eq!(stamp_ns(&t), K);
    }

    #[test]
    fn the_follower_speaks_the_gate_s_words() {
        let gate = UdpSocket::bind("127.0.0.1:0").unwrap();
        gate.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let addr = gate.local_addr().unwrap().to_string();
        let mut buf = [0u8; 64];
        {
            let f = GateFollower::join(&addr).unwrap();
            let n = gate.recv(&mut buf).unwrap();
            assert_eq!(&buf[..n], b"HELLO");
            f.done(4018).unwrap();
            let n = gate.recv(&mut buf).unwrap();
            assert_eq!(&buf[..n], b"DONE 4018");
        }
        let n = gate.recv(&mut buf).unwrap();
        assert_eq!(&buf[..n], b"BYE");
    }
}
