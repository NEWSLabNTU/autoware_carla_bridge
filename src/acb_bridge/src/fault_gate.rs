//! Sensor faults on the vehicle side (scensim #198, scensim docs/design/sensor-faults.md).
//!
//! A scenario's `scensim.fault` reaches acb as a `sim_vehicle_interfaces/srv/Fault` call. The
//! gate holds the active faults by the spec's sensor id and decides, for every measurement a
//! sensor is about to publish, from its stamp alone, whether it goes out.
//!
//! A fault asked for while the latest world frame is at sim time `t` covers the measurements
//! stamped in `(t, t + duration]`: in lockstep the world does not step while the call is
//! answered, so the window starts at the next frame, the same frame on every repeat of a run.
//! At 20 Hz a 1.5 s dropout drops 30 frames' measurements. The answer gives `onset_sim_ns` =
//! `t` and `end_sim_ns` = `t + duration`.
//!
//! Sensors are named by the spec's id (carla_sensors.yaml's `id`; `top`, `camera6`, `imu`,
//! `gnss` on the Model 3), and the two reports acb publishes by `velocity` and `steering`.
//! The gate runs on CARLA's sensor threads: it takes its lock briefly and never waits.

use std::{
    collections::{BTreeMap, HashMap},
    sync::Mutex,
};

/// The one kind scope B implements.
pub const SENSOR_DROPOUT: &str = "sensor_dropout";
/// How long past its end a fault is kept before it is reported done, ns.
pub const GRACE_NS: i64 = 1_000_000_000;
/// The reports acb publishes besides its sensors, by the names a fault gives them.
pub const REPORTS: [&str; 2] = ["velocity", "steering"];

/// The answer to a fault request (Fault.srv's response).
#[derive(Debug, Clone, PartialEq)]
pub struct Answer {
    pub applied: bool,
    pub reason: String,
    pub onset_sim_ns: i64,
    pub end_sim_ns: i64,
}

/// A fault that has ended: its id and how many measurements it dropped.
#[derive(Debug, Clone, PartialEq)]
pub struct Done {
    pub id: String,
    pub sensor: String,
    pub affected: u64,
}

pub struct FaultGate {
    /// CARLA key (carla_sensors.yaml's key) -> spec id
    ids: HashMap<String, String>,
    state: Mutex<State>,
}

#[derive(Default)]
struct State {
    now_ns: Option<i64>,
    active: BTreeMap<String, Active>,
    done: Vec<Done>,
}

struct Active {
    id: String,
    onset: i64,
    end: i64,
    affected: u64,
}

impl FaultGate {
    /// `ids`: each sensor's CARLA key and its spec id.
    pub fn new(ids: HashMap<String, String>) -> Self {
        FaultGate {
            ids,
            state: Mutex::new(State::default()),
        }
    }

    /// The sensors and reports a fault may name, sorted.
    pub fn known(&self) -> Vec<String> {
        let mut out: Vec<String> = self.ids.values().cloned().collect();
        out.extend(REPORTS.iter().map(|r| r.to_string()));
        out.sort();
        out.dedup();
        out
    }

    /// A world frame at sim time `now_ns` (BASE_NS included): faults that ended before it
    /// move to `take_done`.
    pub fn on_frame(&self, now_ns: i64) {
        let mut st = self.lock();
        st.now_ns = Some(now_ns);
        let ended: Vec<String> = st
            .active
            .iter()
            // a measurement of a frame inside the window may reach its sensor thread after
            // the next frame does: the fault stays until GRACE_NS past its end
            .filter(|(_, a)| now_ns > a.end + GRACE_NS)
            .map(|(s, _)| s.clone())
            .collect();
        for sensor in ended {
            if let Some(a) = st.active.remove(&sensor) {
                st.done.push(Done {
                    id: a.id,
                    sensor,
                    affected: a.affected,
                });
            }
        }
    }

    /// A fault request (Fault.srv).
    pub fn request(&self, id: &str, kind: &str, sensor: &str, duration_s: f64) -> Answer {
        let refuse = |reason: String| Answer {
            applied: false,
            reason,
            onset_sim_ns: 0,
            end_sim_ns: 0,
        };
        if kind != SENSOR_DROPOUT {
            return refuse(format!(
                "fault kind {kind:?}: acb implements {SENSOR_DROPOUT} only"
            ));
        }
        if !(duration_s.is_finite() && duration_s > 0.0) {
            return refuse(format!(
                "duration {duration_s} s: a positive, finite sim time"
            ));
        }
        if sensor.starts_with("ecu.") {
            return refuse(format!(
                "{sensor}: the ECU does not drive the car on CARLA (CARLA's physics does)"
            ));
        }
        if !self.known().iter().any(|k| k == sensor) {
            return refuse(format!(
                "no sensor {sensor:?} on this car; its sensors and reports: {}",
                self.known().join(", ")
            ));
        }
        let mut st = self.lock();
        let Some(now) = st.now_ns else {
            return refuse("no world frame yet".into());
        };
        if let Some(a) = st.active.get(sensor) {
            return refuse(format!("{sensor} is already faulted (fault {})", a.id));
        }
        let end = now + crate::clock::nanos(duration_s);
        st.active.insert(
            sensor.to_string(),
            Active {
                id: id.to_string(),
                onset: now,
                end,
                affected: 0,
            },
        );
        Answer {
            applied: true,
            reason: String::new(),
            onset_sim_ns: now,
            end_sim_ns: end,
        }
    }

    /// Whether the measurement of `key` (a CARLA key, or a report's name) stamped `stamp_ns`
    /// goes out; a dropped one is counted against its fault.
    pub fn pass(&self, key: &str, stamp_ns: i64) -> bool {
        let sensor = self.ids.get(key).map(String::as_str).unwrap_or(key);
        let mut st = self.lock();
        match st.active.get_mut(sensor) {
            Some(a) if stamp_ns > a.onset && stamp_ns <= a.end => {
                a.affected += 1;
                false
            }
            _ => true,
        }
    }

    /// The faults that have ended since the last call.
    pub fn take_done(&self) -> Vec<Done> {
        std::mem::take(&mut self.lock().done)
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        // a sensor thread that panicked holding it leaves the state as it was: keep going
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// An ended fault as the `fault_done` topic carries it: one JSON object.
pub fn done_json(done: &Done) -> String {
    serde_json::json!({"id": done.id, "sensor": done.sensor, "affected": done.affected}).to_string()
}

/// A ROS stamp's sim time, ns (BASE_NS included), as the gate compares it.
pub fn stamp_ns(stamp: &builtin_interfaces::msg::Time) -> i64 {
    stamp.sec as i64 * 1_000_000_000 + stamp.nanosec as i64
}

/// The fault service on acb's node (`sim_vehicle_interfaces/srv/Fault`) and the `fault_done`
/// topic. Requests are answered while the executor spins, which is the main loop's job, between
/// frames: in lockstep the world does not step while one is answered.
pub struct FaultService {
    _service: rclrs::Service<sim_vehicle_interfaces::srv::Fault>,
    done: rclrs::Publisher<std_msgs::msg::String>,
    gate: std::sync::Arc<FaultGate>,
}

impl FaultService {
    pub const SERVICE_NAME: &'static str = "/scensim/vehicle/fault";
    pub const DONE_TOPIC: &'static str = "/scensim/vehicle/fault_done";

    pub fn new(node: &rclrs::Node, gate: std::sync::Arc<FaultGate>) -> crate::Result<Self> {
        use rclrs::IntoPrimitiveOptions;
        use sim_vehicle_interfaces::srv::fault::{Fault_Request, Fault_Response};
        let g = gate.clone();
        let service = node.create_service::<sim_vehicle_interfaces::srv::Fault, _>(
            Self::SERVICE_NAME,
            move |req: Fault_Request| {
                let a = g.request(&req.id, &req.kind, &req.sensor, req.duration_s);
                if a.applied {
                    tracing::info!(
                        "fault {} {} on {} for {} s: from sim {} ns to {} ns (scensim #198)",
                        req.id,
                        req.kind,
                        req.sensor,
                        req.duration_s,
                        a.onset_sim_ns,
                        a.end_sim_ns
                    );
                } else {
                    tracing::warn!("fault {} refused: {} (scensim #198)", req.id, a.reason);
                }
                Fault_Response {
                    applied: a.applied,
                    reason: a.reason,
                    onset_sim_ns: a.onset_sim_ns,
                    end_sim_ns: a.end_sim_ns,
                }
            },
        )?;
        let done = node.create_publisher::<std_msgs::msg::String>(Self::DONE_TOPIC.reliable())?;
        tracing::info!(
            "  Serving: {} (sensor faults; {} when one ends)",
            Self::SERVICE_NAME,
            Self::DONE_TOPIC
        );
        Ok(Self {
            _service: service,
            done,
            gate,
        })
    }

    /// A world frame: the gate's clock, and the faults that ended go out on `fault_done`.
    pub fn on_frame(&self, now_ns: i64) {
        self.gate.on_frame(now_ns);
        for d in self.gate.take_done() {
            tracing::info!(
                "fault {} on {} ended: {} measurement(s) dropped (scensim #198)",
                d.id,
                d.sensor,
                d.affected
            );
            if let Err(e) = self.done.publish(&std_msgs::msg::String {
                data: done_json(&d),
            }) {
                tracing::error!("fault_done not published: {e:?}");
            }
        }
    }
}
