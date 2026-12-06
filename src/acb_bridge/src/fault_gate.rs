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

use std::collections::{BTreeMap, HashMap};
use std::sync::Mutex;

/// The one kind scope B implements.
pub const SENSOR_DROPOUT: &str = "sensor_dropout";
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
        let _ = ids;
        FaultGate {
            ids: HashMap::new(),
            state: Mutex::new(State::default()),
        }
    }

    /// The sensors and reports a fault may name, sorted.
    pub fn known(&self) -> Vec<String> {
        Vec::new()
    }

    /// A world frame at sim time `now_ns` (BASE_NS included): faults that ended before it
    /// move to `take_done`.
    pub fn on_frame(&self, now_ns: i64) {
        let _ = now_ns;
    }

    /// A fault request (Fault.srv).
    pub fn request(&self, id: &str, kind: &str, sensor: &str, duration_s: f64) -> Answer {
        let _ = (id, kind, sensor, duration_s);
        Answer {
            applied: false,
            reason: String::new(),
            onset_sim_ns: 0,
            end_sim_ns: 0,
        }
    }

    /// Whether the measurement of `key` (a CARLA key, or a report's name) stamped `stamp_ns`
    /// goes out; a dropped one is counted against its fault.
    pub fn pass(&self, key: &str, stamp_ns: i64) -> bool {
        let _ = (key, stamp_ns);
        true
    }

    /// The faults that have ended since the last call.
    pub fn take_done(&self) -> Vec<Done> {
        Vec::new()
    }
}
