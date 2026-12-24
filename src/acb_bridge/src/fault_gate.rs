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
//!
//! Actuator faults (scensim #196, scensim docs/design/actuator-faults.md), scope A: CARLA has
//! one throttle, one brake and one steer, so they act on the control acb sends, in
//! `apply_control_command` before `send_control` (the free and the lockstep paths alike).
//! `drive_loss` and `drive_stuck` on `drive`, `brake_loss` on `brake`, `steer_stuck` and
//! `steer_assist_loss` on `steering`, with Fault.srv's `value` (NaN: the kind's default). A
//! brake circuit or wheel (`brake.front`, `brake.rear`, `brake.<fl|fr|rl|rr>`) is refused by
//! name: it would need the physics control, which the Keeper holds to the spec. A control
//! applied at a frame stamped in `(onset, end]` is faulted; a hold takes the value of the
//! window's first frame and lets go on the first frame outside it. `affected` counts the
//! window's frames by sim time, frames the main loop skipped included (scensim #370). A kind that takes no value (sensor_dropout, drive_stuck, steer_stuck)
//! ignores whatever `value` holds: an agent that sends none leaves ROS's 0.0. Each record of
//! an actuator fault names what CARLA does in its place (`approximation`).

use std::{
    collections::{BTreeMap, HashMap},
    sync::Mutex,
};

/// The sensor faults' one kind.
pub const SENSOR_DROPOUT: &str = "sensor_dropout";
/// Every kind the gate takes: the sensor fault, then the actuator faults (scensim #196).
pub const KINDS: [&str; 6] = [
    SENSOR_DROPOUT,
    "drive_loss",
    "drive_stuck",
    "brake_loss",
    "steer_stuck",
    "steer_assist_loss",
];
/// The brake targets CARLA cannot fault: it has one brake for the car (scope A).
pub const NOT_ON_CARLA: [&str; 6] = [
    "brake.front",
    "brake.rear",
    "brake.fl",
    "brake.fr",
    "brake.rl",
    "brake.rr",
];

/// An actuator kind's value: its name, default, and range `low..high` (high excluded; low
/// included when `low_in`).
struct Param {
    name: &'static str,
    default: f64,
    low: f64,
    high: f64,
    low_in: bool,
}

const REMAINING: Param = Param {
    name: "remaining",
    default: 0.0,
    low: 0.0,
    high: 1.0,
    low_in: true,
};

/// Each actuator kind: its target on CARLA, its value (None: takes none) and what CARLA does.
fn actuator_kind(kind: &str) -> Option<(&'static str, Option<Param>, &'static str)> {
    Some(match kind {
        "drive_loss" => (
            "drive",
            Some(REMAINING),
            "throttle x remaining (CARLA's engine follows the throttle; no regen on CARLA)",
        ),
        "drive_stuck" => (
            "drive",
            None,
            "throttle held at its value on the window's first frame",
        ),
        "brake_loss" => ("brake", Some(REMAINING), "brake x remaining"),
        "steer_stuck" => (
            "steering",
            None,
            "steer held at its value on the window's first frame",
        ),
        "steer_assist_loss" => (
            "steering",
            Some(Param {
                name: "rate",
                default: 0.2,
                low: 0.0,
                high: 1.0,
                low_in: false,
            }),
            "steering rate limit x rate (acb's SteerDynamics; CARLA's own ~150 deg/s wheel \
             slew when acb's limit is off)",
        ),
        _ => return None,
    })
}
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

/// A fault that has ended: its id, its sensor or target, and how many measurements it dropped
/// (a sensor fault) or frames it covered (an actuator fault).
#[derive(Debug, Clone, PartialEq)]
pub struct Done {
    pub id: String,
    pub sensor: String,
    pub affected: u64,
    /// An actuator fault's kind, value and approximation; None for a sensor fault.
    pub actuator: Option<ActuatorDone>,
}

/// What an actuator fault's record adds (scensim #196).
#[derive(Debug, Clone, PartialEq)]
pub struct ActuatorDone {
    pub kind: String,
    /// The value it ran with (the default when none was given); None for a kind without one.
    pub value: Option<f64>,
    /// What CARLA does in its place.
    pub approximation: String,
}

/// The three values of a control an actuator fault acts on (CARLA's VehicleControl's).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pedals {
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
}

pub struct FaultGate {
    /// CARLA key (carla_sensors.yaml's key) -> spec id
    ids: HashMap<String, String>,
    state: Mutex<State>,
}

#[derive(Default)]
struct State {
    now_ns: Option<i64>,
    /// The world's step, ns: the shortest interval seen between two frames (in synchronous
    /// mode, the fixed step plus CARLA's drift of about 1 ns a frame); None before two frames.
    step_ns: Option<i64>,
    active: BTreeMap<String, Active>,
    /// Actuator faults by target, apart from the sensors (`steering` is both a report and an
    /// actuator).
    actuators: BTreeMap<String, Actuator>,
    done: Vec<Done>,
    /// The frame stamp the last control went through `on_control` at (scensim #370).
    last_control_ns: Option<i64>,
}

struct Active {
    id: String,
    onset: i64,
    end: i64,
    affected: u64,
}

struct Actuator {
    id: String,
    kind: String,
    /// The value it runs with (the default when none was given); None for a kind without one.
    value: Option<f64>,
    onset: i64,
    end: i64,
    /// Frames of the window that have passed by sim time, skipped ones included.
    affected: u64,
    /// A hold's value, taken at the window's first control.
    held: Option<f32>,
}

impl Actuator {
    /// Whether the frame stamped `at_ns` is in the window. Its end has half a step of
    /// tolerance (scensim #363): CARLA's stamps gain about 1 ns a frame, so a window's last
    /// frame lands a few ns past `end` and was dropped (39 of 40 frames for 2 s). Keeping
    /// frames up to half a step past the end counts round(duration / step) frames and still
    /// leaves the frame a full step past it out. The onset is exact: the asking frame is out.
    fn covers(&self, at_ns: i64, step_ns: Option<i64>) -> bool {
        at_ns > self.onset && at_ns <= self.end + step_ns.unwrap_or(0) / 2
    }

    /// Counts the window's frames at the frame stamped `now_ns`, by sim time (scensim #370):
    /// the main loop takes the newest frame when it falls behind, and a frame it skipped was
    /// run on the faulted control all the same, so counting the frames the loop saw gave 39
    /// of 40 and 159 of 160. The frames passed are round((min(now, end) - onset) / step),
    /// which with the half-step rounding counts what `covers` would have counted had every
    /// frame been seen, a skipped last frame included. Before the step is known (a fault asked
    /// on the first frame), a covered frame counts one.
    fn count(&mut self, now_ns: i64, step_ns: Option<i64>) {
        if now_ns <= self.onset {
            return;
        }
        match step_ns.filter(|&s| s > 0) {
            Some(step) => {
                let elapsed = now_ns.min(self.end) - self.onset;
                let frames = ((elapsed as f64) / (step as f64)).round() as u64;
                self.affected = self.affected.max(frames);
            }
            None if self.covers(now_ns, step_ns) => self.affected += 1,
            None => {}
        }
    }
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
        if let Some(prev) = st.now_ns.filter(|&p| now_ns > p) {
            let d = now_ns - prev;
            st.step_ns = Some(st.step_ns.map_or(d, |s| s.min(d)));
        }
        st.now_ns = Some(now_ns);
        let step = st.step_ns;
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
                    actuator: None,
                });
            }
        }
        // an actuator fault counts the frames of its window by sim time (scensim #370)
        for a in st.actuators.values_mut() {
            a.count(now_ns, step);
        }
        let ended: Vec<String> = st
            .actuators
            .iter()
            .filter(|(_, a)| now_ns > a.end + GRACE_NS)
            .map(|(t, _)| t.clone())
            .collect();
        for target in ended {
            if let Some(a) = st.actuators.remove(&target) {
                let approximation = actuator_kind(&a.kind).map_or("", |k| k.2).to_string();
                st.done.push(Done {
                    id: a.id,
                    sensor: target,
                    affected: a.affected,
                    actuator: Some(ActuatorDone {
                        kind: a.kind,
                        value: a.value,
                        approximation,
                    }),
                });
            }
        }
    }

    /// A fault request (Fault.srv). `sensor` is a sensor fault's sensor or an actuator fault's
    /// target; `value` the kind's parameter, NaN for none (the kind's default).
    pub fn request(
        &self,
        id: &str,
        kind: &str,
        sensor: &str,
        duration_s: f64,
        value: f64,
    ) -> Answer {
        if !KINDS.contains(&kind) {
            return refuse(format!(
                "fault kind {kind:?}: acb implements {}",
                KINDS.join(", ")
            ));
        }
        if !(duration_s.is_finite() && duration_s > 0.0) {
            return refuse(format!(
                "duration {duration_s} s: a positive, finite sim time"
            ));
        }
        if kind != SENSOR_DROPOUT {
            return self.request_actuator(id, kind, sensor, duration_s, value);
        }
        // sensor_dropout takes no value and ignores whatever comes: an agent that does not
        // send one leaves ROS's 0.0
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

    fn request_actuator(
        &self,
        id: &str,
        kind: &str,
        target: &str,
        duration_s: f64,
        value: f64,
    ) -> Answer {
        let Some((valid, param, _)) = actuator_kind(kind) else {
            return refuse(format!("fault kind {kind:?}: not an actuator fault"));
        };
        if NOT_ON_CARLA.contains(&target) && kind == "brake_loss" {
            return refuse(format!(
                "{kind} on {target}: not available on CARLA, which has one brake for the \
                 whole car (a circuit or wheel would need the physics control); its targets: \
                 {valid}"
            ));
        }
        if target != valid {
            return refuse(format!(
                "{kind} has no target {target:?}; its targets: {valid}"
            ));
        }
        // a kind without a value ignores whatever comes (ROS's 0.0 from an agent that sends
        // none)
        let value = match param {
            None => None,
            Some(p) if value.is_nan() => Some(p.default),
            Some(p) => {
                let above = if p.low_in {
                    value >= p.low
                } else {
                    value > p.low
                };
                if !(value.is_finite() && above && value < p.high) {
                    return refuse(format!(
                        "{kind} {} {value:?}: in {}{}, {})",
                        p.name,
                        if p.low_in { "[" } else { "(" },
                        p.low,
                        p.high
                    ));
                }
                Some(value)
            }
        };
        let mut st = self.lock();
        let Some(now) = st.now_ns else {
            return refuse("no world frame yet".into());
        };
        if let Some(a) = st.actuators.get(target) {
            return refuse(format!("{target} is already faulted (fault {})", a.id));
        }
        let end = now + crate::clock::nanos(duration_s);
        st.actuators.insert(
            target.to_string(),
            Actuator {
                id: id.to_string(),
                kind: kind.to_string(),
                value,
                onset: now,
                end,
                affected: 0,
                held: None,
            },
        );
        Answer {
            applied: true,
            reason: String::new(),
            onset_sim_ns: now,
            end_sim_ns: end,
        }
    }

    /// The actuator faults in force at the frame stamped `at_ns` on the control acb is about
    /// to send: a loss scales its pedal, a hold keeps the value of the window's first control.
    /// With none in force the control is left untouched.
    pub fn on_control(&self, at_ns: i64, pedals: &mut Pedals) {
        let mut st = self.lock();
        st.last_control_ns = Some(at_ns);
        let step = st.step_ns;
        for a in st.actuators.values_mut() {
            if !a.covers(at_ns, step) {
                continue;
            }
            let remaining = a.value.unwrap_or(0.0) as f32;
            match a.kind.as_str() {
                "drive_loss" => pedals.throttle *= remaining,
                "brake_loss" => pedals.brake *= remaining,
                "drive_stuck" => pedals.throttle = *a.held.get_or_insert(pedals.throttle),
                "steer_stuck" => pedals.steer = *a.held.get_or_insert(pedals.steer),
                // steer_assist_loss acts in the steering dynamics (steer_rate_factor)
                _ => {}
            }
        }
    }

    /// Whether the control CARLA holds must be sent again at the frame stamped `at_ns`
    /// (scensim #370): a pedal fault's window starts or ends between the frame the last
    /// control went through `on_control` at and this one. CARLA holds the last control it was
    /// sent until another replaces it, and no command may come for a frame: the world pauses
    /// while a fault is asked, and once it resumes it catches up faster than real time, so
    /// Autoware's command for the window's first frame arrives after acb has taken the
    /// next. In all fifteen v3 runs CARLA then ran the unfaulted onset control for one more
    /// tick. The main loop asks this after the spin and, when true, sends the last control
    /// again through `on_control`. steer_assist_loss acts in the steering dynamics, on the
    /// next command, and is left out. False before any control.
    pub fn needs_resend(&self, at_ns: i64) -> bool {
        let st = self.lock();
        let Some(last) = st.last_control_ns else {
            return false;
        };
        let step = st.step_ns;
        last != at_ns
            && st.actuators.values().any(|a| {
                a.kind != "steer_assist_loss" && a.covers(at_ns, step) != a.covers(last, step)
            })
    }

    /// steer_assist_loss's rate at the frame stamped `at_ns`, None when none is in force: the
    /// steering dynamics then run at that share of their rate limit.
    pub fn steer_rate_factor(&self, at_ns: i64) -> Option<f32> {
        let st = self.lock();
        st.actuators
            .values()
            .find(|a| a.kind == "steer_assist_loss" && a.covers(at_ns, st.step_ns))
            .and_then(|a| a.value)
            .map(|v| v as f32)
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

fn refuse(reason: String) -> Answer {
    Answer {
        applied: false,
        reason,
        onset_sim_ns: 0,
        end_sim_ns: 0,
    }
}

/// An ended fault as the `fault_done` topic carries it: one JSON object. An actuator fault's
/// adds its kind, its value (null for none) and CARLA's approximation.
pub fn done_json(done: &Done) -> String {
    let mut v =
        serde_json::json!({"id": done.id, "sensor": done.sensor, "affected": done.affected});
    if let Some(a) = &done.actuator {
        v["kind"] = a.kind.clone().into();
        // a non-finite value cannot be one (the gate refuses it), and serde_json writes null
        v["value"] = a.value.into();
        v["approximation"] = a.approximation.clone().into();
    }
    v.to_string()
}

/// The Fault service's answer to a request, through the gate.
pub fn answer(
    gate: &FaultGate,
    req: &sim_vehicle_interfaces::srv::fault::Fault_Request,
) -> sim_vehicle_interfaces::srv::fault::Fault_Response {
    let a = gate.request(&req.id, &req.kind, &req.sensor, req.duration_s, req.value);
    if a.applied {
        tracing::info!(
            "fault {} {} on {} for {} s (value {}): from sim {} ns to {} ns (scensim #198, #196)",
            req.id,
            req.kind,
            req.sensor,
            req.duration_s,
            req.value,
            a.onset_sim_ns,
            a.end_sim_ns
        );
    } else {
        tracing::warn!(
            "fault {} refused: {} (scensim #198, #196)",
            req.id,
            a.reason
        );
    }
    sim_vehicle_interfaces::srv::fault::Fault_Response {
        applied: a.applied,
        reason: a.reason,
        onset_sim_ns: a.onset_sim_ns,
        end_sim_ns: a.end_sim_ns,
    }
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
        use sim_vehicle_interfaces::srv::fault::Fault_Request;
        let g = gate.clone();
        let service = node.create_service::<sim_vehicle_interfaces::srv::Fault, _>(
            Self::SERVICE_NAME,
            move |req: Fault_Request| answer(&g, &req),
        )?;
        let done = node.create_publisher::<std_msgs::msg::String>(Self::DONE_TOPIC.reliable())?;
        tracing::info!(
            "  Serving: {} (sensor and actuator faults; {} when one ends)",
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
            match &d.actuator {
                None => tracing::info!(
                    "fault {} on {} ended: {} measurement(s) dropped (scensim #198)",
                    d.id,
                    d.sensor,
                    d.affected
                ),
                Some(a) => tracing::info!(
                    "fault {} {} on {} ended: {} frame(s), as {} (scensim #196)",
                    d.id,
                    a.kind,
                    d.sensor,
                    d.affected,
                    a.approximation
                ),
            }
            if let Err(e) = self.done.publish(&std_msgs::msg::String {
                data: done_json(&d),
            }) {
                tracing::error!("fault_done not published: {e:?}");
            }
        }
    }
}
