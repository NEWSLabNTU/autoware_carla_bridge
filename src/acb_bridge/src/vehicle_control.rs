/// Vehicle control integration for Autoware-CARLA bridge
///
/// This module owns the whole vehicle interface: every `/control/command/*` topic the
/// bridge honours and every `/vehicle/status/*` topic it reports on. Nothing else in the
/// crate may publish to those topics -- two publishers on one topic inside one process is
/// the `/clock` regression all over again (see `docs/roadmap/011-robustness.md`).
///
/// This module handles:
/// - Subscribing to Autoware control, gear, turn-indicator and hazard-light commands
/// - Applying them to the CARLA vehicle, including its light state
/// - Publishing vehicle status back to Autoware
use crate::command_watchdog::{CommandWatchdog, Verdict};
use crate::error::Result;
use carla::{
    client::{ActorBase, Map, Vehicle, World},
    rpc::{VehicleControl, VehicleLightState, VehicleWheelLocation},
};
use rclrs::IntoPrimitiveOptions;
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant},
};

/// Fall back maximum steering tire angle in radians (~70 degrees).
///
/// Only used when CARLA will not answer `physics_control` -- the real value comes from
/// the wheels of the vehicle that actually spawned. See `docs/issues/006-*`.
const FALLBACK_MAX_STEER_ANGLE: f32 = 1.22;

/// Maximum expected acceleration magnitude for throttle/brake mapping (m/s²)
const MAX_ACCEL: f32 = 3.0;

/// Deceleration the command watchdog stops the vehicle with (m/s^2): Autoware's own MRM
/// emergency stop target (`mrm_emergency_stop_operator`'s `target_acceleration`, -2.5), so
/// a vehicle that loses its commands stops the way Autoware itself would have stopped it.
const WATCHDOG_DECEL_MPS2: f64 = 2.5;

/// The least brake the watchdog applies while moving, whatever the maps say: where drag
/// alone already exceeds the target they answer "coast", and coasting on CARLA's idle
/// torque is not a stop.
const WATCHDOG_MIN_BRAKE: f32 = 0.2;

/// How CARLA turns a normalized steer command into a physical tire angle.
///
/// Read from the spawned vehicle's own wheels, so it follows the blueprint rather than
/// assuming the Tesla. See `docs/issues/006-*`.
#[derive(Debug, Clone)]
struct SteerGeometry {
    /// The steered wheels' physical limit, radians.
    max_steer_angle: f32,
    /// track / wheelbase -- the Ackermann differential term. Zero reduces the model to a
    /// plain bicycle, which is the behaviour this replaced.
    track_over_wheelbase: f32,
    /// `VehiclePhysicsControl::steering_curve` as (speed km/h, factor) points, sorted by
    /// speed. CARLA multiplies the achieved wheel angle by this curve at the vehicle's
    /// speed, so the two terms above are exact only at standstill. See `steering_curve_factor`.
    steering_curve: Vec<(f32, f32)>,
}

/// The steering curve that changes nothing: a factor of 1.0 at every speed.
const FLAT_STEERING_CURVE: [(f32, f32); 1] = [(0.0, 1.0)];

impl Default for SteerGeometry {
    fn default() -> Self {
        Self {
            max_steer_angle: FALLBACK_MAX_STEER_ANGLE,
            track_over_wheelbase: 0.0,
            steering_curve: FLAT_STEERING_CURVE.to_vec(),
        }
    }
}

/// CARLA's speed-dependent steering reduction at `speed_kmh`.
///
/// Measured on 0.9.16 (roadmap 014, "Steering"; raw data in
/// `docs/measurements/steering_tesla_model3_0916.csv` of the superproject): the command
/// itself is linear, but the angle the wheels reach is multiplied by `steering_curve`
/// interpolated at the vehicle's speed in km/h. The Tesla's (0,1.0) (20,0.9) (60,0.8)
/// (120,0.7) matched every point to +-0.003, so a command model that ignores it
/// under-steers by 10% at 20 km/h and ~16% at 40.
///
/// Linear between points and held at the end values outside them, as UE4 evaluates the
/// curve. The points are sorted where they are read; an unsorted slice is sorted here too,
/// rather than trusted, because a mis-ordered curve would interpolate nonsense silently.
/// An empty curve is no reduction at all.
fn steering_curve_factor(curve: &[(f32, f32)], speed_kmh: f32) -> f32 {
    let sorted;
    let curve = if curve.is_sorted_by(|a, b| a.0 <= b.0) {
        curve
    } else {
        let mut owned = curve.to_vec();
        owned.sort_by(|a, b| a.0.total_cmp(&b.0));
        sorted = owned;
        &sorted
    };
    let (Some(first), Some(last)) = (curve.first(), curve.last()) else {
        return 1.0;
    };
    if speed_kmh <= first.0 {
        return first.1;
    }
    if speed_kmh >= last.0 {
        return last.1;
    }
    for pair in curve.windows(2) {
        let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
        if speed_kmh <= x1 {
            let span = x1 - x0;
            if span <= f32::EPSILON {
                return y1;
            }
            return y0 + (y1 - y0) * (speed_kmh - x0) / span;
        }
    }
    last.1
}

/// The steering-curve factor the command should be divided by, or 1.0 when compensation
/// is switched off (`compensate_steering_curve`).
///
/// CARLA applies the curve against the *magnitude* of the forward speed, so reversing is
/// reduced just as driving forward is.
fn steer_speed_factor(geometry: &SteerGeometry, compensate: bool, longitudinal_mps: f32) -> f32 {
    if !compensate {
        return 1.0;
    }
    steering_curve_factor(&geometry.steering_curve, longitudinal_mps.abs() * 3.6)
}

/// Divide a normalized steer command by the steering-curve factor, clamped to CARLA's
/// range. Returns the command and whether the clamp had to engage.
///
/// Dividing pre-distorts the command so that, after CARLA multiplies by the same factor,
/// the wheels land where the Ackermann inverse aimed them. Near full lock at speed that
/// asks for more than 1.0; the rail is the most CARLA will give, and the shortfall is
/// real rather than a model error. A factor that is not a positive number leaves the
/// command alone instead of sending an infinity or a sign flip to the actuator.
fn compensate_steer(steer: f32, factor: f32) -> (f32, bool) {
    let raw = if factor.is_finite() && factor > 0.0 {
        steer / factor
    } else {
        steer
    };
    let clamped = raw.clamp(-1.0, 1.0);
    (clamped, clamped != raw)
}

/// Optional steering actuator dynamics applied to Autoware's commanded tire angle before it
/// reaches CARLA: a first-order lag, then a rate limit (roadmap 014, "Steering").
///
/// CARLA's wheels slew at ~150 deg/s (measured), far faster than a production steering
/// actuator, so Autoware's commands land almost instantly. These two knobs let a run model a
/// slower actuator; both default off. Starting values from tier4/scenario_simulator_v2#1849
/// are 20 deg/s and tau = 0.2 s.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SteerDynamics {
    /// Maximum tire-angle rate, rad/s; 0 (or less) disables the limit.
    pub rate_limit: f32,
    /// First-order lag time constant, s; 0 (or less) disables the lag.
    pub time_constant: f32,
}

impl SteerDynamics {
    pub fn is_off(&self) -> bool {
        self.rate_limit <= 0.0 && self.time_constant <= 0.0
    }
}

/// CARLA's own wheel slew, deg/s of tire angle (measured, above): the rate limit a
/// steer_assist_loss scales when acb's own is off (scensim #196).
const CARLA_STEER_SLEW_DEG_S: f32 = 150.0;

/// The steering dynamics under a steer_assist_loss at `rate` (scensim #196): the rate limit
/// times `rate`, CARLA's slew standing in for a limit that is off; the lag as it is. None:
/// the dynamics unchanged.
fn faulted_steer_dynamics(dynamics: &SteerDynamics, rate: Option<f32>) -> SteerDynamics {
    let Some(rate) = rate else {
        return *dynamics;
    };
    let limit = if dynamics.rate_limit > 0.0 {
        dynamics.rate_limit
    } else {
        CARLA_STEER_SLEW_DEG_S.to_radians()
    };
    SteerDynamics {
        rate_limit: limit * rate,
        time_constant: dynamics.time_constant,
    }
}

/// The longest gap integrated in one step. Commands arrive at ~30 Hz; a longer gap is a
/// paused simulation or a new run, and integrating it whole would only jump to the target.
const MAX_STEER_DYNAMICS_DT: f64 = 0.5;

/// One step of the actuator: from the angle it last produced (`previous`: angle, sim time)
/// towards `target`, at simulation time `now`. Off, or with no previous step, it passes the
/// target through.
fn steer_dynamics_step(
    dynamics: &SteerDynamics,
    previous: Option<(f32, f64)>,
    target: f32,
    now: f64,
) -> f32 {
    let Some((angle, at)) = previous else {
        return target;
    };
    if dynamics.is_off() {
        return target;
    }
    let dt = (now - at).clamp(0.0, MAX_STEER_DYNAMICS_DT) as f32;
    let mut next = if dynamics.time_constant > 0.0 {
        angle + (target - angle) * (1.0 - (-dt / dynamics.time_constant).exp())
    } else {
        target
    };
    if dynamics.rate_limit > 0.0 {
        let max_step = dynamics.rate_limit * dt;
        next = angle + (next - angle).clamp(-max_step, max_step);
    }
    next
}

/// The bicycle-model tire angle CARLA actually delivers for a normalized steer command.
///
/// CARLA drives the *inner* wheel to `cmd * max_steer_angle` and places the outer wheel by
/// Ackermann geometry, `cot(outer) = cot(inner) + track / wheelbase`. The angle the vehicle
/// turns at is the mean of the two, which is well below the wheel limit: for the Tesla at
/// full lock the wheels sit at 70 and 47.4 degrees, a 58.7 degree mean.
///
/// Verified against CARLA 0.9.16 by `scripts/probe_carla_conventions.py`, which reads the
/// physical wheel angles back over the whole command range. This model reproduces them to
/// better than 0.05 degrees.
fn effective_tire_angle(steer_cmd: f32, geometry: &SteerGeometry) -> f32 {
    let inner = steer_cmd.abs().clamp(0.0, 1.0) * geometry.max_steer_angle;
    if inner <= f32::EPSILON {
        return 0.0;
    }
    let outer = (inner.tan().recip() + geometry.track_over_wheelbase)
        .recip()
        .atan();
    (0.5 * (inner + outer)).copysign(steer_cmd)
}

/// Reject a steering trim that would disable or invert steering.
///
/// A zero or negative multiplier is always a configuration mistake rather than a tuning
/// choice: zero means the vehicle cannot steer at all, and negative means it steers the
/// wrong way, both of which present as a control problem a long way from the config file.
fn sane_steering_multiplier(value: f32) -> f32 {
    if value.is_finite() && value > 0.0 {
        return value;
    }
    tracing::warn!(
        "steering_multiplier {value} is not a positive number; using 1.0. Zero would stop \
         the vehicle steering and a negative value would invert it."
    );
    1.0
}

/// The normalized steer command that delivers `tire_angle`, in CARLA's sign convention.
///
/// Dividing by the wheel limit -- what this replaced -- asks for the angle the *inner*
/// wheel would reach and therefore under-delivers by 7-13% across Autoware's 0.70 rad
/// planning range. `effective_tire_angle` is monotonic in the command, so invert it by
/// bisection; 30 iterations resolve it far below the resolution of the physics.
/// Whether this start from rest was logged as raised to the breakaway pedal.
static BREAKAWAY_LOGGED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn steer_command_for(tire_angle: f32, geometry: &SteerGeometry) -> f32 {
    let target = tire_angle.abs();
    if target <= f32::EPSILON {
        return 0.0;
    }
    if target >= effective_tire_angle(1.0, geometry) {
        return 1.0_f32.copysign(tire_angle);
    }
    let (mut lo, mut hi) = (0.0_f32, 1.0_f32);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if effective_tire_angle(mid, geometry) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (0.5 * (lo + hi)).copysign(tire_angle)
}

/// The scripted driver of a MANUAL vehicle (`VehicleControlBridge::drive_manual`).
///
/// It stands in for the person who answered a takeover request: hold the lane at the
/// speed the car had when control was handed over. It is a demo driver, not a vehicle
/// model, so these are round numbers rather than measurements.
///
/// Wheelbase for the pure-pursuit geometry, metres (a model3 is 2.875).
const MANUAL_WHEELBASE_M: f64 = 2.9;
/// Pure-pursuit look-ahead: this many seconds of travel, but never less than
/// `MANUAL_LOOKAHEAD_MIN_M`. Pure pursuit cuts a curve of radius R by about L^2 / 2R, so
/// the minimum is kept short for Town01's junction turns (R 9-13 m): 4 m cuts them by
/// under 1 m, the 6 m this had cut a 9 m right turn by 2 m.
const MANUAL_LOOKAHEAD_S: f64 = 1.0;
const MANUAL_LOOKAHEAD_MIN_M: f64 = 4.0;
/// Spacing of the committed path's points (lane centre, `Waypoint::next`), metres.
const MANUAL_PATH_STEP_M: f64 = 1.0;
/// How far past the look-ahead point the path is kept committed, metres: enough to see a
/// curve, or the end of the road, in time to slow down for it.
const MANUAL_PATH_HORIZON_M: f64 = 30.0;
/// Curve speed: the lateral acceleration the scripted driver takes a curve at, m/s^2,
/// the curvature measured as the heading change over this many path steps (so a
/// degree's kink between two lane sections does not read as a hairpin).
const MANUAL_CURVE_WINDOW: usize = 3;
const MANUAL_MAX_LATERAL_ACCEL: f64 = 1.5;
/// Deceleration planned for a curve or the end of the road ahead, m/s^2 (below
/// `MANUAL_MAX_DECEL`, so the speed hold can deliver it).
const MANUAL_PLAN_DECEL: f64 = 1.5;
/// Where the car stops short of the end of its road, metres from the last lane point.
const MANUAL_END_MARGIN_M: f64 = 3.0;
/// Speed hold: requested acceleration per m/s of speed error, and its bounds (m/s^2).
const MANUAL_SPEED_GAIN: f64 = 0.8;
const MANUAL_MAX_ACCEL: f64 = 1.5;
const MANUAL_MAX_DECEL: f64 = 3.0;

/// Pure pursuit: the tire angle, radians, CARLA's sign (positive = right), that puts the
/// rear axle on the arc through a target `ahead_m` in front of it and `right_m` to its
/// right. Curvature 2y / l^2, tire angle atan(wheelbase x curvature).
fn pursuit_tire_angle(ahead_m: f64, right_m: f64, wheelbase_m: f64) -> f64 {
    let l2 = ahead_m * ahead_m + right_m * right_m;
    if l2 < 1e-6 {
        return 0.0;
    }
    (wheelbase_m * 2.0 * right_m / l2).atan()
}

/// The look-ahead distance at `speed` m/s.
fn manual_lookahead_m(speed: f64) -> f64 {
    (MANUAL_LOOKAHEAD_S * speed.abs()).max(MANUAL_LOOKAHEAD_MIN_M)
}

/// The acceleration that holds `target` m/s from `speed` m/s.
fn hold_speed_accel(target: f64, speed: f64) -> f64 {
    (MANUAL_SPEED_GAIN * (target - speed)).clamp(-MANUAL_MAX_DECEL, MANUAL_MAX_ACCEL)
}

/// The signed difference `a - b` of two headings in degrees, in (-180, 180].
fn heading_diff_deg(a: f32, b: f32) -> f32 {
    let d = (a - b).rem_euclid(360.0);
    if d > 180.0 {
        d - 360.0
    } else {
        d
    }
}

/// One point of the scripted driver's committed path: a lane centre in CARLA's frame
/// (metres; yaw in degrees, CARLA's left-handed sign).
#[derive(Clone, Copy, Debug, PartialEq)]
struct PathPoint {
    x: f64,
    y: f64,
    yaw_deg: f32,
}

/// `(ahead, right)` of a point `(dx, dy)` away (CARLA frame) from a body with heading
/// `yaw_deg`: forward is (cos, sin), right is (-sin, cos) in CARLA's left-handed frame.
fn body_offset(dx: f64, dy: f64, yaw_deg: f64) -> (f64, f64) {
    let (s, c) = yaw_deg.to_radians().sin_cos();
    (dx * c + dy * s, -dx * s + dy * c)
}

/// The successor that keeps closest to `heading_deg`: straight on where the road goes
/// on, the gentler turn at a T-junction. Index into `yaws`, `None` when there is none.
fn straightest(yaws: &[f32], heading_deg: f32) -> Option<usize> {
    (0..yaws.len()).min_by(|&a, &b| {
        heading_diff_deg(yaws[a], heading_deg)
            .abs()
            .total_cmp(&heading_diff_deg(yaws[b], heading_deg).abs())
    })
}

/// Drop the points the rear axle at `(x, y)`, heading `yaw_deg`, has passed. The last point
/// is never dropped, so the path stays anchored at the end of the road.
fn trim_passed(path: &mut std::collections::VecDeque<PathPoint>, x: f64, y: f64, yaw_deg: f64) {
    while path.len() > 1 {
        let p = path[0];
        if body_offset(p.x - x, p.y - y, yaw_deg).0 > 0.0 {
            break;
        }
        path.pop_front();
    }
}

/// The pure-pursuit target: the first point at least `lookahead_m` from `(x, y)`, else the
/// last point of the path.
fn pursuit_target(
    path: &std::collections::VecDeque<PathPoint>,
    x: f64,
    y: f64,
    lookahead_m: f64,
) -> Option<PathPoint> {
    path.iter()
        .copied()
        .find(|p| (p.x - x).hypot(p.y - y) >= lookahead_m)
        .or_else(|| path.back().copied())
}

/// Path length from `(x, y)` along `path` to each point, metres.
fn distances_along(path: &std::collections::VecDeque<PathPoint>, x: f64, y: f64) -> Vec<f64> {
    let mut out = Vec::with_capacity(path.len());
    let (mut px, mut py, mut acc) = (x, y, 0.0);
    for p in path {
        acc += (p.x - px).hypot(p.y - py);
        out.push(acc);
        (px, py) = (p.x, p.y);
    }
    out
}

/// The speed the scripted driver may have now, from the path ahead: for every curve on it
/// the speed that takes the curve at `MANUAL_MAX_LATERAL_ACCEL` (curvature from the heading
/// change over `MANUAL_CURVE_WINDOW` points), reachable at `MANUAL_PLAN_DECEL` from here; and,
/// when the path ends (no lane goes on), a stop `MANUAL_END_MARGIN_M` short of its end.
/// The proportional speed hold trails a falling target by about `speed / gain` metres (and
/// the pedals and the car add their own lag), so twice that is taken off the distance to
/// every curve.
fn path_speed_limit(
    path: &std::collections::VecDeque<PathPoint>,
    x: f64,
    y: f64,
    ends: bool,
    speed: f64,
) -> f64 {
    let dist = distances_along(path, x, y);
    let lag = 2.0 * speed.abs() / MANUAL_SPEED_GAIN;
    let reach =
        |v_end: f64, s: f64| (v_end * v_end + 2.0 * MANUAL_PLAN_DECEL * (s - lag).max(0.0)).sqrt();
    let mut limit = f64::INFINITY;
    for i in MANUAL_CURVE_WINDOW..path.len() {
        let j = i - MANUAL_CURVE_WINDOW;
        let arc = dist[i] - dist[j];
        let turn = (heading_diff_deg(path[i].yaw_deg, path[j].yaw_deg) as f64)
            .abs()
            .to_radians();
        if arc < 1e-3 || turn < 1e-6 {
            continue;
        }
        let v_curve = (MANUAL_MAX_LATERAL_ACCEL * arc / turn).sqrt();
        limit = limit.min(reach(v_curve, dist[j]));
    }
    if ends {
        if let Some(&end) = dist.last() {
            let room = end - MANUAL_END_MARGIN_M;
            limit = limit.min(if room <= 0.0 {
                0.0
            } else {
                reach(0.0, room + lag)
            });
        }
    }
    limit
}

/// One frame of the scripted driver on its committed `path`, the rear axle at `(x, y)` with
/// heading `yaw_deg` and `speed` m/s, holding `hold` m/s: drops the points passed and
/// returns the pure-pursuit tire angle (radians, CARLA's sign) and the speed to hold now
/// (`hold`, lowered for a curve or the end of the road ahead).
fn manual_step(
    path: &mut std::collections::VecDeque<PathPoint>,
    ends: bool,
    x: f64,
    y: f64,
    yaw_deg: f64,
    speed: f64,
    hold: f64,
) -> (f64, f64) {
    trim_passed(path, x, y, yaw_deg);
    let tire_angle = pursuit_target(path, x, y, manual_lookahead_m(speed))
        .map(|p| {
            let (ahead, right) = body_offset(p.x - x, p.y - y, yaw_deg);
            pursuit_tire_angle(ahead, right, MANUAL_WHEELBASE_M)
        })
        .unwrap_or(0.0);
    (
        tire_angle,
        hold.min(path_speed_limit(path, x, y, ends, speed)),
    )
}

/// What the scripted driver keeps between frames: the town's map (fetched once per
/// session, it is the OpenDRIVE), the speed it holds (set when MANUAL starts), and the
/// lane it committed to: the path of lane-centre points ahead, extended from `tail` (the
/// last waypoint on it) as the car uses it up. `ends` is set once no lane goes on from
/// `tail`.
///
/// The path is projected onto the map once, at the takeover, and from then on only
/// extended along the lane's own successors. Projecting the car every frame
/// (`Map::waypoint_at`, the nearest driving lane), as this did first, fails in a junction:
/// every connecting lane overlaps there, the nearest one is as often the crossing road's
/// or the other turn's, and the target jumps between them (in CARLA the car ran wide of a
/// Town01 left turn into a pole).
#[derive(Default)]
struct ManualDriver {
    map: Option<Map>,
    target_speed: Option<f64>,
    path: std::collections::VecDeque<PathPoint>,
    tail: Option<carla::client::Waypoint>,
    ends: bool,
}

impl ManualDriver {
    /// Forget the committed lane and the held speed (MANUAL ended).
    fn release(&mut self) {
        self.target_speed = None;
        self.path.clear();
        self.tail = None;
        self.ends = false;
    }
}

fn path_point(w: &carla::client::Waypoint) -> PathPoint {
    let t = w.transform();
    PathPoint {
        x: t.location.x as f64,
        y: t.location.y as f64,
        yaw_deg: t.rotation.yaw,
    }
}

/// What the bridge last applied to CARLA, and therefore what it reports to Autoware.
///
/// Autoware compares commanded against reported state (`vehicle_cmd_gate` will not
/// consider a shift complete until the report agrees), so these have to be the values
/// Speed below which the vehicle counts as not moving, in m/s. CARLA reports small
/// non-zero velocities for a stationary car, so this is not zero.
const STALL_SPEED_MPS: f64 = 0.1;

/// Throttle below which no meaningful drive torque was asked for. Without this a vehicle
/// legitimately held at a stop line, where the pedal maps ask for a whisper of throttle
/// against drag, would read as stuck.
const STALL_MIN_THROTTLE: f32 = 0.05;

/// How long the vehicle must be told to move, and not move, before that is worth saying.
/// Long enough to cover a standing start on a heavy vehicle rather than report every
/// pull-away as a fault.
const STALL_AFTER: Duration = Duration::from_secs(5);

/// Spacing between repeats while a stall persists, so a stuck run costs one line every
/// fifteen seconds instead of one per control command at 20 Hz.
const STALL_WARN_INTERVAL: Duration = Duration::from_secs(15);

/// Speed below which a commanded standstill is held with the handbrake.
///
/// Autoware commands zero velocity *before* the car has stopped: its stop sequence reaches
/// `velocity = 0` with the car still rolling at up to ~1 m/s, and keeps braking with
/// `stopped_acc`. Locking CARLA's handbrake at that moment stopped the car within two ticks
/// -- measured -6.6 and -8.7 m/s^2 at 20 Hz, from 0.8 m/s -- and AWF's UC-AEB-001-0001
/// fails any deceleration beyond 6 m/s^2 (carla-scenario-bridge roadmap 020). Below 0.1 m/s the lock takes off
/// at most 2 m/s^2 in one tick, which the bridge's median filter discards; above it the
/// service brake finishes the stop. Same threshold as the emergency branch.
const HANDBRAKE_ENGAGE_SPEED_MPS: f64 = 0.1;

/// Logged once per process: stop commands left unapplied before the first motion command.
static PRE_MOTION_LOGGED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// Once per run: acb selected first gear for a car moving in gear 0 (scensim #201).
static FIRST_GEAR_LOGGED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Whether a command asks the vehicle to move: a speed either way, or a positive acceleration.
fn asks_for_motion(cmd_velocity: f64, cmd_accel: f64) -> bool {
    cmd_velocity.abs() > 0.01 || cmd_accel > 0.01
}

/// Whether to leave a command unapplied (scensim issue 204): before the vehicle session's first
/// command asking for motion, a stop command to a car at rest (STANDSTILL_MPS) has nothing to
/// stop, and applying it would park again a car that its world server released for a start
/// speed (simple_pilot's pre-start hold is v 0, accel -1.5, which the handbrake rule below then
/// holds). Until the first motion command the car stays as its spawner left it. A command to a
/// moving car always applies, brake requests included, so an emergency stop is never ignored.
fn skip_before_motion(
    motion_commanded: bool,
    cmd_velocity: f64,
    cmd_accel: f64,
    speed: f64,
) -> bool {
    !motion_commanded
        && !asks_for_motion(cmd_velocity, cmd_accel)
        && speed < crate::longitudinal_map::STANDSTILL_MPS
}

/// Whether to hold the vehicle with the handbrake this tick: always in PARK; otherwise on
/// a commanded standstill (velocity and acceleration both ~0 or braking) once the car has
/// actually come to rest (`HANDBRAKE_ENGAGE_SPEED_MPS`). Holding stops CARLA's automatic
/// transmission from idle-creeping a stopped car.
fn hold_with_handbrake(is_park: bool, cmd_velocity: f64, cmd_accel: f64, speed: f64) -> bool {
    is_park
        || (cmd_velocity.abs() <= 0.01 && cmd_accel <= 0.01 && speed < HANDBRAKE_ENGAGE_SPEED_MPS)
}

/// scensim #201: whether this command must put a car moving forward in neutral into first
/// gear itself. A car started at a velocity (the world server's start-speed batch) arrives
/// in gear 0, and CARLA's automatic gearbox may never engage it under a light throttle: the
/// car coasts. `gear` is the gear CARLA reports for the car. From rest it is left to the
/// gearbox, as before.
fn engage_first_gear(gear: i32, speed: f64, throttle: f32, reverse: bool) -> bool {
    gear == 0 && !reverse && throttle > 0.0 && speed >= crate::longitudinal_map::STANDSTILL_MPS
}

/// `engage_first_gear` once per vehicle session: only until CARLA has reported the car in a
/// gear. A gear change passes through neutral (gear 0) for the gearbox's switch time, and
/// first gear at speed then would be a downshift to first, not a start.
#[derive(Debug, Default)]
struct FirstGear {
    seen_in_gear: bool,
}

impl FirstGear {
    fn engage(&mut self, gear: i32, speed: f64, throttle: f32, reverse: bool) -> bool {
        if gear != 0 {
            self.seen_in_gear = true;
        }
        !self.seen_in_gear && engage_first_gear(gear, speed, throttle, reverse)
    }
}

/// What `StallWatch` decided to say, if anything.
#[derive(Debug, PartialEq)]
enum StallEvent {
    /// The vehicle has been commanded to move and has not moved for this long.
    Stuck { seconds: f64 },
    /// It started moving again, after this long stuck.
    Recovered { seconds: f64 },
}

/// Notices that the vehicle has been told to move and is not moving.
///
/// This does not intervene and is not a controller. Its whole job is to say out loud that
/// a run has entered a state nothing else reports: `vehicle_cmd_gate` goes on issuing
/// positive acceleration, this bridge goes on applying real throttle, and the vehicle
/// stays at a standstill. A traced run spent its last 140 seconds doing exactly that at
/// 22.7% throttle, with no diagnostic from any node -- see docs/issues/016.
///
/// Reporting it from here is deliberate: this is the one place that knows both what was
/// asked for and what the actor did about it.
#[derive(Debug, Default)]
struct StallWatch {
    /// When the vehicle first met every condition for being stuck, while it still does.
    since: Option<Instant>,
    /// When the last warning went out, for rate limiting.
    warned_at: Option<Instant>,
    /// Whether a stall was reported and has not yet cleared, so recovery is logged once
    /// and only when there was something to recover from.
    reported: bool,
}

impl StallWatch {
    /// Fold in one applied command. `stuck_now` is the caller's judgement of whether this
    /// command asked for motion that did not happen; `moving` is whether the vehicle is
    /// actually going anywhere.
    ///
    /// Both are needed, because the stuck condition can end two ways and only one of them
    /// is good news. The vehicle can start moving, or Autoware can stop asking it to --
    /// and reporting the second as recovery is a lie the log then tells for the rest of
    /// the run. Observed for real: during a held vehicle the planner's target dipped below
    /// the threshold for a single command and the bridge announced "moving again" about a
    /// car that had not moved at all.
    fn observe(&mut self, now: Instant, stuck_now: bool, moving: bool) -> Option<StallEvent> {
        if !stuck_now {
            let was_reported = self.reported;
            let since = self.since;
            *self = Self::default();
            if was_reported && moving {
                if let Some(since) = since {
                    return Some(StallEvent::Recovered {
                        seconds: now.duration_since(since).as_secs_f64(),
                    });
                }
            }
            // Cleared because nothing is asking for motion any more. That is not recovery
            // and saying so would be worse than saying nothing.
            return None;
        }

        let since = *self.since.get_or_insert(now);
        let held = now.duration_since(since);
        if held < STALL_AFTER {
            return None;
        }
        let due = match self.warned_at {
            None => true,
            Some(last) => now.duration_since(last) >= STALL_WARN_INTERVAL,
        };
        if !due {
            return None;
        }
        self.warned_at = Some(now);
        self.reported = true;
        Some(StallEvent::Stuck {
            seconds: held.as_secs_f64(),
        })
    }
}

/// actually pushed to the actor rather than the values requested.
#[derive(Debug, Clone, Copy)]
struct AppliedState {
    /// `autoware_vehicle_msgs/GearReport` constant.
    gear: u8,
    /// `autoware_vehicle_msgs/TurnIndicatorsReport` constant.
    turn_indicators: u8,
    /// `autoware_vehicle_msgs/HazardLightsReport` constant.
    hazard_lights: u8,
    /// True while the last control command asked for braking, for the brake lights.
    braking: bool,
    /// Whether a gear command has ever been received. Until one has, reverse is inferred
    /// from the sign of the commanded velocity, so a stack with no `vehicle_cmd_gate`
    /// still reverses.
    gear_commanded: bool,
    /// Whether a control command in this vehicle session has asked for motion yet
    /// (`skip_before_motion`, scensim issue 204).
    motion_commanded: bool,
    /// Whether Autoware has declared an emergency on `/control/command/emergency_cmd`.
    ///
    /// `vehicle_cmd_gate` raises this when the stack decides the vehicle must stop now --
    /// an MRM, an AEB trigger, a failed validator. It is a separate channel from the
    /// control command precisely so that it still means something when the control command
    /// cannot be trusted, so it overrides rather than blends with it.
    emergency: bool,
    /// The light state last pushed to CARLA, so an unchanged one costs no RPC.
    ///
    /// Control commands arrive at 20 Hz and the lights almost never change between them;
    /// `set_light_state` on every one would add 20 round trips a second per vehicle to a
    /// server that several stacks already share.
    last_lights: Option<VehicleLightState>,
    /// The tire angle the steering dynamics last produced and the simulation time of that
    /// step (`SteerDynamics`); `None` until the first control command.
    steer_actuator: Option<(f32, f64)>,
    /// The normalized steer last sent to CARLA, so a watchdog stop holds the wheel where
    /// Autoware left it instead of snapping it straight at speed.
    last_steer: f32,
    /// Whether the hazard lights are on because the command watchdog turned them on, so
    /// the end of the trip turns off only what it turned on.
    watchdog_hazards: bool,
}

impl Default for AppliedState {
    fn default() -> Self {
        Self {
            // A vehicle that boots in drive is Autoware's own convention for simulation.
            gear: autoware_vehicle_msgs::msg::GearReport::DRIVE,
            turn_indicators: autoware_vehicle_msgs::msg::TurnIndicatorsReport::DISABLE,
            hazard_lights: autoware_vehicle_msgs::msg::HazardLightsReport::DISABLE,
            braking: false,
            gear_commanded: false,
            motion_commanded: false,
            // Not in an emergency until Autoware says so. Defaulting the other way would
            // hold the vehicle whenever the topic is absent, which is most bench setups.
            emergency: false,
            last_lights: None,
            steer_actuator: None,
            last_steer: 0.0,
            watchdog_hazards: false,
        }
    }
}

impl AppliedState {
    fn is_reverse(&self) -> bool {
        use autoware_vehicle_msgs::msg::GearReport;
        self.gear == GearReport::REVERSE || self.gear == GearReport::REVERSE_2
    }

    fn is_park(&self) -> bool {
        self.gear == autoware_vehicle_msgs::msg::GearReport::PARK
    }

    fn is_neutral(&self) -> bool {
        self.gear == autoware_vehicle_msgs::msg::GearReport::NEUTRAL
    }

    /// The CARLA light state this applied state implies.
    fn light_state(&self) -> VehicleLightState {
        use autoware_vehicle_msgs::msg::{HazardLightsReport, TurnIndicatorsReport};

        let mut lights = VehicleLightState::NONE;

        // Hazards win over the indicators while they are on, as on a real vehicle.
        if self.hazard_lights == HazardLightsReport::ENABLE {
            lights |= VehicleLightState::LEFT_BLINKER | VehicleLightState::RIGHT_BLINKER;
        } else {
            match self.turn_indicators {
                TurnIndicatorsReport::ENABLE_LEFT => lights |= VehicleLightState::LEFT_BLINKER,
                TurnIndicatorsReport::ENABLE_RIGHT => lights |= VehicleLightState::RIGHT_BLINKER,
                _ => {}
            }
        }

        // CARLA drives neither of these for an externally controlled vehicle.
        if self.braking {
            lights |= VehicleLightState::BRAKE;
        }
        if self.is_reverse() {
            lights |= VehicleLightState::REVERSE;
        }

        lights
    }
}

/// The control the command watchdog applies while Autoware is silent: no throttle, the
/// brake the pedal maps give for `WATCHDOG_DECEL_MPS2` at this speed (all of it on the
/// fallback constant if there are no maps), the wheel held at `steer`, and the handbrake
/// once stopped -- CARLA's automatic gearbox idle-creeps otherwise.
fn watchdog_stop_control(
    longitudinal: Option<&crate::longitudinal_map::LongitudinalCalibration>,
    speed: f64,
    steer: f32,
    reverse: bool,
) -> VehicleControl {
    let brake = match longitudinal {
        Some(cal) => cal.command_for(-WATCHDOG_DECEL_MPS2, speed).brake,
        None => (WATCHDOG_DECEL_MPS2 as f32 / MAX_ACCEL).clamp(0.0, 1.0),
    };
    let stopped = speed < 0.1;
    VehicleControl {
        throttle: 0.0,
        steer,
        // Never less than a firm brake: a map that answers "coast" at this speed (drag
        // alone exceeds the target) must not leave the car rolling on idle torque.
        brake: if stopped {
            1.0
        } else {
            brake.max(WATCHDOG_MIN_BRAKE)
        },
        hand_brake: stopped,
        reverse,
        manual_gear_shift: false,
        gear: 0,
    }
}

/// Answer to a `/control/control_mode_request`.
///
/// With `allow_manual` false (the default) exactly as SSv2's stock ego simulation gives it
/// (`concealer/src/autoware_universe.cpp`, the `control_mode_request_server`): AUTONOMOUS
/// succeeds, MANUAL and everything else fail. MANUAL fails in the stock simulation because
/// it only arrives on a remote override, which scenario_simulator_v2 does not support; the
/// reported mode then stays AUTONOMOUS regardless.
///
/// With `allow_manual` true MANUAL succeeds too: a driver takes the car over (a safety
/// island's takeover request answered, for one), the reported mode becomes MANUAL, and
/// Autoware's commands stop reaching the actuators until AUTONOMOUS is asked for again or
/// the next vehicle session starts. See `ControlMode`.
pub fn control_mode_request_accepted(mode: u8, allow_manual: bool) -> bool {
    use autoware_vehicle_msgs::srv::control_mode_command::ControlModeCommand_Request as Req;
    mode == Req::AUTONOMOUS || (allow_manual && mode == Req::MANUAL)
}

/// Who drives the vehicle: Autoware (AUTONOMOUS) or the driver (MANUAL).
///
/// Shared by the node-lifetime `/control/control_mode_request` server, which changes it,
/// and the per-session `VehicleControlBridge`, which reports it on
/// `/vehicle/status/control_mode` and, while it is MANUAL, ignores Autoware's control
/// command and drives the car itself (`VehicleControlBridge::drive_manual`). Every new
/// vehicle session starts AUTONOMOUS, so one scenario's takeover does not leak into the next.
#[derive(Debug, Default)]
pub struct ControlMode {
    allow_manual: bool,
    manual: AtomicBool,
}

impl ControlMode {
    pub fn new(allow_manual: bool) -> Self {
        Self {
            allow_manual,
            manual: AtomicBool::new(false),
        }
    }

    pub fn allow_manual(&self) -> bool {
        self.allow_manual
    }

    pub fn is_manual(&self) -> bool {
        self.manual.load(Ordering::SeqCst)
    }

    /// Apply an accepted request; returns whether it was accepted.
    pub fn request(&self, mode: u8) -> bool {
        use autoware_vehicle_msgs::srv::control_mode_command::ControlModeCommand_Request as Req;
        let ok = control_mode_request_accepted(mode, self.allow_manual);
        if ok {
            self.manual.store(mode == Req::MANUAL, Ordering::SeqCst);
        }
        ok
    }

    /// Back to AUTONOMOUS, as at the start of a vehicle session.
    pub fn reset(&self) {
        self.manual.store(false, Ordering::SeqCst);
    }

    /// The `ControlModeReport` constant for the current mode.
    pub fn report(&self) -> u8 {
        use autoware_vehicle_msgs::msg::ControlModeReport;
        if self.is_manual() {
            ControlModeReport::MANUAL
        } else {
            ControlModeReport::AUTONOMOUS
        }
    }
}

fn control_mode_name(mode: u8) -> &'static str {
    use autoware_vehicle_msgs::srv::control_mode_command::ControlModeCommand_Request as Req;
    match mode {
        Req::NO_COMMAND => "NO_COMMAND",
        Req::AUTONOMOUS => "AUTONOMOUS",
        Req::AUTONOMOUS_STEER_ONLY => "AUTONOMOUS_STEER_ONLY",
        Req::AUTONOMOUS_VELOCITY_ONLY => "AUTONOMOUS_VELOCITY_ONLY",
        Req::MANUAL => "MANUAL",
        _ => "UNKNOWN",
    }
}

/// Server for `/control/control_mode_request` (autoware_vehicle_msgs/srv/ControlModeCommand).
///
/// The stock ego simulation serves this and nothing in a CARLA stack did, so Autoware's
/// operation-mode transition asked a service that never answered (roadmap 014, gap 12).
///
/// It lives for the node's whole lifetime rather than one vehicle session: the service is
/// part of the vehicle interface Autoware sees, not of any particular CARLA actor, and a
/// per-session server would vanish between scenario runs. Requests are only answered while
/// the executor spins, which is the main loop's job.
pub struct ControlModeService {
    _service: rclrs::Service<autoware_vehicle_msgs::srv::ControlModeCommand>,
}

impl ControlModeService {
    pub const SERVICE_NAME: &'static str = "/control/control_mode_request";

    pub fn new(node: &rclrs::Node, mode: Arc<ControlMode>) -> Result<Self> {
        use autoware_vehicle_msgs::srv::control_mode_command::{
            ControlModeCommand_Request, ControlModeCommand_Response,
        };
        let allow_manual = mode.allow_manual();
        let service = node.create_service::<autoware_vehicle_msgs::srv::ControlModeCommand, _>(
            Self::SERVICE_NAME,
            move |request: ControlModeCommand_Request| {
                let success = mode.request(request.mode);
                tracing::info!(
                    "{} {} ({}) -> success={success}",
                    ControlModeService::SERVICE_NAME,
                    control_mode_name(request.mode),
                    request.mode,
                );
                ControlModeCommand_Response { success }
            },
        )?;
        tracing::info!(
            "  Serving: {} ({})",
            Self::SERVICE_NAME,
            if allow_manual {
                "MANUAL accepted: allow_manual:=true"
            } else {
                "AUTONOMOUS only, as the stock ego simulation"
            }
        );
        Ok(Self { _service: service })
    }
}

/// Vehicle control manager
///
/// Handles bidirectional control between Autoware and CARLA.
///
/// Subscribes to:
/// - `/control/command/control_cmd` (autoware_control_msgs/Control)
/// - `/control/command/gear_cmd` (autoware_vehicle_msgs/GearCommand)
/// - `/control/command/turn_indicators_cmd` (autoware_vehicle_msgs/TurnIndicatorsCommand)
/// - `/control/command/hazard_lights_cmd` (autoware_vehicle_msgs/HazardLightsCommand)
/// - `/control/command/emergency_cmd` (tier4_vehicle_msgs/VehicleEmergencyStamped)
///
/// Publishes:
/// - `/vehicle/status/velocity_status` (VelocityReport)
/// - `/vehicle/status/steering_status` (SteeringReport)
/// - `/vehicle/status/control_mode` (ControlModeReport)
/// - `/vehicle/status/gear_status` (GearReport)
/// - `/vehicle/status/turn_indicators_status` (TurnIndicatorsReport)
/// - `/vehicle/status/hazard_lights_status` (HazardLightsReport)
/// - `/vehicle/status/actuation_status` (tier4_vehicle_msgs/ActuationStatusStamped)
pub struct VehicleControlBridge {
    // Publishers
    velocity_pub: Arc<rclrs::Publisher<autoware_vehicle_msgs::msg::VelocityReport>>,
    steering_pub: Arc<rclrs::Publisher<autoware_vehicle_msgs::msg::SteeringReport>>,
    control_mode_pub: Arc<rclrs::Publisher<autoware_vehicle_msgs::msg::ControlModeReport>>,
    gear_pub: Arc<rclrs::Publisher<autoware_vehicle_msgs::msg::GearReport>>,
    turn_indicators_pub: Arc<rclrs::Publisher<autoware_vehicle_msgs::msg::TurnIndicatorsReport>>,
    hazard_lights_pub: Arc<rclrs::Publisher<autoware_vehicle_msgs::msg::HazardLightsReport>>,
    actuation_pub: Arc<rclrs::Publisher<tier4_vehicle_msgs::msg::ActuationStatusStamped>>,

    // Subscribers stored to keep them alive
    _control_sub: Arc<rclrs::Subscription<autoware_control_msgs::msg::Control>>,
    _gear_sub: Arc<rclrs::Subscription<autoware_vehicle_msgs::msg::GearCommand>>,
    _emergency_sub: Arc<rclrs::Subscription<tier4_vehicle_msgs::msg::VehicleEmergencyStamped>>,
    _turn_indicators_sub:
        Arc<rclrs::Subscription<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>>,
    _hazard_lights_sub: Arc<rclrs::Subscription<autoware_vehicle_msgs::msg::HazardLightsCommand>>,

    // CARLA vehicle reference (shared with main loop)
    vehicle: Arc<Mutex<Option<Vehicle>>>,

    /// What was last applied, shared with the command callbacks.
    state: Arc<Mutex<AppliedState>>,

    /// How the spawned vehicle converts a steer command into a tire angle.
    steer_geometry: SteerGeometry,

    /// Report the *measured* front-wheel angle rather than echoing the command.
    ///
    /// True is the honest answer and the default (issue 009). It is a knob because it
    /// changes what Autoware's lateral controller sees: echoing the command hands MPC a
    /// perfect, instantaneous actuator, while the measured angle is the real one -- which
    /// lags, and which under-delivers by ~18% at the top of the planning range because the
    /// command maps to the wheel *limit* while the vehicle turns at the Ackermann *mean*
    /// (issue 006). Set false to get the old behaviour when bisecting a lateral-control
    /// problem.
    report_measured_steering: bool,

    /// Divide the steer command by CARLA's steering curve at the current speed
    /// (`compensate_steering_curve`, roadmap 014). Kept here as well as in the command
    /// callback so the echoed steering report can undo the same factor.
    compensate_steering_curve: bool,

    /// `base_link` (the rear-axle centre) in the actor frame, CARLA axes, metres -- the
    /// same offset `CarlaVehicle::base_link_in_actor` measured at spawn. The VelocityReport
    /// is the rear axle's, not the actor origin's (roadmap 014, "Pose reference point").
    base_link_in_actor: nalgebra::Vector3<f64>,

    /// AUTONOMOUS or MANUAL, shared with the `/control/control_mode_request` server.
    mode: Arc<ControlMode>,
    /// The pedal maps, for the scripted driver's speed hold (the control callback has its
    /// own copy).
    longitudinal: Option<crate::longitudinal_map::LongitudinalCalibration>,
    /// The scripted driver's state; only the main loop touches it.
    manual_driver: std::cell::RefCell<ManualDriver>,
    /// Times out `/control/command/control_cmd` (docs/issues/024).
    watchdog: Arc<Mutex<CommandWatchdog>>,
    /// Simulation time of the frame being processed, written by the main loop before it
    /// spins the executor, so a command is stamped with the frame it arrived in and the
    /// watchdog compares like with like.
    frame_time: Arc<Mutex<f64>>,
    /// The same frame's stamp, ns (BASE_NS included): the frame an actuator fault's window is
    /// read at (scensim #196).
    frame_ns: Arc<std::sync::atomic::AtomicI64>,
    /// The control last sent for Autoware, before any actuator fault (scensim #370): what
    /// `resend_at_fault_edge` sends again when a fault's window starts or ends between
    /// commands. None until the first, and after the watchdog or the manual driver sent one.
    last_sent: Arc<Mutex<Option<VehicleControl>>>,
    /// apply_control_command with this bridge's settings: the main loop applies a lockstep
    /// frame's control through it (scensim #201)
    applier: Applier,
    /// lockstep (scensim #201): the client every apply goes through synchronously, the
    /// watchdog's stop and the manual driver's included, so none lands after the frame's
    /// answer; None: LibCarla's async apply
    sync: Option<Arc<Mutex<carla::client::Client>>>,
}

/// A copy of a control: VehicleControl is a plain C++ struct without Clone.
fn copy_control(control: &VehicleControl) -> VehicleControl {
    VehicleControl {
        throttle: control.throttle,
        steer: control.steer,
        brake: control.brake,
        hand_brake: control.hand_brake,
        reverse: control.reverse,
        manual_gear_shift: control.manual_gear_shift,
        gear: control.gear,
    }
}

/// Controls by the stamp of the frame they answer, with the instant each arrived.
pub type LockstepQueue =
    crate::pilot_lockstep::ControlQueue<(std::time::Instant, autoware_control_msgs::msg::Control)>;

/// Lockstep's queue, which the control callback fills, and the client every apply then goes
/// through synchronously (scensim #201).
pub type Lockstep = (Arc<Mutex<LockstepQueue>>, Arc<Mutex<carla::client::Client>>);

/// apply_control_command with the bridge's settings bound: the arrival instant, the command,
/// and the client a lockstep apply goes through synchronously (None: LibCarla's async apply).
/// Applies one control: when it was received, the message, the client to apply it through
/// synchronously (lockstep), and the stamp of the frame it is applied on (lockstep; `None`
/// free-running), which the pedal lag steps on (scensim #201).
type Applier = Arc<
    dyn Fn(
            std::time::Instant,
            &autoware_control_msgs::msg::Control,
            Option<&Mutex<carla::client::Client>>,
            Option<i64>,
        ) -> Result<()>
        + Send
        + Sync,
>;

impl VehicleControlBridge {
    /// Create a new vehicle control bridge
    ///
    /// # Arguments
    /// * `node` - ROS node for creating publishers/subscribers
    /// * `vehicle` - Arc<Mutex<Option<Vehicle>>> shared with main loop
    // One argument per launch parameter it honours; a config struct would only move the list.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        node: rclrs::Node,
        vehicle: Arc<Mutex<Option<Vehicle>>>,
        report_measured_steering: bool,
        steering_multiplier: f32,
        compensate_steering_curve: bool,
        steer_dynamics: SteerDynamics,
        longitudinal: Option<crate::longitudinal_map::LongitudinalCalibration>,
        honor_emergency_cmd: bool,
        control_trace: Option<Arc<crate::control_trace::ControlTrace>>,
        base_link_in_actor: nalgebra::Vector3<f64>,
        mode: Arc<ControlMode>,
        control_cmd_timeout_s: f64,
        pedal_lags: crate::pedal_lag::Lags,
        lockstep: Option<Lockstep>,
        faults: Arc<crate::fault_gate::FaultGate>,
    ) -> Result<Self> {
        let (lockstep, sync) = match lockstep {
            Some((q, c)) => (Some(q), Some(c)),
            None => (None, None),
        };
        let steer_geometry = Self::read_steer_geometry(&vehicle);
        // A new vehicle session starts under Autoware, whatever the last one ended in.
        if mode.is_manual() {
            tracing::info!("New vehicle session: control mode back to AUTONOMOUS");
        }
        mode.reset();
        let longitudinal_for_manual = longitudinal.clone();

        // Create publishers
        let velocity_pub =
            Arc::new(node.create_publisher("/vehicle/status/velocity_status".reliable())?);

        let steering_pub =
            Arc::new(node.create_publisher("/vehicle/status/steering_status".reliable())?);

        let control_mode_pub =
            Arc::new(node.create_publisher("/vehicle/status/control_mode".reliable())?);

        let gear_pub = Arc::new(node.create_publisher("/vehicle/status/gear_status".reliable())?);

        let turn_indicators_pub =
            Arc::new(node.create_publisher("/vehicle/status/turn_indicators_status".reliable())?);

        let hazard_lights_pub =
            Arc::new(node.create_publisher("/vehicle/status/hazard_lights_status".reliable())?);

        let actuation_pub =
            Arc::new(node.create_publisher("/vehicle/status/actuation_status".reliable())?);

        let state = Arc::new(Mutex::new(AppliedState::default()));
        let stall = Arc::new(Mutex::new(StallWatch::default()));
        let watchdog = Arc::new(Mutex::new(CommandWatchdog::new(control_cmd_timeout_s)));
        let frame_time = Arc::new(Mutex::new(0.0_f64));
        let frame_ns = Arc::new(std::sync::atomic::AtomicI64::new(0));

        // Create control command subscriber (Autoware 1.5.0 uses Control message)
        let vehicle_for_control = vehicle.clone();
        let state_for_control = state.clone();
        let stall_for_control = stall.clone();
        // What CARLA's model lacks between pedal and wheel (roadmap 051 K3); off: none.
        let pedal_lag = Mutex::new(crate::pedal_lag::PedalLag::new(pedal_lags));
        // scensim #201: first gear at a velocity start, once per vehicle session.
        let first_gear = Mutex::new(FirstGear::default());
        // Trim on the steering command, applied to the normalized value sent to CARLA.
        // 1.0 sends exactly what the Ackermann inverse asks for, which is right for the
        // blueprints measured so far (docs/issues/006). It exists because that inverse is
        // derived from physics_control, and a blueprint whose tyres or steering curve
        // differ from its geometry can still under- or over-steer against the model.
        // Captured by the callback rather than stored: nothing else needs it.
        let trim = sane_steering_multiplier(steering_multiplier);
        let geometry_for_control = steer_geometry.clone();
        let calibration = longitudinal.clone();
        let trace = control_trace.clone();
        // The node's own ROS clock, read inside the callback: /clock is simulation time, and
        // the command's stamp is too, so the two are comparable.
        let node_for_clock = node.clone();
        let mode_for_control = mode.clone();
        let watchdog_for_control = watchdog.clone();
        let frame_time_for_control = frame_time.clone();
        let vehicle_for_recovery = vehicle.clone();
        let state_for_recovery = state.clone();
        let frame_ns_for_control = frame_ns.clone();
        let last_sent: Arc<Mutex<Option<VehicleControl>>> = Arc::new(Mutex::new(None));
        let last_sent_for_control = last_sent.clone();
        let applier: Applier = Arc::new(
            move |received: std::time::Instant,
                  msg: &autoware_control_msgs::msg::Control,
                  sync: Option<&Mutex<carla::client::Client>>,
                  frame_stamp_ns: Option<i64>| {
                Self::apply_control_command(
                    &vehicle_for_control,
                    &state_for_control,
                    &geometry_for_control,
                    trim,
                    compensate_steering_curve,
                    &steer_dynamics,
                    calibration.as_ref(),
                    trace.as_deref(),
                    &stall_for_control,
                    &pedal_lag,
                    &first_gear,
                    &faults,
                    &last_sent_for_control,
                    frame_ns_for_control.load(std::sync::atomic::Ordering::Relaxed),
                    received,
                    {
                        let clock_s = crate::utils::ros_time_now_secs(&node_for_clock);
                        // the actuators step on the frame's stamp in lockstep, on /clock
                        // free-running (scensim #201); the trace's age stays on /clock
                        (
                            crate::pedal_lag::lag_time_s(frame_stamp_ns, || clock_s),
                            clock_s,
                        )
                    },
                    msg,
                    sync,
                )
            },
        );
        let applier_for_control = applier.clone();
        let lockstep_for_control = lockstep.clone();
        let control_sub = Arc::new(node.create_subscription(
            "/control/command/control_cmd".reliable(),
            move |msg: autoware_control_msgs::msg::Control| {
                // Taken before anything else in the callback, so the row covers the whole of
                // the bridge's share of the path rather than a convenient part of it.
                let received = std::time::Instant::now();
                // MANUAL: the driver has the car (`drive_manual`); Autoware's command is
                // not applied, as on a vehicle whose driver took over.
                if mode_for_control.is_manual() {
                    return;
                }
                let now = *frame_time_for_control.lock().unwrap();
                let recovered = watchdog_for_control.lock().unwrap().on_command(now);
                if let Some(gap_s) = recovered {
                    tracing::warn!(
                        "Control commands are back after {gap_s:.2} s of simulation time \
                         without one; Autoware has the vehicle again"
                    );
                    {
                        let mut state = state_for_recovery.lock().unwrap();
                        if state.watchdog_hazards {
                            state.watchdog_hazards = false;
                            state.hazard_lights =
                                autoware_vehicle_msgs::msg::HazardLightsReport::DISABLE;
                        }
                    }
                    Self::apply_lights(&vehicle_for_recovery, &state_for_recovery);
                }
                // In lockstep the main loop applies it on the frame its stamp names.
                if let Some(q) = &lockstep_for_control {
                    let stamp = crate::pilot_lockstep::stamp_ns(&msg.stamp);
                    q.lock().unwrap().push(stamp, (received, msg));
                    return;
                }
                if let Err(e) = applier_for_control(received, &msg, None, None) {
                    tracing::error!("Failed to apply control command: {}", e);
                }
            },
        )?);

        // Gear: Autoware shifts through this topic, not through the sign of the commanded
        // velocity. Pull-out, pull-over and every parking manoeuvre depend on it.
        let vehicle_for_gear = vehicle.clone();
        let state_for_gear = state.clone();
        let gear_sub = Arc::new(node.create_subscription(
            "/control/command/gear_cmd".reliable(),
            move |msg: autoware_vehicle_msgs::msg::GearCommand| {
                {
                    let mut state = state_for_gear.lock().unwrap();
                    if msg.command != autoware_vehicle_msgs::msg::GearCommand::NONE {
                        state.gear = msg.command;
                        state.gear_commanded = true;
                    }
                }
                Self::apply_lights(&vehicle_for_gear, &state_for_gear);
            },
        )?);

        let vehicle_for_turn = vehicle.clone();
        let state_for_turn = state.clone();
        // Autoware raised an emergency and, until now, nothing in the vehicle was listening:
        // `/control/command/emergency_cmd` had one publisher and zero subscribers on a
        // running stack. Hazard lights come with it, which is what a real vehicle does and
        // what makes the state visible in the simulation.
        let vehicle_for_emergency = vehicle.clone();
        let state_for_emergency = state.clone();
        if !honor_emergency_cmd {
            tracing::info!(
                "Not acting on /control/command/emergency_cmd: on this stack the flag does \
                 not carry an actionable emergency (measured true in 29% of samples while \
                 driving, with Autoware commanding +0.43 m/s^2 acceleration at the same \
                 time). Set honor_emergency_cmd:=true where it does. See docs/issues/021."
            );
        }
        let emergency_sub = Arc::new(node.create_subscription(
            "/control/command/emergency_cmd".reliable(),
            move |msg: tier4_vehicle_msgs::msg::VehicleEmergencyStamped| {
                if !honor_emergency_cmd {
                    return;
                }
                let changed = {
                    let mut state = state_for_emergency.lock().unwrap();
                    let changed = state.emergency != msg.emergency;
                    state.emergency = msg.emergency;
                    if changed {
                        state.hazard_lights = if msg.emergency {
                            autoware_vehicle_msgs::msg::HazardLightsReport::ENABLE
                        } else {
                            autoware_vehicle_msgs::msg::HazardLightsReport::DISABLE
                        };
                    }
                    changed
                };
                if changed {
                    if msg.emergency {
                        tracing::warn!(
                            "Autoware declared an emergency; braking fully until it clears"
                        );
                    } else {
                        tracing::info!("Emergency cleared; returning to commanded control");
                    }
                    Self::apply_lights(&vehicle_for_emergency, &state_for_emergency);
                }
            },
        )?);

        let turn_indicators_sub = Arc::new(node.create_subscription(
            "/control/command/turn_indicators_cmd".reliable(),
            move |msg: autoware_vehicle_msgs::msg::TurnIndicatorsCommand| {
                {
                    let mut state = state_for_turn.lock().unwrap();
                    // NO_COMMAND (0) means "leave it alone", per the message definition.
                    if msg.command != autoware_vehicle_msgs::msg::TurnIndicatorsCommand::NO_COMMAND
                    {
                        state.turn_indicators = msg.command;
                    }
                }
                Self::apply_lights(&vehicle_for_turn, &state_for_turn);
            },
        )?);

        let vehicle_for_hazard = vehicle.clone();
        let state_for_hazard = state.clone();
        let hazard_lights_sub = Arc::new(node.create_subscription(
            "/control/command/hazard_lights_cmd".reliable(),
            move |msg: autoware_vehicle_msgs::msg::HazardLightsCommand| {
                {
                    let mut state = state_for_hazard.lock().unwrap();
                    if msg.command != autoware_vehicle_msgs::msg::HazardLightsCommand::NO_COMMAND {
                        state.hazard_lights = msg.command;
                    }
                }
                Self::apply_lights(&vehicle_for_hazard, &state_for_hazard);
            },
        )?);

        tracing::info!("Vehicle control bridge created");
        {
            let w = watchdog.lock().unwrap();
            if w.enabled() {
                tracing::info!(
                    "  Command watchdog: brake to a stop ({WATCHDOG_DECEL_MPS2} m/s^2, hazards \
                     on) when /control/command/control_cmd is older than {:.2} s of \
                     simulation time",
                    w.timeout_s()
                );
            } else {
                tracing::warn!(
                    "  Command watchdog: OFF (control_cmd_timeout_s <= 0); a silent Autoware \
                     leaves the last command applied indefinitely"
                );
            }
        }
        tracing::info!(
            "  Steering: limit {:.3} rad, track/wheelbase {:.4}, {:.3} rad at full lock",
            steer_geometry.max_steer_angle,
            steer_geometry.track_over_wheelbase,
            effective_tire_angle(1.0, &steer_geometry),
        );
        tracing::info!(
            "  Steering curve: {}",
            if compensate_steering_curve {
                format!(
                    "compensated, {:?} (km/h, factor)",
                    steer_geometry.steering_curve
                )
            } else {
                "not compensated (compensate_steering_curve:=false); the ego under-steers \
                 at speed by CARLA's steering_curve"
                    .to_string()
            }
        );
        tracing::info!(
            "  Steering dynamics: {}",
            if steer_dynamics.is_off() {
                "off (commands applied as received)".to_string()
            } else {
                format!(
                    "rate limit {}, lag {}",
                    if steer_dynamics.rate_limit > 0.0 {
                        format!("{:.1} deg/s", steer_dynamics.rate_limit.to_degrees())
                    } else {
                        "off".to_string()
                    },
                    if steer_dynamics.time_constant > 0.0 {
                        format!("tau {:.3} s", steer_dynamics.time_constant)
                    } else {
                        "off".to_string()
                    }
                )
            }
        );
        tracing::info!(
            "  Steering status: {}",
            if report_measured_steering {
                "measured wheel angle"
            } else {
                "commanded angle (actuator hidden from the controller)"
            }
        );
        tracing::info!("  Subscribed to: /control/command/control_cmd");
        tracing::info!("  Subscribed to: /control/command/gear_cmd");
        tracing::info!("  Subscribed to: /control/command/turn_indicators_cmd");
        tracing::info!("  Subscribed to: /control/command/hazard_lights_cmd");
        tracing::info!("  Publishing: /vehicle/status/velocity_status");
        tracing::info!("  Publishing: /vehicle/status/steering_status");
        tracing::info!("  Publishing: /vehicle/status/control_mode");
        tracing::info!("  Publishing: /vehicle/status/gear_status");
        tracing::info!("  Publishing: /vehicle/status/turn_indicators_status");
        tracing::info!("  Publishing: /vehicle/status/hazard_lights_status");
        tracing::info!("  Publishing: /vehicle/status/actuation_status");

        Ok(Self {
            applier,
            sync,
            velocity_pub,
            steering_pub,
            control_mode_pub,
            gear_pub,
            turn_indicators_pub,
            hazard_lights_pub,
            actuation_pub,
            _control_sub: control_sub,
            _gear_sub: gear_sub,
            _emergency_sub: emergency_sub,
            _turn_indicators_sub: turn_indicators_sub,
            _hazard_lights_sub: hazard_lights_sub,
            vehicle,
            state,
            steer_geometry,
            report_measured_steering,
            compensate_steering_curve,
            base_link_in_actor,
            mode,
            longitudinal: longitudinal_for_manual,
            manual_driver: std::cell::RefCell::new(ManualDriver::default()),
            watchdog,
            frame_time,
            frame_ns,
            last_sent,
        })
    }

    /// Read the spawned vehicle's steering geometry from CARLA.
    ///
    /// Three things come out of `physics_control`: the steered wheels' limit, the
    /// track/wheelbase ratio that sets how far the outer wheel trails the inner one, and
    /// the steering curve that scales both down with speed (roadmap 014).
    /// `vehicle_config.yaml` offers several blueprints and each has its own, so neither
    /// can be a constant. See `docs/issues/006-*`.
    ///
    /// Degrades to a plain bicycle model -- today's behaviour before this -- rather than to
    /// no steering, so a CARLA hiccup costs accuracy and not control.
    fn read_steer_geometry(vehicle: &Arc<Mutex<Option<Vehicle>>>) -> SteerGeometry {
        let guard = vehicle.lock().unwrap();
        let Some(vehicle) = guard.as_ref() else {
            tracing::warn!(
                "No vehicle when reading physics control; using the fall back steering \
                 limit of {FALLBACK_MAX_STEER_ANGLE:.3} rad with no Ackermann term"
            );
            return SteerGeometry::default();
        };

        let physics = match vehicle.physics_control() {
            Ok(physics) => physics,
            Err(e) => {
                tracing::warn!(
                    "Failed to read CARLA physics control ({e}); using the fall back \
                     steering limit of {FALLBACK_MAX_STEER_ANGLE:.3} rad with no \
                     Ackermann term"
                );
                return SteerGeometry::default();
            }
        };

        // CARLA reports max_steer_angle per wheel, in degrees. Only the steered wheels
        // carry a non-zero value, which is also how the axles are told apart here.
        let (steered, fixed): (Vec<_>, Vec<_>) =
            physics.wheels.iter().partition(|w| w.max_steer_angle > 0.0);

        let max_degrees = steered
            .iter()
            .map(|w| w.max_steer_angle)
            .fold(0.0_f32, f32::max);
        if max_degrees <= 0.0 {
            tracing::warn!(
                "CARLA reported no steerable wheel; using the fall back steering limit of \
                 {FALLBACK_MAX_STEER_ANGLE:.3} rad with no Ackermann term"
            );
            return SteerGeometry::default();
        }

        // Track and wheelbase from the wheels' world positions: `position` (cm) on 0.9.16,
        // `location` (m) on 1.0 (Chaos), whose `offset` reads zero. Only their ratio is
        // used, so the unit cancels and no conversion is needed.
        #[cfg(not(feature = "carla-10"))]
        let pos = |w: &carla::rpc::WheelPhysicsControl| w.position.clone();
        #[cfg(feature = "carla-10")]
        let pos = |w: &carla::rpc::WheelPhysicsControl| w.location;
        let track_over_wheelbase = match (steered.as_slice(), fixed.as_slice()) {
            ([a, b], [c, d]) => {
                let track: f32 = (pos(a).x - pos(b).x).hypot(pos(a).y - pos(b).y);
                let front = (0.5 * (pos(a).x + pos(b).x), 0.5 * (pos(a).y + pos(b).y));
                let rear = (0.5 * (pos(c).x + pos(d).x), 0.5 * (pos(c).y + pos(d).y));
                let wheelbase: f32 = (front.0 - rear.0).hypot(front.1 - rear.1);
                if wheelbase > 0.0 && track > 0.0 {
                    track / wheelbase
                } else {
                    tracing::warn!(
                        "Degenerate wheel geometry (track {track:.1}, wheelbase \
                         {wheelbase:.1}); steering without an Ackermann term"
                    );
                    0.0
                }
            }
            _ => {
                tracing::warn!(
                    "Expected two steered and two fixed wheels, found {} and {}; steering \
                     without an Ackermann term",
                    steered.len(),
                    fixed.len()
                );
                0.0
            }
        };

        // The speed-dependent reduction CARLA applies on top of the geometry (roadmap 014).
        // Non-finite points are dropped rather than let into the interpolation.
        let mut steering_curve: Vec<(f32, f32)> = physics
            .steering_curve
            .iter()
            .map(|p| (p.x, p.y))
            .filter(|(x, y)| x.is_finite() && y.is_finite())
            .collect();
        steering_curve.sort_by(|a, b| a.0.total_cmp(&b.0));
        if steering_curve.is_empty() {
            tracing::info!("CARLA reported no steering_curve; steering without speed compensation");
            steering_curve = FLAT_STEERING_CURVE.to_vec();
        }

        let geometry = SteerGeometry {
            max_steer_angle: max_degrees.to_radians(),
            track_over_wheelbase,
            steering_curve,
        };
        tracing::info!(
            "Steering geometry from CARLA physics: limit {:.1} deg, track/wheelbase \
             {:.4}, so {:.1} deg at full lock",
            max_degrees,
            track_over_wheelbase,
            effective_tire_angle(1.0, &geometry).to_degrees(),
        );
        geometry
    }

    /// Push the light state implied by `state` to CARLA.
    ///
    /// Best effort: a light that fails to set is cosmetic, and the caller is a ROS
    /// callback with nowhere to return an error to.
    fn apply_lights(vehicle: &Arc<Mutex<Option<Vehicle>>>, state: &Arc<Mutex<AppliedState>>) {
        // Nothing to send if the state has not moved. Callbacks run at command rate.
        let lights = {
            let mut state = state.lock().unwrap();
            let desired = state.light_state();
            if state.last_lights == Some(desired) {
                return;
            }
            state.last_lights = Some(desired);
            desired
        };

        // Locks are taken state-then-vehicle everywhere; never hold the vehicle lock
        // while reaching back for the state one.
        let failed = {
            let guard = vehicle.lock().unwrap();
            match guard.as_ref() {
                Some(vehicle) => vehicle.set_light_state(&lights).err(),
                None => None,
            }
        };

        if let Some(e) = failed {
            tracing::debug!("Failed to set vehicle light state: {e}");
            // Let the next change retry rather than believing a failed write.
            state.lock().unwrap().last_lights = None;
        }
    }

    /// Apply control command from Autoware to CARLA vehicle
    ///
    /// Converts Autoware Control (physical units) to CARLA VehicleControl (0-1 normalized):
    /// - steering_tire_angle (rad) → steer (-1 to 1) via the vehicle's own max steer angle
    /// - acceleration (m/s²) → throttle (0-1) or brake (0-1)
    ///
    /// The gear comes from `/control/command/gear_cmd` (see `AppliedState`), not from the
    /// sign of the commanded velocity.
    #[allow(clippy::too_many_arguments)]
    fn apply_control_command(
        vehicle: &Arc<Mutex<Option<Vehicle>>>,
        state: &Arc<Mutex<AppliedState>>,
        geometry: &SteerGeometry,
        steering_multiplier: f32,
        compensate_steering_curve: bool,
        steer_dynamics: &SteerDynamics,
        longitudinal: Option<&crate::longitudinal_map::LongitudinalCalibration>,
        trace: Option<&crate::control_trace::ControlTrace>,
        stall: &Mutex<StallWatch>,
        pedal_lag: &Mutex<crate::pedal_lag::PedalLag>,
        first_gear: &Mutex<FirstGear>,
        faults: &crate::fault_gate::FaultGate,
        last_sent: &Mutex<Option<VehicleControl>>,
        frame_ns: i64,
        received: std::time::Instant,
        // the time the pedal lag and the steering actuator step on (the frame's stamp in
        // lockstep, scensim #201), and /clock, which the trace measures a command's age on
        (actuator_s, now_sim_s): (f64, f64),
        cmd: &autoware_control_msgs::msg::Control,
        sync: Option<&Mutex<carla::client::Client>>,
    ) -> Result<()> {
        let accel = cmd.longitudinal.acceleration;

        let applied = {
            let mut state = state.lock().unwrap();

            // Until a gear command has been seen, fall back to the old heuristic so a
            // stack without vehicle_cmd_gate still reverses.
            if !state.gear_commanded {
                state.gear = if cmd.longitudinal.velocity < -0.01 {
                    autoware_vehicle_msgs::msg::GearReport::REVERSE
                } else {
                    autoware_vehicle_msgs::msg::GearReport::DRIVE
                };
            }
            state.braking = accel < -0.01;
            let motion_before = state.motion_commanded;
            if asks_for_motion(cmd.longitudinal.velocity as f64, accel as f64) {
                state.motion_commanded = true;
            }
            // a steer_assist_loss (scensim #196) slows the actuator
            let dynamics =
                faulted_steer_dynamics(steer_dynamics, faults.steer_rate_factor(frame_ns));
            let tire_angle = steer_dynamics_step(
                &dynamics,
                state.steer_actuator,
                cmd.lateral.steering_tire_angle,
                actuator_s,
            );
            state.steer_actuator = Some((tire_angle, actuator_s));
            (*state, tire_angle, motion_before)
        };
        let (applied, tire_angle, motion_before) = applied;

        // Recorded after the vehicle lock is released: state-then-vehicle is the lock order.
        let mut sent_steer: Option<f32> = None;
        let vehicle_guard = vehicle.lock().unwrap();
        if let Some(ref v) = *vehicle_guard {
            let mut control = VehicleControl {
                throttle: 0.0,
                steer: 0.0,
                brake: 0.0,
                hand_brake: false,
                reverse: applied.is_reverse(),
                manual_gear_shift: false,
                gear: 0,
            };

            // Steering: tire angle (rad) to normalized (-1 to 1), through CARLA's own
            // Ackermann geometry rather than a straight division by the wheel limit, which
            // asks for the inner wheel's angle and so under-delivers. See docs/issues/006-*.
            // Negate: Autoware positive = left turn (ROS), CARLA positive = right turn.
            //
            // Then divide by CARLA's steering curve at the current speed: the inverse above
            // is exact only at standstill, and CARLA scales the achieved angle down with
            // speed (0.9 at 20 km/h, 0.8 at 60 on the Tesla -- roadmap 014, "Steering").
            // Indexed by the same body-frame longitudinal speed the VelocityReport carries.
            // A failed read costs the compensation for one command, not the command.
            let longitudinal_mps = v
                .transform()
                .and_then(|t| {
                    v.velocity()
                        .map(|vel| t.rotation.inverse_rotate_vector(&vel).x)
                })
                .unwrap_or(0.0);
            let factor = steer_speed_factor(geometry, compensate_steering_curve, longitudinal_mps);
            let (steer, clamped) = compensate_steer(
                -steer_command_for(tire_angle, geometry) * steering_multiplier,
                factor,
            );
            if clamped {
                tracing::debug!(
                    "Steer command saturated: {:.3} rad at {:.1} km/h needs more than full \
                     lock after the steering-curve factor {:.3}",
                    cmd.lateral.steering_tire_angle,
                    longitudinal_mps.abs() * 3.6,
                    factor
                );
            }
            control.steer = steer;

            // Longitudinal: acceleration (m/s²) → throttle or brake (0 to 1), through the
            // measured pedal maps when they are available. The fallback divides by a single
            // constant, which measurement shows to be wrong by a factor of two at full
            // throttle and up to four under braking -- see longitudinal_map.
            // The pedal maps are indexed by speed, so read it from the actor already
            // locked here rather than taking the lock again.
            let speed = v
                .velocity()
                .map(|vel| (vel.x as f64).hypot(vel.y as f64))
                .unwrap_or(0.0);
            if skip_before_motion(
                motion_before,
                cmd.longitudinal.velocity as f64,
                accel as f64,
                speed,
            ) {
                if !PRE_MOTION_LOGGED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                    tracing::info!(
                        "A stop command to the car at rest before any command asked it to move: \
                         not applied, the car stays as its spawner left it (scensim issue 204)"
                    );
                }
                return Ok(());
            }
            // An emergency overrides the control command entirely, so it is decided before
            // any of the pedal-map work below. Autoware publishes it on its own topic so
            // that it still holds when the control command does not; blending the two would
            // defeat the point.
            if applied.emergency {
                control.throttle = 0.0;
                control.brake = 1.0;
                // Once stopped, hold with the handbrake -- CARLA's automatic transmission
                // idle-creeps at zero throttle, and an emergency stop that creeps is not one.
                control.hand_brake = speed < 0.1;
                *last_sent.lock().unwrap() = Some(copy_control(&control));
                Self::fault_control(faults, frame_ns, &mut control);
                let sent_at = crate::apply_trace::mono_ns();
                Self::send_control(v, &control, sync)?;
                crate::apply_trace::applied(sent_at, Some(&control));
                return Ok(());
            }

            let pedals = match longitudinal {
                Some(cal) => cal.command_for(accel as f64, speed),
                None => crate::longitudinal_map::PedalCommand {
                    throttle: (accel / MAX_ACCEL).clamp(0.0, 1.0),
                    brake: (-accel / MAX_ACCEL).clamp(0.0, 1.0),
                    breakaway: false,
                },
            };
            // once per start from rest: the map raised the throttle to its breakaway pedal
            if pedals.breakaway {
                if !BREAKAWAY_LOGGED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                    tracing::info!(
                        "Starting from rest: throttle {:.3}, the pedal map's breakaway pedal \
                         (a lower one leaves the car standing), for {accel:.2} m/s^2",
                        pedals.throttle
                    );
                }
            } else if speed >= crate::longitudinal_map::STANDSTILL_MPS {
                BREAKAWAY_LOGGED.store(false, std::sync::atomic::Ordering::Relaxed);
            }

            // Apply what the maps chose, rather than picking the pedal from the sign of the
            // request. Those are not the same decision: CARLA's drag decelerates the car
            // harder than a mild braking request asks for -- 1.5 m/s^2 at 3 m/s against a
            // requested 0.9 -- so *holding* a gentle deceleration takes a little throttle,
            // not none. Gating on `accel < 0` zeroed that throttle and left the car
            // coasting, and measurement found it: of 39 samples where deceleration was
            // requested while moving, 35 had neither pedal applied, and the car decelerated
            // about 60% harder than asked. Braking tracked its request with a gain of 0.04.
            //
            // The two fields are mutually exclusive by construction, so this applies at
            // most one of them.
            //
            // Neutral has no drive torque, as in a real gearbox. Braking is never
            // suppressed: a deceleration command must reach the brakes whatever gear is
            // selected.
            if !applied.is_neutral() {
                control.throttle = pedals.throttle;
            }
            control.brake = pedals.brake;

            // Commanded standstill: hold with the handbrake. CARLA's automatic
            // transmission idle-creeps at zero throttle/brake, so a stopped vehicle
            // otherwise crawls to ~1 m/s under near-zero hold commands, and the next
            // firm brake command then reads as a -10 m/s² spike -- which scenario
            // tooling validating against vehicle performance bounds treats as fatal.
            //
            // PARK holds unconditionally, which is what the gear means.
            if hold_with_handbrake(
                applied.is_park(),
                cmd.longitudinal.velocity as f64,
                accel as f64,
                speed,
            ) {
                control.hand_brake = true;
                if applied.is_park() {
                    control.throttle = 0.0;
                }
            }

            // The brake hydraulics and motor lag CARLA's model lacks (roadmap 051 K3), on the
            // pedals as decided: what the car gets is what a real one would by now.
            let (throttle, brake) =
                pedal_lag
                    .lock()
                    .unwrap()
                    .step(control.throttle, control.brake, actuator_s);
            control.throttle = throttle;
            control.brake = brake;

            // scensim #201: a car started at a velocity is in gear 0, and CARLA's gearbox may
            // leave it there under a light throttle. Select first for this command; the next
            // one hands the gearbox back, in gear. Only until the car was seen in a gear: a
            // shift passes through gear 0 too. The gear is read from the actor's state, not
            // by RPC.
            let gear = v.control().map(|c| c.gear).unwrap_or(1);
            if first_gear
                .lock()
                .unwrap()
                .engage(gear, speed, control.throttle, control.reverse)
            {
                control.manual_gear_shift = true;
                control.gear = 1;
                if !FIRST_GEAR_LOGGED.swap(true, std::sync::atomic::Ordering::Relaxed) {
                    tracing::info!(
                        "Moving at {speed:.2} m/s in gear 0 with throttle {:.3}: first gear \
                         selected (scensim #201)",
                        control.throttle
                    );
                }
            }

            // The two stages the bridge owns: turning the command into a CARLA control, and
            // the RPC that delivers it. Recorded rather than inferred -- see control_trace.
            // Actuator faults (scensim #196), on what is about to be sent; kept unfaulted for a
            // resend at a window's edge (scensim #370).
            *last_sent.lock().unwrap() = Some(copy_control(&control));
            Self::fault_control(faults, frame_ns, &mut control);
            sent_steer = Some(control.steer);
            let converted = std::time::Instant::now();
            let sent_at = crate::apply_trace::mono_ns();
            Self::send_control(v, &control, sync)?;
            crate::apply_trace::applied(sent_at, Some(&control));

            // Did that command actually do anything? Everything needed to answer is in
            // scope here and nowhere else: what Autoware asked for, what pedal it became,
            // and how fast the actor is going. Nothing intervenes -- a stuck vehicle is
            // not this bridge's to free -- but a run that spends two minutes applying
            // throttle to a stationary car should not do it silently.
            let stuck_now = !applied.is_park()
                && !applied.is_neutral()
                && !control.hand_brake
                && control.throttle >= STALL_MIN_THROTTLE
                && control.brake <= 0.01
                && (cmd.longitudinal.velocity.abs() as f64) > STALL_SPEED_MPS
                && speed < STALL_SPEED_MPS;
            let moving = speed >= STALL_SPEED_MPS;
            if let Some(event) = stall.lock().unwrap().observe(converted, stuck_now, moving) {
                match event {
                    StallEvent::Stuck { seconds } => tracing::warn!(
                        "Commanded to move but stationary for {seconds:.0}s: throttle \
                         {:.3}, no brake, gear {}, asked for {:.2} m/s, measured \
                         {:.2} m/s. The command path is doing its job, so the vehicle is \
                         being held by the simulation -- wedged geometry is what this was \
                         when it was traced (docs/issues/016).",
                        control.throttle,
                        applied.gear,
                        cmd.longitudinal.velocity,
                        speed
                    ),
                    StallEvent::Recovered { seconds } => {
                        tracing::info!("Moving again after {seconds:.0}s commanded-but-stationary")
                    }
                }
            }
            if let Some(t) = trace {
                let stamp = cmd.stamp.sec as f64 + cmd.stamp.nanosec as f64 * 1e-9;
                // Both in simulation time, so the difference is the command's real staleness
                // when the bridge finally acted on it -- queueing included.
                let age_ms = (now_sim_s - stamp) * 1e3;
                t.record(
                    stamp,
                    received,
                    converted,
                    std::time::Instant::now(),
                    age_ms,
                );
            }

            tracing::debug!(
                "Applied control: steer={:.3}, throttle={:.3}, brake={:.3}, accel={:.2} m/s², \
                 gear={}",
                control.steer,
                control.throttle,
                control.brake,
                accel,
                applied.gear,
            );
        }
        drop(vehicle_guard);
        if let Some(steer) = sent_steer {
            state.lock().unwrap().last_steer = steer;
        }

        // Brake and reverse lights follow the control that was just applied. Done after
        // the vehicle lock is released, and only when the state actually changed.
        Self::apply_lights(vehicle, state);

        Ok(())
    }

    /// The measured front-wheel steering angle in ROS convention (radians, positive left).
    ///
    /// CARLA reports the physical wheel angle in degrees. Reporting the *commanded* value
    /// instead -- which this used to do, via `Vehicle::control()` -- hands Autoware's MPC
    /// back the command it just issued and removes the actuator from its loop entirely.
    /// See `docs/issues/009-*`.
    fn measured_steering_angle(&self, vehicle: &Vehicle, commanded_steer: f32) -> f32 {
        // `VehicleWheelLocation` is an autocxx-generated POD without `Copy`, so the two
        // wheels are read one at a time rather than through an array.
        let front = vehicle
            .wheel_steer_angle(VehicleWheelLocation::FL_Wheel)
            .and_then(|fl| {
                vehicle
                    .wheel_steer_angle(VehicleWheelLocation::FR_Wheel)
                    .map(|fr| (fl, fr))
            });

        match front {
            Ok((fl, fr)) => {
                let mean_degrees = 0.5 * (fl + fr);
                // Negate: CARLA positive = right turn, Autoware positive = left turn.
                -mean_degrees.to_radians()
            }
            _ => {
                // Rate-limited by being a debug line: a CARLA build without the API would
                // otherwise log at 20 Hz for the whole run.
                tracing::debug!("Wheel steer angle unavailable; reporting the commanded angle");
                -effective_tire_angle(commanded_steer, &self.steer_geometry)
            }
        }
    }

    /// Drive the car while it is MANUAL: hold the lane at the speed it had when the driver
    /// took over. Call once per frame from the main loop; a no-op unless `allow_manual`.
    ///
    /// A scripted stand-in for the person who answered a takeover request, so a scenario
    /// can go on after the takeover with the car still on its road. Steering is pure
    /// pursuit on CARLA's own lane centre, `MANUAL_LOOKAHEAD_*` ahead on the lane committed
    /// at the takeover (`ManualDriver`: straight on at a junction, the gentler turn at a
    /// T-junction), through the same Ackermann inverse and steering-curve compensation as
    /// Autoware's commands; speed is a proportional hold through the pedal maps, slowing
    /// for curves and stopping where the lane ends. CARLA's Traffic Manager was the other way to do it, but in synchronous mode it
    /// is ticked only by the process that ticks the world (carla-scenario-bridge), so this
    /// bridge cannot hand it a vehicle on its own.
    ///
    /// The map is fetched on the first call of a session (an RPC carrying the OpenDRIVE),
    /// so the cost lands at the start and not at the takeover.
    pub fn drive_manual(&self, world: &World) -> Result<()> {
        if !self.mode.allow_manual() {
            return Ok(());
        }
        let mut driver_guard = self.manual_driver.borrow_mut();
        let driver = &mut *driver_guard;
        if driver.map.is_none() {
            driver.map = Some(world.map()?);
        }
        if !self.mode.is_manual() {
            driver.release();
            return Ok(());
        }
        let guard = self.vehicle.lock().unwrap();
        let Some(ref v) = *guard else {
            return Ok(());
        };
        let transform = v.transform()?;
        let velocity = v.velocity()?;
        let body_velocity = transform.rotation.inverse_rotate_vector(&velocity);
        let longitudinal_mps = body_velocity.x as f64;
        let speed = (velocity.x as f64).hypot(velocity.y as f64);
        let target = *driver.target_speed.get_or_insert_with(|| {
            tracing::info!(
                "MANUAL: the scripted driver holds the lane at {:.2} m/s ({:.1} km/h)",
                speed,
                speed * 3.6
            );
            speed
        });

        // The rear axle, where pure pursuit's geometry is exact, in CARLA's frame.
        let yaw = transform.rotation.yaw as f64;
        let (s, c) = yaw.to_radians().sin_cos();
        let (bx, by) = (self.base_link_in_actor.x, self.base_link_in_actor.y);
        let rear_x = transform.location.x as f64 + bx * c - by * s;
        let rear_y = transform.location.y as f64 + bx * s + by * c;

        // The committed lane: projected once, then extended along its own successors.
        if driver.tail.is_none() {
            let map = driver.map.as_ref().expect("fetched above");
            if let Some(here) = map.waypoint_at(&transform.location)? {
                driver.path.push_back(path_point(&here));
                driver.tail = Some(here);
            }
        }
        let lookahead = manual_lookahead_m(speed);
        trim_passed(&mut driver.path, rear_x, rear_y, yaw);
        while !driver.ends {
            let Some(tail) = driver.tail.as_ref() else {
                break;
            };
            let last = path_point(tail);
            if (last.x - rear_x).hypot(last.y - rear_y) >= lookahead + MANUAL_PATH_HORIZON_M {
                break;
            }
            let mut next: Vec<_> = tail.next(MANUAL_PATH_STEP_M)?.iter().collect();
            let yaws: Vec<f32> = next.iter().map(|w| w.transform().rotation.yaw).collect();
            match straightest(&yaws, last.yaw_deg) {
                Some(i) => {
                    let w = next.swap_remove(i);
                    driver.path.push_back(path_point(&w));
                    driver.tail = Some(w);
                }
                None => {
                    tracing::info!(
                        "MANUAL: the lane ends at ({:.1}, {:.1}); the scripted driver stops there",
                        last.x,
                        last.y
                    );
                    driver.ends = true;
                }
            }
        }

        // Steering: pure pursuit on the committed path; speed: the held one, lower for a
        // curve or the end of the road ahead.
        let (tire_angle, target) = manual_step(
            &mut driver.path,
            driver.ends,
            rear_x,
            rear_y,
            yaw,
            speed,
            target,
        );
        let factor = steer_speed_factor(
            &self.steer_geometry,
            self.compensate_steering_curve,
            longitudinal_mps as f32,
        );
        let (steer, _) = compensate_steer(
            steer_command_for(tire_angle as f32, &self.steer_geometry),
            factor,
        );

        let accel = hold_speed_accel(target, speed);
        let pedals = match self.longitudinal.as_ref() {
            Some(cal) => cal.command_for(accel, speed),
            None => crate::longitudinal_map::PedalCommand {
                throttle: (accel as f32 / MAX_ACCEL).clamp(0.0, 1.0),
                brake: (-accel as f32 / MAX_ACCEL).clamp(0.0, 1.0),
                breakaway: false,
            },
        };
        let stopped = target < HANDBRAKE_ENGAGE_SPEED_MPS && speed < HANDBRAKE_ENGAGE_SPEED_MPS;
        // not Autoware's: nothing for a fault's edge to send again (scensim #370)
        *self.last_sent.lock().unwrap() = None;
        let control = VehicleControl {
            throttle: if stopped { 0.0 } else { pedals.throttle },
            steer,
            brake: pedals.brake,
            hand_brake: stopped,
            reverse: false,
            manual_gear_shift: false,
            gear: 0,
        };
        let sent_at = crate::apply_trace::mono_ns();
        Self::send_control(v, &control, self.sync.as_deref())?;
        crate::apply_trace::applied(sent_at, Some(&control));
        tracing::debug!(
            "MANUAL: steer={steer:.3} (tire {tire_angle:.3} rad), throttle={:.3}, brake={:.3}, \
             v={speed:.2} -> {target:.2} m/s",
            pedals.throttle,
            pedals.brake
        );
        Ok(())
    }

    /// Publish vehicle status to Autoware
    ///
    /// Report the vehicle at rest, once, as the last word on a vehicle that has gone.
    ///
    /// Called when the scenario runner has despawned the ego. Without it the last report
    /// Autoware holds is the ego's final speed -- scenarios end on a position condition,
    /// usually at 3 m/s -- and a long-lived stack carries that into the next scenario: its
    /// first /clock tick resumes an EKF still moving at that speed while the new ego sits
    /// still, which the pose-instability detector reports as an ERROR before
    /// localization is re-initialized. Stamped with the last frame time the bridge saw for
    /// the vehicle, so it lands ahead of the next scenario's first tick.
    pub fn publish_standstill(&self, stamp: &builtin_interfaces::msg::Time) -> Result<()> {
        self.velocity_pub
            .publish(&autoware_vehicle_msgs::msg::VelocityReport {
                header: std_msgs::msg::Header {
                    stamp: stamp.clone(),
                    frame_id: "base_link".to_string(),
                },
                longitudinal_velocity: 0.0,
                lateral_velocity: 0.0,
                heading_rate: 0.0,
            })?;
        Ok(())
    }

    /// The actuator faults in force at the frame `frame_ns` on a control about to be sent
    /// (scensim #196); with none, the control as it was, bit for bit.
    fn fault_control(
        faults: &crate::fault_gate::FaultGate,
        frame_ns: i64,
        control: &mut VehicleControl,
    ) {
        let mut pedals = crate::fault_gate::Pedals {
            throttle: control.throttle,
            brake: control.brake,
            steer: control.steer,
        };
        faults.on_control(frame_ns, &mut pedals);
        control.throttle = pedals.throttle;
        control.brake = pedals.brake;
        control.steer = pedals.steer;
    }

    /// LibCarla's async apply, or, in lockstep, a synchronous batch through `sync`, so the
    /// server holds the control when this returns (scensim #201).
    fn send_control(
        v: &Vehicle,
        control: &carla::rpc::VehicleControl,
        sync: Option<&Mutex<carla::client::Client>>,
    ) -> Result<()> {
        match sync {
            None => v.apply_control(control)?,
            Some(client) => {
                let cmd = carla::rpc::Command::apply_vehicle_control(v.id(), copy_control(control));
                client.lock().unwrap().apply_batch_sync(vec![cmd], false)?;
            }
        }
        Ok(())
    }

    /// Applies a queued control synchronously (the lockstep frame's answer).
    pub fn apply_stamped(
        &self,
        received: std::time::Instant,
        msg: &autoware_control_msgs::msg::Control,
    ) -> Result<()> {
        if self.mode.is_manual() {
            return Ok(());
        }
        // Applied on the frame its stamp names (`answer_frame` takes it by that stamp): the
        // pedal lag steps on it, not on /clock (scensim #201).
        let frame_stamp_ns = crate::pilot_lockstep::stamp_ns(&msg.stamp);
        (self.applier)(received, msg, self.sync.as_deref(), Some(frame_stamp_ns))
    }

    /// Sends the control CARLA holds again, through the actuator faults, when a fault's window
    /// starts or ends at the frame being processed and no command has gone out on it yet
    /// (scensim #370; `FaultGate::needs_resend`). Called by the main loop after the spin, so
    /// a command drained in it has already gone out and none is sent twice. CARLA holds the
    /// last control until another replaces it: without this, the onset frame's unfaulted
    /// control ran one more tick whenever Autoware's next command arrived after acb had taken
    /// the window's first frame, which it did in all fifteen v3 runs after the pause a fault
    /// request makes. Not in lockstep, which applies a control every frame, nor in MANUAL.
    pub fn resend_at_fault_edge(&self, faults: &crate::fault_gate::FaultGate) -> Result<()> {
        if self.sync.is_some() || self.mode.is_manual() {
            return Ok(());
        }
        let frame_ns = self.frame_ns.load(std::sync::atomic::Ordering::Relaxed);
        if !faults.needs_resend(frame_ns) {
            return Ok(());
        }
        // taken and released before the vehicle's lock: the command path holds the vehicle
        // while it records what it sends
        let last = self.last_sent.lock().unwrap().as_ref().map(copy_control);
        let Some(mut control) = last else {
            return Ok(());
        };
        let guard = self.vehicle.lock().unwrap();
        let Some(ref v) = *guard else {
            return Ok(());
        };
        Self::fault_control(faults, frame_ns, &mut control);
        let sent_at = crate::apply_trace::mono_ns();
        Self::send_control(v, &control, None)?;
        crate::apply_trace::applied(sent_at, Some(&control));
        tracing::info!(
            "Actuator fault window edge at sim {frame_ns} ns without a command: the last \
             control sent again as throttle={:.3} brake={:.3} steer={:.3} (scensim #370)",
            control.throttle,
            control.brake,
            control.steer
        );
        Ok(())
    }

    /// Tell the command path which frame is being processed. Called by the main loop with
    /// the frame's stamp *before* it spins the executor, so every command drained in that
    /// spin is stamped with this frame (docs/issues/024).
    pub fn set_frame_time(&self, stamp: &builtin_interfaces::msg::Time) {
        *self.frame_time.lock().unwrap() = stamp.sec as f64 + stamp.nanosec as f64 * 1e-9;
        self.frame_ns.store(
            crate::fault_gate::stamp_ns(stamp),
            std::sync::atomic::Ordering::Relaxed,
        );
    }

    /// The command watchdog, once per frame after the executor has been spun.
    ///
    /// CARLA keeps the last `VehicleControl` applied until another replaces it, so when
    /// Autoware stops commanding the vehicle the bridge must say so itself: past
    /// `control_cmd_timeout_s` of simulation time without a `/control/command/control_cmd`,
    /// release the throttle, brake at `WATCHDOG_DECEL_MPS2` through the pedal maps, hold
    /// the wheel where it was, turn the hazards on, and hold with the handbrake once
    /// stopped. The next command hands the vehicle back (see the control callback).
    pub fn watch_commands(&self) -> Result<()> {
        if self.mode.is_manual() {
            // The scripted driver has the car and Autoware's commands are ignored on
            // purpose; returning to AUTONOMOUS must not read that gap as a dead stack.
            self.watchdog.lock().unwrap().disarm();
            return Ok(());
        }
        let now = *self.frame_time.lock().unwrap();
        let verdict = self.watchdog.lock().unwrap().check(now);
        if !verdict.brakes() {
            return Ok(());
        }
        let age_s = match verdict {
            Verdict::Unarmed | Verdict::Fresh => return Ok(()),
            Verdict::Tripped { age_s } => {
                tracing::error!(
                    "No /control/command/control_cmd for {age_s:.2} s of simulation time \
                     (timeout {:.2} s): Autoware has stopped commanding the vehicle, and \
                     CARLA would hold the last command -- throttle included -- forever. \
                     Braking to a stop at {WATCHDOG_DECEL_MPS2} m/s^2 with the hazards on \
                     until commands resume (docs/issues/024)",
                    self.watchdog.lock().unwrap().timeout_s()
                );
                age_s
            }
            Verdict::Stale { age_s } => age_s,
        };

        let (steer, reverse) = {
            let mut state = self.state.lock().unwrap();
            state.braking = true;
            if state.hazard_lights != autoware_vehicle_msgs::msg::HazardLightsReport::ENABLE {
                state.hazard_lights = autoware_vehicle_msgs::msg::HazardLightsReport::ENABLE;
                state.watchdog_hazards = true;
            }
            (state.last_steer, state.is_reverse())
        };
        {
            // State lock released above: state-then-vehicle is the lock order.
            let guard = self.vehicle.lock().unwrap();
            if let Some(ref v) = *guard {
                let speed = v
                    .velocity()
                    .map(|vel| (vel.x as f64).hypot(vel.y as f64))
                    .unwrap_or(0.0);
                let control =
                    watchdog_stop_control(self.longitudinal.as_ref(), speed, steer, reverse);
                // not Autoware's: nothing for a fault's edge to send again (scensim #370)
                *self.last_sent.lock().unwrap() = None;
                let sent_at = crate::apply_trace::mono_ns();
                Self::send_control(v, &control, self.sync.as_deref())?;
                crate::apply_trace::applied(sent_at, Some(&control));
                tracing::debug!(
                    "Watchdog stop: command {age_s:.2} s old, {speed:.2} m/s, brake {:.3}, \
                     handbrake {}",
                    control.brake,
                    control.hand_brake
                );
            }
        }
        Self::apply_lights(&self.vehicle, &self.state);
        Ok(())
    }

    /// Should be called in the main loop at regular intervals (e.g., 20 Hz)
    ///
    /// # Arguments
    /// * `stamp` - the frame's CARLA time plus BASE_NS (`SimClock::stamp`)
    /// * `faults` - the sensor fault gate (scensim #198), which may hold the `velocity` and
    ///   `steering` reports back
    pub fn publish_status(
        &self,
        stamp: &builtin_interfaces::msg::Time,
        faults: &crate::fault_gate::FaultGate,
    ) -> Result<()> {
        let at = crate::fault_gate::stamp_ns(stamp);
        let vehicle_guard = self.vehicle.lock().unwrap();
        if let Some(ref vehicle) = *vehicle_guard {
            let ros_timestamp = stamp.clone();

            // Get vehicle state from CARLA
            let transform = vehicle.transform()?;
            let velocity_vec = vehicle.velocity()?;
            let angular_velocity_vec = vehicle.angular_velocity()?;
            let control = vehicle.control()?;
            let state = *self.state.lock().unwrap();

            // VelocityReport is a base_link message. CARLA reports velocity in world
            // coordinates, so it has to be rotated into the vehicle's own frame before
            // publishing -- otherwise "lateral" is a world-Y component and "longitudinal"
            // is an unsigned magnitude that stays positive while reversing. See
            // `docs/issues/003-*`.
            let body_velocity = transform.rotation.inverse_rotate_vector(&velocity_vec);
            // CARLA reports angular velocity in DEGREES per second (measured, see
            // docs/issues/008); the cross product below and heading_rate want rad/s.
            let body_angular = transform
                .rotation
                .inverse_rotate_vector(&angular_velocity_vec);
            let body_angular = nalgebra::Vector3::new(
                (body_angular.x as f64).to_radians(),
                (body_angular.y as f64).to_radians(),
                (body_angular.z as f64).to_radians(),
            );
            // CARLA measures at the actor origin; base_link is the rear axle, 1.386 m behind
            // it on a model3. Longitudinal speed is the same at both, but lateral velocity
            // differs by yaw_rate x offset -- published uncorrected, the rear axle appeared
            // to slide sideways in every turn. Same correction as the odometry twist in
            // `AutowareCoordinator::tick`; see `coordinate_conversion::velocity_at_offset`
            // and roadmap 014.
            let base_link_velocity = crate::coordinate_conversion::velocity_at_offset(
                &nalgebra::Vector3::new(
                    body_velocity.x as f64,
                    body_velocity.y as f64,
                    body_velocity.z as f64,
                ),
                &body_angular,
                &self.base_link_in_actor,
            );
            let longitudinal_velocity = base_link_velocity.x as f32;
            // Negate: CARLA body Y = right (left-handed), ROS lateral = left (right-handed)
            let lateral_velocity = -base_link_velocity.y as f32;
            // Negate: CARLA Z angular = clockwise, ROS yaw rate = counter-clockwise. The
            // same at every point of a rigid body, so no offset term. Body-frame z rather
            // than world z, which differ only on a slope.
            let heading_rate = -body_angular.z as f32;

            // Publish VelocityReport
            let velocity_report = autoware_vehicle_msgs::msg::VelocityReport {
                header: std_msgs::msg::Header {
                    stamp: ros_timestamp.clone(),
                    frame_id: "base_link".to_string(),
                },
                longitudinal_velocity,
                lateral_velocity,
                heading_rate,
            };

            if faults.pass("velocity", at) {
                self.velocity_pub.publish(&velocity_report)?;
            }

            // Publish SteeringReport from the measured wheel angle
            let steering_report = autoware_vehicle_msgs::msg::SteeringReport {
                stamp: ros_timestamp.clone(),
                steering_tire_angle: if self.report_measured_steering {
                    self.measured_steering_angle(vehicle, control.steer)
                } else {
                    // Negate: CARLA positive = right turn, Autoware positive = left turn.
                    // The command is multiplied back by the factor it was divided by -- which is
                    // where CARLA applies the curve, before Ackermann -- so the echo stays what
                    // Autoware asked for rather than the pre-distorted command.
                    -effective_tire_angle(
                        control.steer
                            * steer_speed_factor(
                                &self.steer_geometry,
                                self.compensate_steering_curve,
                                longitudinal_velocity,
                            ),
                        &self.steer_geometry,
                    )
                },
            };

            if faults.pass("steering", at) {
                self.steering_pub.publish(&steering_report)?;
            }

            // Publish ControlModeReport: AUTONOMOUS, or MANUAL after an accepted takeover
            // (allow_manual:=true; see `ControlMode`)
            let control_mode = autoware_vehicle_msgs::msg::ControlModeReport {
                stamp: ros_timestamp.clone(),
                mode: self.mode.report(),
            };

            self.control_mode_pub.publish(&control_mode)?;

            // Publish GearReport for the gear actually applied
            let gear_report = autoware_vehicle_msgs::msg::GearReport {
                stamp: ros_timestamp.clone(),
                report: state.gear,
            };

            self.gear_pub.publish(&gear_report)?;

            // Publish the light reports, so Autoware sees its own requests acknowledged
            self.turn_indicators_pub.publish(
                &autoware_vehicle_msgs::msg::TurnIndicatorsReport {
                    stamp: ros_timestamp.clone(),
                    report: state.turn_indicators,
                },
            )?;

            self.hazard_lights_pub
                .publish(&autoware_vehicle_msgs::msg::HazardLightsReport {
                    stamp: ros_timestamp.clone(),
                    report: state.hazard_lights,
                })?;

            // Publish ActuationStatusStamped in CARLA's own normalization, which is what
            // the message is defined in.
            self.actuation_pub
                .publish(&tier4_vehicle_msgs::msg::ActuationStatusStamped {
                    header: std_msgs::msg::Header {
                        stamp: ros_timestamp,
                        frame_id: "base_link".to_string(),
                    },
                    status: tier4_vehicle_msgs::msg::ActuationStatus {
                        accel_status: control.throttle as f64,
                        brake_status: control.brake as f64,
                        steer_status: control.steer as f64,
                    },
                })?;

            tracing::trace!(
                "Published vehicle status: vel={:.2} m/s, steer={:.3} rad, gear={}",
                longitudinal_velocity,
                steering_report.steering_tire_angle,
                state.gear,
            );
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // scensim #201: CARLA's gearbox reports gear 0 while it shifts; at speed that is not a
    // start, and first gear there would be a downshift.
    #[test]
    fn first_gear_only_before_the_car_was_seen_in_gear() {
        let mut f = FirstGear::default();
        assert!(f.engage(0, 8.41, 0.4, false), "the velocity start");
        assert!(!f.engage(1, 8.45, 0.4, false));
        assert!(!f.engage(0, 15.0, 0.4, false), "mid-shift from 1 to 2");
        let mut g = FirstGear::default();
        assert!(!g.engage(1, 0.5, 0.4, false), "started from rest, in gear");
        assert!(!g.engage(0, 9.0, 0.4, false), "a later shift");
    }

    // scensim #201, repeat 8 of the #176 rerun: 8.41 m/s at NPC start, gear 0, throttle
    // 0.03 to 0.11, and CARLA's gearbox never left gear 0.
    #[test]
    fn a_car_started_at_a_velocity_in_neutral_is_put_in_first() {
        assert!(engage_first_gear(0, 8.41, 0.032, false));
        assert!(engage_first_gear(0, 8.41, 0.416, false));
    }

    #[test]
    fn a_car_in_gear_or_at_rest_is_left_to_the_gearbox() {
        assert!(!engage_first_gear(1, 8.41, 0.1, false), "already in gear");
        assert!(!engage_first_gear(3, 20.0, 0.5, false), "already in gear");
        assert!(
            !engage_first_gear(0, 0.0, 0.4, false),
            "from rest: unchanged, the gearbox engages"
        );
        assert!(!engage_first_gear(0, 0.05, 0.4, false), "below standstill");
    }

    #[test]
    fn no_throttle_or_reverse_engages_nothing() {
        assert!(
            !engage_first_gear(0, 8.41, 0.0, false),
            "coasting or braking"
        );
        assert!(
            !engage_first_gear(0, 8.41, 0.3, true),
            "reverse is CARLA's own"
        );
    }

    #[test]
    fn watchdog_stop_releases_the_throttle_and_brakes() {
        let c = watchdog_stop_control(None, 15.0, 0.12, false);
        assert_eq!(c.throttle, 0.0);
        assert!((c.brake - (WATCHDOG_DECEL_MPS2 as f32 / MAX_ACCEL)).abs() < 1e-6);
        assert!(
            !c.hand_brake,
            "no handbrake while moving: it locks the rear wheels"
        );
        assert_eq!(c.steer, 0.12, "the wheel stays where Autoware left it");
        assert!(!c.reverse);
    }

    #[test]
    fn watchdog_stop_holds_a_stopped_car() {
        let c = watchdog_stop_control(None, 0.05, -0.3, true);
        assert_eq!(c.throttle, 0.0);
        assert_eq!(c.brake, 1.0);
        assert!(c.hand_brake);
        assert!(c.reverse, "the gear is not the watchdog's to change");
    }

    /// scensim issue 204: before the vehicle session's first command asking for motion, a
    /// stop command to a car at rest is not applied, so a car its world server released for a
    /// start speed is not parked again by the pilot's pre-start hold (simple_pilot's is v 0,
    /// accel -1.5). A command to a moving car always applies, brake requests included.
    #[test]
    fn a_hold_at_rest_before_the_first_motion_command_is_not_applied() {
        // (1) the pilot's hold, car at rest, nothing asked to move yet: skipped
        assert!(skip_before_motion(false, 0.0, -1.5, 0.0));
        assert!(skip_before_motion(false, 0.0, 0.0, 0.05));
        // (2) a brake request to a car moving at its start speed: applied at once
        assert!(!skip_before_motion(false, 0.0, -6.0, 10.0));
        assert!(!skip_before_motion(false, 0.0, -1.5, 0.2));
        // (3) once motion was asked for, every command applies as before
        assert!(!skip_before_motion(true, 0.0, -1.5, 0.0));
        // a motion command itself is never skipped
        assert!(!skip_before_motion(false, 5.0, 0.0, 0.0));
        assert!(!skip_before_motion(false, 0.0, 0.5, 0.0));
        assert!(!skip_before_motion(false, -1.0, 0.0, 0.0));
    }

    #[test]
    fn what_asks_for_motion() {
        assert!(asks_for_motion(0.5, 0.0));
        assert!(asks_for_motion(-0.5, 0.0));
        assert!(asks_for_motion(0.0, 0.3));
        assert!(!asks_for_motion(0.0, -1.5));
        assert!(!asks_for_motion(0.005, 0.005));
    }

    #[test]
    fn handbrake_waits_for_the_car_to_stop() {
        // Autoware reaches velocity 0 while the car still rolls: service brake only.
        assert!(!hold_with_handbrake(false, 0.0, -3.4, 0.8));
        assert!(!hold_with_handbrake(false, 0.0, -0.4, 0.1));
        // At rest under a standstill command: hold.
        assert!(hold_with_handbrake(false, 0.0, -0.4, 0.05));
        assert!(hold_with_handbrake(false, 0.0, 0.0, 0.0));
        // Moving or accelerating commands never hold; PARK always does.
        assert!(!hold_with_handbrake(false, 1.0, -0.4, 0.0));
        assert!(!hold_with_handbrake(false, 0.0, 0.5, 0.0));
        assert!(hold_with_handbrake(true, 3.0, 1.0, 5.0));
    }

    fn dyn_(rate_deg_s: f32, tau: f32) -> SteerDynamics {
        SteerDynamics {
            rate_limit: rate_deg_s.to_radians(),
            time_constant: tau,
        }
    }

    #[test]
    fn steer_dynamics_off_or_first_command_passes_through() {
        assert_eq!(
            steer_dynamics_step(&SteerDynamics::default(), Some((0.0, 1.0)), 0.3, 1.05),
            0.3
        );
        assert_eq!(steer_dynamics_step(&dyn_(20.0, 0.2), None, 0.3, 1.0), 0.3);
    }

    #[test]
    fn steer_rate_limit_caps_the_step() {
        // 20 deg/s for 0.05 s = 1 deg.
        let next = steer_dynamics_step(&dyn_(20.0, 0.0), Some((0.0, 10.0)), 0.5, 10.05);
        assert!((next - 1f32.to_radians()).abs() < 1e-6, "{next}");
        let back = steer_dynamics_step(&dyn_(20.0, 0.0), Some((0.0, 10.0)), -0.5, 10.05);
        assert!((back + 1f32.to_radians()).abs() < 1e-6, "{back}");
        // A small change inside the limit lands exactly.
        assert_eq!(
            steer_dynamics_step(&dyn_(20.0, 0.0), Some((0.0, 10.0)), 0.01, 10.05),
            0.01
        );
    }

    #[test]
    fn steer_lag_reaches_63_percent_after_one_time_constant() {
        let d = dyn_(0.0, 0.2);
        let (mut angle, mut t) = (0.0f32, 0.0f64);
        for _ in 0..4 {
            angle = steer_dynamics_step(&d, Some((angle, t)), 0.1, t + 0.05);
            t += 0.05;
        }
        let expected = 0.1 * (1.0 - (-1.0f32).exp());
        assert!((angle - expected).abs() < 1e-5, "{angle} vs {expected}");
    }

    #[test]
    fn steer_assist_loss_scales_the_rate_limit() {
        // scensim #196: the steering follows at `rate` of its rate limit
        let d = dyn_(20.0, 0.2);
        let f = faulted_steer_dynamics(&d, Some(0.5));
        assert!((f.rate_limit - 10f32.to_radians()).abs() < 1e-6);
        assert_eq!(f.time_constant, 0.2);
        // a 20 Hz step from straight towards full lock: half the step
        let full = steer_dynamics_step(&d, Some((0.0, 1.0)), 1.0, 1.05);
        let half = steer_dynamics_step(&f, Some((0.0, 1.0)), 1.0, 1.05);
        assert!((half - full / 2.0).abs() < 1e-6, "{half} vs {full}");
    }

    #[test]
    fn steer_assist_loss_without_a_rate_limit_scales_carlas_own_slew() {
        let off = SteerDynamics::default();
        let f = faulted_steer_dynamics(&off, Some(0.2));
        assert!((f.rate_limit - 0.2 * CARLA_STEER_SLEW_DEG_S.to_radians()).abs() < 1e-6);
        assert_eq!(f.time_constant, 0.0);
        assert!(!f.is_off());
    }

    #[test]
    fn no_steer_assist_loss_leaves_the_dynamics_as_they_are() {
        for d in [SteerDynamics::default(), dyn_(20.0, 0.2), dyn_(0.0, 0.1)] {
            assert_eq!(faulted_steer_dynamics(&d, None), d);
        }
    }

    #[test]
    fn steer_dynamics_bounds_a_long_gap_and_ignores_time_going_back() {
        let d = dyn_(20.0, 0.0);
        let after_pause = steer_dynamics_step(&d, Some((0.0, 0.0)), 1.0, 600.0);
        assert!((after_pause - (20f32.to_radians() * MAX_STEER_DYNAMICS_DT as f32)).abs() < 1e-6);
        assert_eq!(steer_dynamics_step(&d, Some((0.2, 5.0)), 1.0, 4.0), 0.2);
    }
    use autoware_vehicle_msgs::msg::{GearReport, HazardLightsReport, TurnIndicatorsReport};

    /// Matches stock `autoware_universe.cpp`: only AUTONOMOUS succeeds.
    #[test]
    fn control_mode_request_matches_the_stock_ego_simulation() {
        use autoware_vehicle_msgs::srv::control_mode_command::ControlModeCommand_Request as Req;
        assert!(control_mode_request_accepted(Req::AUTONOMOUS, false));
        assert!(!control_mode_request_accepted(Req::MANUAL, false));
        assert!(!control_mode_request_accepted(Req::NO_COMMAND, false));
        assert!(!control_mode_request_accepted(
            Req::AUTONOMOUS_STEER_ONLY,
            false
        ));
        assert!(!control_mode_request_accepted(
            Req::AUTONOMOUS_VELOCITY_ONLY,
            false
        ));
        assert!(!control_mode_request_accepted(200, false));
        assert_eq!(control_mode_name(Req::MANUAL), "MANUAL");
        assert_eq!(control_mode_name(200), "UNKNOWN");
    }

    /// allow_manual adds MANUAL and nothing else.
    #[test]
    fn allow_manual_accepts_manual_only() {
        use autoware_vehicle_msgs::srv::control_mode_command::ControlModeCommand_Request as Req;
        assert!(control_mode_request_accepted(Req::AUTONOMOUS, true));
        assert!(control_mode_request_accepted(Req::MANUAL, true));
        assert!(!control_mode_request_accepted(Req::NO_COMMAND, true));
        assert!(!control_mode_request_accepted(
            Req::AUTONOMOUS_STEER_ONLY,
            true
        ));
        assert!(!control_mode_request_accepted(
            Req::AUTONOMOUS_VELOCITY_ONLY,
            true
        ));
        assert!(!control_mode_request_accepted(200, true));
    }

    #[test]
    fn control_mode_reports_what_was_accepted() {
        use autoware_vehicle_msgs::{
            msg::ControlModeReport as Rep,
            srv::control_mode_command::ControlModeCommand_Request as Req,
        };
        // Default: MANUAL refused, the report stays AUTONOMOUS.
        let stock = ControlMode::new(false);
        assert!(!stock.request(Req::MANUAL));
        assert!(!stock.is_manual());
        assert_eq!(stock.report(), Rep::AUTONOMOUS);

        let m = ControlMode::new(true);
        assert_eq!(m.report(), Rep::AUTONOMOUS);
        assert!(m.request(Req::MANUAL));
        assert!(m.is_manual());
        assert_eq!(m.report(), Rep::MANUAL);
        // A refused request changes nothing.
        assert!(!m.request(Req::AUTONOMOUS_STEER_ONLY));
        assert_eq!(m.report(), Rep::MANUAL);
        // AUTONOMOUS hands the car back; so does a new session.
        assert!(m.request(Req::AUTONOMOUS));
        assert_eq!(m.report(), Rep::AUTONOMOUS);
        assert!(m.request(Req::MANUAL));
        m.reset();
        assert_eq!(m.report(), Rep::AUTONOMOUS);
    }

    #[test]
    fn pursuit_steers_toward_the_target() {
        // Straight ahead: no steering.
        assert_eq!(pursuit_tire_angle(10.0, 0.0, 2.9), 0.0);
        // Target to the right: positive (CARLA's right), to the left negative, symmetric.
        let r = pursuit_tire_angle(10.0, 1.0, 2.9);
        assert!(r > 0.0);
        assert!((pursuit_tire_angle(10.0, -1.0, 2.9) + r).abs() < 1e-12);
        // Curvature 2y/l^2 = 2/101; tire angle atan(2.9 x that).
        assert!((r - (2.9_f64 * 2.0 / 101.0).atan()).abs() < 1e-12);
        // Degenerate target: no steering rather than NaN.
        assert_eq!(pursuit_tire_angle(0.0, 0.0, 2.9), 0.0);
    }

    #[test]
    fn lookahead_and_speed_hold() {
        assert_eq!(manual_lookahead_m(0.0), MANUAL_LOOKAHEAD_MIN_M);
        assert_eq!(manual_lookahead_m(3.0), MANUAL_LOOKAHEAD_MIN_M);
        assert_eq!(manual_lookahead_m(10.0), 10.0);
        assert_eq!(hold_speed_accel(7.0, 7.0), 0.0);
        assert!((hold_speed_accel(7.0, 6.5) - 0.4).abs() < 1e-12);
        assert_eq!(hold_speed_accel(7.0, 0.0), MANUAL_MAX_ACCEL);
        assert_eq!(hold_speed_accel(0.0, 10.0), -MANUAL_MAX_DECEL);
    }

    #[test]
    fn heading_difference_wraps() {
        assert_eq!(heading_diff_deg(10.0, 350.0), 20.0);
        assert_eq!(heading_diff_deg(350.0, 10.0), -20.0);
        assert_eq!(heading_diff_deg(-179.0, 179.0), 2.0);
        assert_eq!(heading_diff_deg(90.0, 90.0), 0.0);
    }

    /// A Town01 T-junction in CARLA's frame (the island demo's, east of x 101.4 on the
    /// westbound lane y 130.3): the approach, then the left turn (radius 13 m, ends heading
    /// +y on the southbound lane x 88.4), the right turn (radius 9 m, ends heading -y on
    /// the northbound lane x 92.4), and the crossing road's two lanes through the junction.
    /// Points every 0.25 m.
    mod town01_t {
        use super::super::PathPoint;

        pub const STEP: f64 = 0.25;

        fn line(x0: f64, y0: f64, yaw_deg: f32, len: f64) -> Vec<PathPoint> {
            let (s, c) = (yaw_deg as f64).to_radians().sin_cos();
            (0..=(len / STEP) as usize)
                .map(|i| {
                    let d = i as f64 * STEP;
                    PathPoint {
                        x: x0 + d * c,
                        y: y0 + d * s,
                        yaw_deg,
                    }
                })
                .collect()
        }

        /// A quarter circle from heading 180 (towards -x) at (101.4, 130.3), turning to
        /// `+y` (`left`, CARLA's yaw decreasing to 90) or to `-y` (right, yaw to 270).
        fn quarter(r: f64, left: bool) -> Vec<PathPoint> {
            let sign = if left { 1.0 } else { -1.0 };
            let (cx, cy) = (101.4, 130.3 + sign * r);
            let n = (std::f64::consts::FRAC_PI_2 * r / STEP) as usize;
            (0..=n)
                .map(|i| {
                    let th = std::f64::consts::FRAC_PI_2 * i as f64 / n as f64;
                    PathPoint {
                        x: cx - r * th.sin(),
                        y: cy - sign * r * th.cos(),
                        yaw_deg: (180.0 - sign * th.to_degrees()) as f32,
                    }
                })
                .collect()
        }

        pub fn approach() -> Vec<PathPoint> {
            line(140.0, 130.3, 180.0, 38.6)
        }
        pub fn left_turn() -> Vec<PathPoint> {
            let mut p = quarter(13.0, true);
            p.extend(line(88.4, 143.3, 90.0, 40.0).into_iter().skip(1));
            p
        }
        pub fn right_turn() -> Vec<PathPoint> {
            let mut p = quarter(9.0, false);
            p.extend(line(92.4, 121.3, -90.0, 40.0).into_iter().skip(1));
            p
        }
        /// The crossing road inside the junction: southbound x 88.4, northbound x 92.4.
        pub fn crossing() -> [Vec<PathPoint>; 2] {
            [
                line(88.4, 120.6, 90.0, 22.7),
                line(92.4, 143.3, -90.0, 22.7),
            ]
        }
    }

    /// A kinematic bicycle on its rear axle, CARLA's frame: `steer` returns the tire angle
    /// (positive = right, i.e. yaw increasing) for the pose; returns the track.
    fn drive(
        mut x: f64,
        mut y: f64,
        mut yaw: f64,
        v: f64,
        frames: usize,
        mut steer: impl FnMut(f64, f64, f64) -> f64,
    ) -> Vec<(f64, f64, f64)> {
        let dt = 0.05;
        let mut track = Vec::with_capacity(frames);
        for _ in 0..frames {
            let delta = steer(x, y, yaw).clamp(-0.6, 0.6);
            let (s, c) = yaw.to_radians().sin_cos();
            x += v * c * dt;
            y += v * s * dt;
            yaw += (v / MANUAL_WHEELBASE_M * delta.tan() * dt).to_degrees();
            track.push((x, y, yaw));
        }
        track
    }

    fn distance_to(path: &[PathPoint], x: f64, y: f64) -> f64 {
        path.iter()
            .map(|p| (p.x - x).hypot(p.y - y))
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn body_offset_is_ahead_and_right() {
        let close =
            |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9;
        assert!(close(body_offset(10.0, 0.0, 0.0), (10.0, 0.0)));
        // CARLA's frame is left-handed: facing +x, +y is to the right.
        assert!(close(body_offset(0.0, 2.0, 0.0), (0.0, 2.0)));
        // Facing +y (yaw 90): +y is ahead, -x is to the right.
        assert!(close(body_offset(0.0, 5.0, 90.0), (5.0, 0.0)));
        assert!(close(body_offset(-3.0, 0.0, 90.0), (0.0, 3.0)));
    }

    #[test]
    fn straightest_takes_straight_on_or_the_gentler_turn() {
        // Straight on beats either turn.
        assert_eq!(straightest(&[175.0, 180.0, -175.0], 180.0), Some(1));
        // A T-junction, 1 m in: the 13 m left turn has turned 4.4 deg, the 9 m right 6.4.
        assert_eq!(straightest(&[180.0 + 6.4, 180.0 - 4.4], 180.0), Some(1));
        // Across the +-180 seam.
        assert_eq!(straightest(&[170.0, -178.0], 179.0), Some(1));
        // A dead end.
        assert_eq!(straightest(&[], 0.0), None);
    }

    #[test]
    fn the_path_drops_what_was_passed_but_keeps_its_end() {
        let mut path: std::collections::VecDeque<_> = (0..=10)
            .map(|i| PathPoint {
                x: i as f64,
                y: 0.0,
                yaw_deg: 0.0,
            })
            .collect();
        trim_passed(&mut path, 3.5, 0.2, 0.0);
        assert_eq!(path.front().unwrap().x, 4.0);
        // The look-ahead target: the first point 4 m away; past the end, the end.
        assert_eq!(pursuit_target(&path, 3.5, 0.0, 4.0).unwrap().x, 8.0);
        assert_eq!(pursuit_target(&path, 3.5, 0.0, 40.0).unwrap().x, 10.0);
        trim_passed(&mut path, 30.0, 0.0, 0.0);
        assert_eq!(path.len(), 1);
        assert_eq!(path[0].x, 10.0);
    }

    #[test]
    fn the_speed_drops_for_a_curve_and_the_road_end() {
        let straight: std::collections::VecDeque<_> = town01_t::approach().into_iter().collect();
        assert_eq!(
            path_speed_limit(&straight, 140.0, 130.3, false, 0.0),
            f64::INFINITY
        );
        // In the 9 m turn: sqrt(1.5 x 9) = 3.67 m/s.
        let right: std::collections::VecDeque<_> = town01_t::right_turn().into_iter().collect();
        let v = path_speed_limit(&right, 101.4, 130.3, false, 0.0);
        assert!((v - (1.5_f64 * 9.0).sqrt()).abs() < 0.1, "{v}");
        // 15 m before it at 5 m/s: twice the hold's 5 / 0.8 m lag off, so the curve is
        // planned from 2.5 m: sqrt(13.5 + 2 x 1.5 x 2.5) = 4.58 m/s.
        let mut lane = town01_t::approach();
        lane.extend(town01_t::right_turn().into_iter().skip(1));
        let mut ahead: std::collections::VecDeque<_> = lane.into_iter().collect();
        trim_passed(&mut ahead, 116.4, 130.3, 180.0);
        let v = path_speed_limit(&ahead, 116.4, 130.3, false, 5.0);
        assert!((v - (13.5_f64 + 3.0 * 2.5).sqrt()).abs() < 0.15, "{v}");
        // A lane that ends 38.6 m ahead: a stop 3 m short of it at 1.5 m/s^2.
        let v = path_speed_limit(&straight, 140.0, 130.3, true, 0.0);
        assert!((v - (2.0 * 1.5 * 35.6_f64).sqrt()).abs() < 0.1, "{v}");
        // At the margin, zero.
        let mut end = straight.clone();
        trim_passed(&mut end, 103.0, 130.3, 180.0);
        assert_eq!(path_speed_limit(&end, 103.0, 130.3, true, 0.0), 0.0);
    }

    /// The bug the committed path fixes, reproduced on the T-junction's geometry: the car
    /// projected each frame onto the nearest lane (`Map::waypoint_at`), its target the
    /// look-ahead point along that lane (onto the successor straightest to the car's yaw
    /// at a lane's end). In the left turn the crossing road's northbound lane is as near as
    /// the turn; the target jumps to it, the car steers away from the turn and runs wide
    /// across the southbound lane.
    #[test]
    fn projecting_every_frame_runs_wide_of_the_left_turn() {
        let approach = town01_t::approach();
        let left = town01_t::left_turn();
        let right = town01_t::right_turn();
        let [south, north] = town01_t::crossing();
        let lanes = [&approach, &left, &right, &south, &north];
        // `successors[i]`: the lanes lane i runs into (the approach into either turn).
        let successors: [&[usize]; 5] = [&[1, 2], &[], &[], &[], &[]];
        let v = 3.23;
        let old_lookahead = 6.0;
        let track = drive(130.0, 130.3, 180.0, v, 300, |x, y, yaw| {
            // The actor's origin, 1.4 m ahead of the rear axle (a model3's).
            let (s, c) = yaw.to_radians().sin_cos();
            let (ax, ay) = (x + 1.4 * c, y + 1.4 * s);
            let (lane, idx) = lanes
                .iter()
                .enumerate()
                .flat_map(|(l, pts)| pts.iter().enumerate().map(move |(i, p)| (l, i, p)))
                .min_by(|a, b| {
                    let da = (a.2.x - ax).hypot(a.2.y - ay);
                    let db = (b.2.x - ax).hypot(b.2.y - ay);
                    da.total_cmp(&db)
                })
                .map(|(l, i, _)| (l, i))
                .unwrap();
            let k = (old_lookahead / town01_t::STEP) as usize;
            let target = if idx + k < lanes[lane].len() {
                lanes[lane][idx + k]
            } else if successors[lane].is_empty() {
                *lanes[lane].last().unwrap()
            } else {
                let over = idx + k - lanes[lane].len();
                let yaws: Vec<f32> = successors[lane]
                    .iter()
                    .map(|&n| lanes[n][over.min(lanes[n].len() - 1)].yaw_deg)
                    .collect();
                let n = successors[lane][straightest(&yaws, yaw as f32).unwrap()];
                lanes[n][over.min(lanes[n].len() - 1)]
            };
            let (ahead, right) = body_offset(target.x - ax, target.y - ay, yaw);
            pursuit_tire_angle(ahead + 1.4, right, MANUAL_WHEELBASE_M)
        });
        let worst = track
            .iter()
            .map(|&(x, y, _)| distance_to(&left, x, y))
            .fold(0.0, f64::max);
        assert!(
            worst > 2.0,
            "the old driver held the turn within {worst:.2} m"
        );
    }

    /// The committed path through the same junction: the gentler (left) turn, held within
    /// 1 m of its lane centre, and out of the junction heading down the southbound lane.
    #[test]
    fn the_committed_path_takes_the_left_turn() {
        let mut lane = town01_t::approach();
        lane.extend(town01_t::left_turn().into_iter().skip(1));
        let mut path: std::collections::VecDeque<_> = lane.iter().copied().collect();
        let hold = 3.23;
        let mut slowest = f64::INFINITY;
        let track = drive(130.0, 130.3, 180.0, hold, 400, |x, y, yaw| {
            let (tire, v) = manual_step(&mut path, false, x, y, yaw, hold, hold);
            slowest = slowest.min(v);
            tire
        });
        let worst = track
            .iter()
            .map(|&(x, y, _)| distance_to(&lane, x, y))
            .fold(0.0, f64::max);
        assert!(worst < 1.0, "{worst:.2} m off the lane");
        let &(x, y, yaw) = track.last().unwrap();
        assert!(
            (x - 88.4).abs() < 0.3 && y > 150.0,
            "ended at ({x:.1}, {y:.1})"
        );
        assert!(
            (heading_diff_deg(yaw as f32, 90.0)).abs() < 3.0,
            "heading {yaw:.1}"
        );
        // 3.23 m/s is under the 13 m turn's 4.4 m/s: the hold is not lowered.
        assert_eq!(slowest, hold);
    }

    /// The tighter right turn, entered at 7 m/s: the path's curve speed brings the car
    /// down to sqrt(1.5 x 9) = 3.7 m/s and it holds the turn.
    #[test]
    fn the_committed_path_slows_for_a_tight_turn() {
        let mut lane = town01_t::approach();
        lane.extend(town01_t::right_turn().into_iter().skip(1));
        let mut path: std::collections::VecDeque<_> = lane.iter().copied().collect();
        let hold = 7.0;
        let (mut x, mut y, mut yaw, mut v) = (140.0, 130.3, 180.0_f64, hold);
        let dt = 0.05;
        let mut worst = 0.0_f64;
        for _ in 0..300 {
            let (tire, target) = manual_step(&mut path, false, x, y, yaw, v, hold);
            v = (v + hold_speed_accel(target, v) * dt).max(0.0);
            let (s, c) = yaw.to_radians().sin_cos();
            x += v * c * dt;
            y += v * s * dt;
            yaw += (v / MANUAL_WHEELBASE_M * tire.clamp(-0.6, 0.6).tan() * dt).to_degrees();
            worst = worst.max(distance_to(&lane, x, y));
            if x < 101.4 && y > 121.5 {
                assert!(v < 4.0, "{v:.2} m/s at x {x:.1} in the turn");
            }
        }
        assert!(worst < 1.0, "{worst:.2} m off the lane");
        assert!(
            (x - 92.4).abs() < 0.3 && y < 110.0,
            "ended at ({x:.1}, {y:.1})"
        );
    }

    /// Where the lane ends (no successor), the car stops short of it.
    #[test]
    fn the_scripted_driver_stops_where_the_lane_ends() {
        let lane = town01_t::approach();
        let mut path: std::collections::VecDeque<_> = lane.iter().copied().collect();
        let (mut x, mut v) = (140.0, 3.23);
        for _ in 0..1200 {
            let (_, target) = manual_step(&mut path, true, x, 130.3, 180.0, v, 3.23);
            v = (v + hold_speed_accel(target, v) * 0.05).max(0.0);
            x -= v * 0.05;
        }
        assert!(v < HANDBRAKE_ENGAGE_SPEED_MPS, "{v:.2} m/s");
        assert!(x > 101.4, "rolled past the end to x {x:.1}");
    }

    #[test]
    fn a_fresh_bridge_reports_drive_and_no_lights() {
        let state = AppliedState::default();
        assert_eq!(state.gear, GearReport::DRIVE);
        assert!(!state.is_reverse());
        assert_eq!(state.light_state(), VehicleLightState::NONE);
    }

    /// Regression guard for issue 004: reverse must come from the gear, and the reverse
    /// lamp with it.
    #[test]
    fn reverse_gear_drives_the_reverse_lamp() {
        let state = AppliedState {
            gear: GearReport::REVERSE,
            ..Default::default()
        };
        assert!(state.is_reverse());
        assert!(state.light_state().contains(VehicleLightState::REVERSE));
    }

    /// Regression guard for issue 005.
    #[test]
    fn indicators_map_to_the_matching_blinker() {
        let left = AppliedState {
            turn_indicators: TurnIndicatorsReport::ENABLE_LEFT,
            ..Default::default()
        };
        assert!(left.light_state().contains(VehicleLightState::LEFT_BLINKER));
        assert!(!left
            .light_state()
            .contains(VehicleLightState::RIGHT_BLINKER));

        let right = AppliedState {
            turn_indicators: TurnIndicatorsReport::ENABLE_RIGHT,
            ..Default::default()
        };
        assert!(right
            .light_state()
            .contains(VehicleLightState::RIGHT_BLINKER));
        assert!(!right
            .light_state()
            .contains(VehicleLightState::LEFT_BLINKER));
    }

    #[test]
    fn hazards_light_both_blinkers_and_outrank_an_indicator() {
        let state = AppliedState {
            turn_indicators: TurnIndicatorsReport::ENABLE_LEFT,
            hazard_lights: HazardLightsReport::ENABLE,
            ..Default::default()
        };
        let lights = state.light_state();
        assert!(lights.contains(VehicleLightState::LEFT_BLINKER));
        assert!(lights.contains(VehicleLightState::RIGHT_BLINKER));
    }

    #[test]
    fn braking_lights_the_brake_lamp() {
        let state = AppliedState {
            braking: true,
            ..Default::default()
        };
        assert!(state.light_state().contains(VehicleLightState::BRAKE));
    }

    /// The Tesla Model 3 as CARLA 0.9.16 reports it.
    fn tesla() -> SteerGeometry {
        SteerGeometry {
            max_steer_angle: 70.0_f32.to_radians(),
            track_over_wheelbase: 0.5548,
            steering_curve: TESLA_STEERING_CURVE.to_vec(),
        }
    }

    /// `vehicle.tesla.model3`'s steering_curve on 0.9.16, (km/h, factor). Roadmap 014.
    const TESLA_STEERING_CURVE: [(f32, f32); 4] =
        [(0.0, 1.0), (20.0, 0.9), (60.0, 0.8), (120.0, 0.7)];

    /// Interpolation against the measured curve, including between points (10, 40) and
    /// beyond the last (200), where CARLA holds the end value.
    #[test]
    fn steering_curve_factor_matches_the_measured_curve() {
        let cases = [
            (0.0, 1.0),
            (10.0, 0.95),
            (20.0, 0.9),
            (40.0, 0.85),
            (60.0, 0.8),
            (120.0, 0.7),
            (200.0, 0.7),
        ];
        for (kmh, expected) in cases {
            let got = steering_curve_factor(&TESLA_STEERING_CURVE, kmh);
            assert!(
                (got - expected).abs() < 1e-5,
                "{kmh} km/h: factor {got}, expected {expected}"
            );
        }
        // Below the first point holds the first value.
        assert_eq!(steering_curve_factor(&TESLA_STEERING_CURVE, -5.0), 1.0);
    }

    #[test]
    fn steering_curve_factor_sorts_and_tolerates_degenerate_curves() {
        let shuffled = [(60.0, 0.8), (0.0, 1.0), (120.0, 0.7), (20.0, 0.9)];
        assert!((steering_curve_factor(&shuffled, 40.0) - 0.85).abs() < 1e-5);
        assert_eq!(steering_curve_factor(&[], 40.0), 1.0);
        assert_eq!(steering_curve_factor(&FLAT_STEERING_CURVE, 80.0), 1.0);
    }

    /// Reversing is reduced like driving forward: the curve is indexed by |speed|.
    #[test]
    fn speed_factor_uses_the_speed_magnitude_in_kmh() {
        let g = tesla();
        // 40 km/h = 11.11 m/s.
        let fwd = steer_speed_factor(&g, true, 40.0 / 3.6);
        let rev = steer_speed_factor(&g, true, -40.0 / 3.6);
        assert!((fwd - 0.85).abs() < 1e-4);
        assert_eq!(fwd, rev);
    }

    /// The command is pre-distorted by 1/factor, so CARLA's own multiplication lands the
    /// wheels on the requested angle; past full lock it saturates and says so.
    #[test]
    fn compensation_divides_and_clamps() {
        let g = tesla();
        let requested = 0.30_f32;
        let base = steer_command_for(requested, &g);
        let factor = steer_speed_factor(&g, true, 40.0 / 3.6);
        let (cmd, clamped) = compensate_steer(base, factor);
        assert!(!clamped);
        assert!((cmd - base / 0.85).abs() < 1e-4);
        // What CARLA delivers: the curve scales the steer input, and Ackermann is applied
        // to the result -- so dividing the command by the factor is exact, not approximate.
        let delivered = effective_tire_angle(cmd * factor, &g);
        assert!(
            (delivered - requested).abs() < 1e-3,
            "delivered {delivered:.4} for {requested:.4}"
        );

        assert_eq!(compensate_steer(0.9, 0.8), (1.0, true));
        assert_eq!(compensate_steer(-0.9, 0.8), (-1.0, true));
        // A factor that is not a positive number leaves the command alone.
        assert_eq!(compensate_steer(0.4, 0.0), (0.4, false));
        assert_eq!(compensate_steer(0.4, f32::NAN), (0.4, false));
    }

    /// Switched off, the factor is 1.0 at every speed and the command is untouched.
    #[test]
    fn disabled_compensation_is_the_identity() {
        let g = tesla();
        for kmh in [0.0_f32, 20.0, 40.0, 120.0] {
            let factor = steer_speed_factor(&g, false, kmh / 3.6);
            assert_eq!(factor, 1.0);
            for steer in [-1.0_f32, -0.3, 0.0, 0.45, 1.0] {
                assert_eq!(compensate_steer(steer, factor), (steer, false));
            }
        }
    }

    /// At standstill compensation is a no-op, so the at-rest measurements still hold.
    #[test]
    fn compensation_is_a_noop_at_standstill() {
        assert_eq!(steer_speed_factor(&tesla(), true, 0.0), 1.0);
    }

    /// Wheel angles measured off a live server by `scripts/probe_steer_curve.py`, at rest.
    ///
    /// The model has to reproduce the *mean* of the two front wheels, which is the angle
    /// the vehicle actually turns at -- not the wheel limit the command used to be scaled
    /// against.
    #[test]
    fn effective_angle_matches_measured_wheels() {
        // (steer command, measured mean of FL and FR, degrees)
        let measured = [
            (0.10, 6.78),
            (0.20, 13.18),
            (0.25, 16.26),
            (0.30, 19.28),
            (0.40, 25.16),
            (0.50, 30.88),
            (0.60, 36.49),
            (0.70, 42.04),
            (0.80, 47.56),
            (0.90, 53.11),
            (1.00, 58.71),
        ];
        for (cmd, expected_deg) in measured {
            let got = effective_tire_angle(cmd, &tesla()).to_degrees();
            assert!(
                (got - expected_deg).abs() < 0.15,
                "cmd {cmd}: model {got:.2} deg, measured {expected_deg:.2} deg"
            );
        }
    }

    #[test]
    fn steer_command_inverts_the_model() {
        for cmd in [0.05_f32, 0.2, 0.5, 0.8, 1.0] {
            let angle = effective_tire_angle(cmd, &tesla());
            let back = steer_command_for(angle, &tesla());
            assert!(
                (back - cmd).abs() < 1e-3,
                "cmd {cmd} round tripped to {back}"
            );
        }
    }

    /// The bug this fixes: dividing by the wheel limit under-delivers, and by how much.
    #[test]
    fn dividing_by_the_wheel_limit_under_delivers() {
        let g = tesla();
        // The top of Autoware's 0.70 rad planning range.
        let requested = 0.70_f32;
        let old_cmd = requested / g.max_steer_angle;
        let old_delivered = effective_tire_angle(old_cmd, &g);
        assert!(
            old_delivered < requested * 0.92,
            "expected the old mapping to under-deliver, got {old_delivered:.4} for \
             {requested:.4}"
        );
        // The fix delivers what was asked for.
        let delivered = effective_tire_angle(steer_command_for(requested, &g), &g);
        assert!((delivered - requested).abs() < 1e-3);
    }

    #[test]
    fn steering_is_signed_and_saturates() {
        let g = tesla();
        assert_eq!(steer_command_for(0.0, &g), 0.0);
        assert!(steer_command_for(-0.3, &g) < 0.0);
        assert_eq!(steer_command_for(2.0, &g), 1.0);
        assert_eq!(steer_command_for(-2.0, &g), -1.0);
    }

    /// Without geometry the model must reduce to exactly what it replaced.
    #[test]
    fn zero_ackermann_term_is_the_old_linear_mapping() {
        let g = SteerGeometry {
            max_steer_angle: 1.22,
            track_over_wheelbase: 0.0,
            ..Default::default()
        };
        assert!((steer_command_for(0.61, &g) - 0.5).abs() < 1e-4);
    }

    #[test]
    fn a_unit_multiplier_leaves_the_command_alone() {
        assert_eq!(sane_steering_multiplier(1.0), 1.0);
        assert_eq!(sane_steering_multiplier(0.85), 0.85);
        assert_eq!(sane_steering_multiplier(1.3), 1.3);
    }

    /// Zero cannot steer and a negative value steers backwards; both are config mistakes
    /// that would present as a control fault far from the config file.
    #[test]
    fn a_useless_multiplier_falls_back_to_one() {
        assert_eq!(sane_steering_multiplier(0.0), 1.0);
        assert_eq!(sane_steering_multiplier(-1.0), 1.0);
        assert_eq!(sane_steering_multiplier(f32::NAN), 1.0);
        assert_eq!(sane_steering_multiplier(f32::INFINITY), 1.0);
    }

    /// The trim scales the command and the clamp still holds at the rails.
    #[test]
    fn the_multiplier_scales_and_still_saturates() {
        let g = tesla();
        let base = steer_command_for(0.30, &g);
        assert!((base * 0.5).abs() < base.abs());
        assert_eq!((base * 100.0_f32).clamp(-1.0, 1.0), 1.0);
        assert_eq!((-base * 100.0_f32).clamp(-1.0, 1.0), -1.0);
    }
}

#[cfg(test)]
mod stall_watch_tests {
    use super::*;

    /// A fixed origin plus offsets, so the tests do not wait out real seconds.
    fn at(origin: Instant, secs: u64) -> Instant {
        origin + Duration::from_secs(secs)
    }

    #[test]
    fn a_moving_vehicle_says_nothing() {
        let t0 = Instant::now();
        let mut w = StallWatch::default();
        for s in 0..60 {
            assert_eq!(w.observe(at(t0, s), false, true), None);
        }
    }

    #[test]
    fn a_standing_start_is_not_a_stall() {
        let t0 = Instant::now();
        let mut w = StallWatch::default();
        // Stuck, but for less than STALL_AFTER: every vehicle is briefly here when it
        // pulls away, and reporting that would make the warning worthless.
        for s in 0..STALL_AFTER.as_secs() {
            assert_eq!(w.observe(at(t0, s), true, false), None);
        }
        assert_eq!(
            w.observe(at(t0, 1), false, true),
            None,
            "recovered before reporting"
        );
    }

    #[test]
    fn a_real_stall_reports_once_then_repeats_on_the_interval() {
        let t0 = Instant::now();
        let mut w = StallWatch::default();
        assert_eq!(w.observe(t0, true, false), None);
        let first = w.observe(at(t0, STALL_AFTER.as_secs()), true, false);
        assert!(matches!(first, Some(StallEvent::Stuck { .. })), "{first:?}");

        // Silent until the interval has passed, however many commands arrive.
        for s in STALL_AFTER.as_secs() + 1..STALL_AFTER.as_secs() + STALL_WARN_INTERVAL.as_secs() {
            assert_eq!(w.observe(at(t0, s), true, false), None, "at {s}s");
        }
        let again = w.observe(
            at(t0, STALL_AFTER.as_secs() + STALL_WARN_INTERVAL.as_secs()),
            true,
            false,
        );
        assert!(matches!(again, Some(StallEvent::Stuck { .. })), "{again:?}");
    }

    #[test]
    fn recovery_is_reported_only_after_a_stall_was() {
        let t0 = Instant::now();
        let mut w = StallWatch::default();
        w.observe(t0, true, false);
        w.observe(at(t0, STALL_AFTER.as_secs()), true, false);
        let recovered = w.observe(at(t0, STALL_AFTER.as_secs() + 3), false, true);
        match recovered {
            Some(StallEvent::Recovered { seconds }) => {
                assert!(
                    (seconds - (STALL_AFTER.as_secs_f64() + 3.0)).abs() < 0.5,
                    "{seconds}"
                )
            }
            other => panic!("expected recovery, got {other:?}"),
        }
        // And the watcher is clean again: the next quiet command says nothing.
        assert_eq!(
            w.observe(at(t0, STALL_AFTER.as_secs() + 4), false, true),
            None
        );
    }

    #[test]
    fn the_command_giving_up_is_not_recovery() {
        let t0 = Instant::now();
        let mut w = StallWatch::default();
        w.observe(t0, true, false);
        assert!(matches!(
            w.observe(at(t0, STALL_AFTER.as_secs()), true, false),
            Some(StallEvent::Stuck { .. })
        ));
        // The stuck condition ends because nothing asks for motion any more, while the
        // vehicle is still exactly where it was. Announcing recovery here would be a lie
        // -- it is what the bridge did when this was first injected for real.
        assert_eq!(
            w.observe(at(t0, STALL_AFTER.as_secs() + 1), false, false),
            None
        );
    }

    #[test]
    fn the_clock_restarts_when_the_vehicle_moves_between_stalls() {
        let t0 = Instant::now();
        let mut w = StallWatch::default();
        for s in 0..STALL_AFTER.as_secs() {
            w.observe(at(t0, s), true, false);
        }
        // One moving command resets the run, so the next stall has to earn its own
        // STALL_AFTER rather than inheriting the previous one's.
        assert_eq!(w.observe(at(t0, STALL_AFTER.as_secs()), false, true), None);
        assert_eq!(
            w.observe(at(t0, STALL_AFTER.as_secs() + 1), true, false),
            None
        );
    }
}
