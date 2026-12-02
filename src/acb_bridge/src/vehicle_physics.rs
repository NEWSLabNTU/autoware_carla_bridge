//! The vehicle spec's physics on the hero (roadmap 051 K3): sim_vehicle_spec's
//! `carla_physics.yaml` on CARLA 0.9.16's PhysX vehicle or, built for CARLA 1.0 (`carla-10`,
//! roadmap 083), `carla_physics_1.0.yaml` on its Chaos vehicle ([`Physics`]). On 1.0 a spawn
//! resets no other car's physics and an apply stops the car, so [`apply`] sets the motion
//! back and spawns no decoy. One writer per mode:
//!
//! - `apply` (acb's own launches, no scenario bridge): acb_bridge puts the file's physics on
//!   the hero when it attaches, so a hero spawned by any client -- demo_scenario.py, CARLA's
//!   own scripts, a hand-made scene -- becomes the spec's car;
//! - `verify` (under a scenario: the CARLA world server applied it after the spawn):
//!   acb_bridge reads the physics back and refuses a car that does not run it.
//!
//! Both refuse a hero whose blueprint is not the file's, naming both. With `carla_physics`
//! none under `verify`, [`crate::physics_none`] refuses a hero the world server put on the
//! vehicle spec's physics anyway: the bridge would drive it with the blueprint's pedal maps
//! (scensim issue 247).
//!
//! And both keep at it while the hero drives ([`Keeper`]): CARLA 0.9.16 puts a blueprint's
//! own tire friction (3.5 for the Model 3) back on live vehicles of that blueprint whenever
//! another vehicle of it spawns, by any client (measured 2026-11-15: the car whose physics
//! was applied last loses it; the rest of the physics stays, and a sensor, a walker or
//! another blueprint resets nothing). After
//! each spawn the frames show, the hero is read back for up to [`GRACE_FRAMES`] frames:
//! `apply` puts the file back on every frame it reads it off (measured: back on the next
//! frame); `verify` waits for the world server, which puts it back a tick after it sees the
//! spawn. If it stays off, the run is not on the spec's car: acb ends it, exiting with
//! [`PHYSICS_DRIFT_EXIT`], and its launch ends the Autoware stack with it. A supervisor that
//! respawns the stack (scensim's `just run` respawns the ego unconditionally) brings acb back; it
//! attaches again only while [`DriftLedger`] counts fewer than [`MAX_DRIFT_EXITS`] such exits
//! on the same hero in the same episode, and after that refuses the hero without exiting, so
//! a drift nothing fixes cannot respawn the stack forever.
//!
//! An apply rebuilds the hero's PhysX vehicle at rest and leaves the hero sharing the
//! blueprint's tire config, the object the next spawn of the blueprint resets (measured
//! 2026-11-16: a hero at 11 m/s stood still the tick after a re-apply). So [`apply`] keeps
//! the hero's motion and hands the tire config to a decoy (as scensim_carla_world's
//! `vehicle_physics::apply_kept` does): with that, a spawn no longer reaches the hero.

use carla::client::Vehicle;
#[cfg(not(feature = "carla-10"))]
use carla::{
    client::{ActorBase, World},
    geom::{Location, Rotation, Transform, Vector2D, Vector3D},
    rpc::{GearPhysicsControl, VehiclePhysicsControl},
};
#[cfg(feature = "carla-10")]
use carla::{
    client::{ActorBase, World},
    geom::{Location, Vector2D, Vector3D},
    rpc::VehiclePhysicsControl,
};
#[cfg(feature = "carla-10")]
use carla_physics_spec::chaos::ReadBack as ChaosReadBack;
#[cfg(not(feature = "carla-10"))]
use carla_physics_spec::ReadBack;

#[cfg(feature = "carla-10")]
pub use carla_physics_spec::chaos::ChaosPhysics as Physics;
/// The physics file this build applies: sim_vehicle_spec's `carla_physics.yaml` (0.9.16's
/// PhysX vehicle) or, built for CARLA 1.0, `carla_physics_1.0.yaml` (Chaos; the loader
/// refuses the other release's file).
#[cfg(not(feature = "carla-10"))]
pub use carla_physics_spec::CarlaPhysics as Physics;
#[cfg(not(feature = "carla-10"))]
use carla_physics_spec::CarlaPhysics;

/// The CARLA body this build's physics file is for (sim_vehicle_spec's `bodies`).
#[cfg(not(feature = "carla-10"))]
pub const BODY: &str = "carla-0.9.16";
#[cfg(feature = "carla-10")]
pub const BODY: &str = "carla-1.0";

/// The physics file this build reads for `path`: as given, except that a CARLA 1.0 build
/// given `carla_physics.yaml` takes its sibling `carla_physics_1.0.yaml` (the same car on 1.0's
/// body, sim_vehicle_spec 083), so a launch names one file for either release, as the CARLA
/// world server does.
pub fn file_for_build(path: &std::path::Path) -> std::path::PathBuf {
    #[cfg(feature = "carla-10")]
    if path.file_name().is_some_and(|n| n == "carla_physics.yaml") {
        return path.with_file_name("carla_physics_1.0.yaml");
    }
    path.to_path_buf()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Apply,
    Verify,
}

impl Mode {
    pub fn parse(text: &str) -> Result<Self, String> {
        match text.trim() {
            "apply" => Ok(Self::Apply),
            "verify" => Ok(Self::Verify),
            other => Err(format!("carla_physics_mode {other:?}: apply or verify")),
        }
    }
}

#[cfg(not(feature = "carla-10"))]
/// `control` with the file's physics: what it says, the rest of the blueprint's kept.
pub fn set(control: &mut VehiclePhysicsControl, p: &CarlaPhysics) {
    let v = &p.vehicle;
    control.mass = v.mass as f32;
    control.center_of_mass = Location {
        x: v.center_of_mass[0] as f32,
        y: v.center_of_mass[1] as f32,
        z: v.center_of_mass[2] as f32,
    };
    control.drag_coefficient = v.drag_coefficient as f32;
    control.max_rpm = v.max_rpm as f32;
    control.torque_curve = v
        .torque_curve
        .iter()
        .map(|[rpm, nm]| Vector2D {
            x: *rpm as f32,
            y: *nm as f32,
        })
        .collect();
    control.final_ratio = v.final_ratio as f32;
    control.forward_gears = v
        .forward_gears
        .iter()
        .map(|g| GearPhysicsControl {
            ratio: g.ratio as f32,
            down_ratio: g.down_ratio as f32,
            up_ratio: g.up_ratio as f32,
        })
        .collect();
    control.use_gear_autobox = v.use_gear_autobox;
    control.moi = v.moi as f32;
    control.damping_rate_full_throttle = v.damping_rate_full_throttle as f32;
    control.damping_rate_zero_throttle_clutch_engaged =
        v.damping_rate_zero_throttle_clutch_engaged as f32;
    control.damping_rate_zero_throttle_clutch_disengaged =
        v.damping_rate_zero_throttle_clutch_disengaged as f32;
    for (wheel, w) in control.wheels.iter_mut().zip(&p.wheels) {
        wheel.tire_friction = w.tire_friction as f32;
        wheel.damping_rate = w.damping_rate as f32;
        wheel.max_steer_angle = w.max_steer_angle_deg as f32;
        wheel.radius = (w.radius_m * 100.0) as f32; // CARLA: cm
        wheel.max_brake_torque = w.max_brake_torque as f32;
        wheel.max_handbrake_torque = w.max_handbrake_torque as f32;
        wheel.lat_stiff_max_load = w.lat_stiff_max_load as f32;
        wheel.lat_stiff_value = w.lat_stiff_value as f32;
        wheel.long_stiff_value = w.long_stiff_value as f32;
    }
}

#[cfg(not(feature = "carla-10"))]
/// What an actor's physics control says, in the file's units.
pub fn read_back(control: &VehiclePhysicsControl) -> ReadBack {
    ReadBack {
        mass: f64::from(control.mass),
        center_of_mass: [
            f64::from(control.center_of_mass.x),
            f64::from(control.center_of_mass.y),
            f64::from(control.center_of_mass.z),
        ],
        drag_coefficient: f64::from(control.drag_coefficient),
        max_rpm: f64::from(control.max_rpm),
        final_ratio: f64::from(control.final_ratio),
        peak_torque: control
            .torque_curve
            .iter()
            .map(|p| f64::from(p.y))
            .fold(0.0, f64::max),
        moi: f64::from(control.moi),
        damping_rate_zero_throttle_clutch_engaged: f64::from(
            control.damping_rate_zero_throttle_clutch_engaged,
        ),
        wheels: control
            .wheels
            .iter()
            .map(|w| {
                [
                    f64::from(w.tire_friction),
                    f64::from(w.radius) / 100.0,
                    f64::from(w.max_brake_torque),
                    f64::from(w.max_steer_angle),
                    f64::from(w.long_stiff_value),
                ]
            })
            .collect(),
    }
}

#[cfg(not(feature = "carla-10"))]
/// The road's factor on the tires a world server set (a wet road scales them all alike):
/// the actor's friction over the file's, 1 when they cannot be compared. A road only takes
/// grip away (the world server's factor is the scenario's scale, at most 1 in every
/// scenario here, times the wetness's): above 1 it is not a road but the blueprint's own
/// tires -- CARLA's reset after a spawn -- so it is not divided out, and the check names the
/// friction.
fn road_factor(p: &CarlaPhysics, actor: &ReadBack) -> f64 {
    match (p.wheels.first(), actor.wheels.first()) {
        (Some(w), Some(a)) if w.tire_friction > 0.0 => {
            let f = a[0] / w.tire_friction;
            if f > 1.0 + 1e-3 {
                1.0
            } else {
                f
            }
        }
        _ => 1.0,
    }
}

/// Why `blueprint` is not the file's car, or None.
pub fn wrong_blueprint(p: &Physics, blueprint: &str) -> Option<String> {
    (blueprint != p.blueprint).then(|| {
        format!(
            "the hero is a {blueprint}, but the vehicle spec's car is a {} \
             (carla_physics {}): refusing it",
            p.blueprint,
            &p.spec_hash[..p.spec_hash.len().min(12)]
        )
    })
}

#[cfg(not(feature = "carla-10"))]
/// Put the spec's physics on the hero (`apply` mode). CARLA applies it at the next tick:
/// [`check`] after one. The hero keeps its motion, and a decoy of its blueprint takes the
/// blueprint's tire config after it ([`apply_kept`]).
pub fn apply(world: &mut World, vehicle: &Vehicle, p: &CarlaPhysics) -> Result<(), String> {
    let mut control = vehicle
        .physics_control()
        .map_err(|e| format!("read the hero's physics: {e}"))?;
    set(&mut control, p);
    apply_kept(world, vehicle, &control)
        .map_err(|e| format!("apply the vehicle spec's physics: {e}"))
}

#[cfg(not(feature = "carla-10"))]
/// Where a decoy spawns: under every town, in no sensor's view; it never sees a tick.
const DECOY_AT: Location = Location {
    x: 0.0,
    y: 0.0,
    z: -500.0,
};

#[cfg(not(feature = "carla-10"))]
/// A decoy's role: scensim_carla_world's entity mark, so an orphan is reaped.
pub const DECOY_ROLE: &str = "scensim_entity:~tire_decoy";

#[cfg(not(feature = "carla-10"))]
/// The tires of the decoy's own control are marked this much lower, so its apply can be
/// seen to have happened (a spawn sets the tire config it takes to the blueprint's).
const DECOY_MARK: f32 = 0.01;

#[cfg(not(feature = "carla-10"))]
/// Read `vehicle` back until it reports these tires: LibCarla sends an apply without
/// waiting for it, and a destroy sent next overtook it. Whether it did, within 0.2 s.
fn wait_for_tires(vehicle: &Vehicle, want: &[f32]) -> bool {
    for _ in 0..100 {
        if let Ok(c) = vehicle.physics_control() {
            if c.wheels.len() == want.len()
                && c.wheels
                    .iter()
                    .zip(want)
                    .all(|(w, f)| (w.tire_friction - f).abs() < 1e-3)
            {
                return true;
            }
        }
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    false
}

#[cfg(not(feature = "carla-10"))]
/// `control` on `vehicle`, which keeps its motion and keeps it alone: a decoy of its
/// blueprint spawns first (a spawn of the blueprint resets the tire config the blueprint
/// shares), `control` goes on the car, the decoy's own control (marked) on the decoy -- the
/// blueprint's tire config is the decoy's from then on -- and once the decoy reads its mark
/// back it is destroyed, before any tick; then the car's velocity is set back (the apply
/// rebuilt its PhysX vehicle at rest).
pub fn apply_kept(
    world: &mut World,
    vehicle: &Vehicle,
    control: &VehiclePhysicsControl,
) -> Result<(), String> {
    let motion = vehicle
        .velocity()
        .and_then(|v| vehicle.angular_velocity().map(|w| (v, w)))
        .ok();
    let blueprint = vehicle.type_id();
    let decoy = match world
        .actor_builder(&blueprint)
        .and_then(|b| b.set_attribute("role_name", DECOY_ROLE))
        .and_then(|b| {
            b.spawn_vehicle(Transform {
                location: DECOY_AT,
                rotation: Rotation::identity(),
            })
        }) {
        Ok(d) => Some(d),
        Err(e) => {
            tracing::warn!(
                "no tire decoy of {blueprint} ({e}): the hero keeps the blueprint's tire \
                 config, and the next {blueprint} to spawn resets its tires"
            );
            None
        }
    };
    vehicle
        .apply_physics_control(control)
        .map_err(|e| e.to_string())?;
    let want: Vec<f32> = control.wheels.iter().map(|w| w.tire_friction).collect();
    if !wait_for_tires(vehicle, &want) {
        tracing::warn!("the hero's physics did not read back within 0.2 s of the apply");
    }
    if let Some(d) = decoy {
        let id = d.id();
        match d.physics_control() {
            Ok(mut own) => {
                for w in own.wheels.iter_mut() {
                    w.tire_friction -= DECOY_MARK;
                }
                let mark: Vec<f32> = own.wheels.iter().map(|w| w.tire_friction).collect();
                match d.apply_physics_control(&own) {
                    Ok(()) if wait_for_tires(&d, &mark) => {}
                    Ok(()) => tracing::warn!(
                        "tire decoy {id}: its apply did not read back within 0.2 s; the hero \
                         may keep the blueprint's tire config"
                    ),
                    Err(e) => tracing::warn!("tire decoy {id}: apply its own physics: {e}"),
                }
            }
            Err(e) => tracing::warn!("tire decoy {id}: read its physics: {e}"),
        }
        if let Err(e) = d.destroy() {
            tracing::warn!("tire decoy {id}: destroy: {e}");
        }
    }
    let n = |v: &Vector3D| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    if let Some((v, w)) = motion.filter(|(v, w)| n(v) > 1e-3 || n(w) > 1e-3) {
        let sent_at = crate::apply_trace::mono_ns();
        vehicle
            .set_target_velocity(&v)
            .and_then(|()| vehicle.set_target_angular_velocity(&w))
            .map_err(|e| format!("set the hero's velocity back: {e}"))?;
        crate::apply_trace::applied(sent_at, None);
    }
    Ok(())
}

#[cfg(not(feature = "carla-10"))]
/// The hero runs the spec's physics; an error says what it runs instead.
pub fn check(vehicle: &Vehicle, p: &CarlaPhysics, mode: Mode) -> Result<(), String> {
    let back = read_back(
        &vehicle
            .physics_control()
            .map_err(|e| format!("read the hero's physics back: {e}"))?,
    );
    let factor = if mode == Mode::Verify {
        road_factor(p, &back)
    } else {
        1.0
    };
    let off = p.differences(&back, factor);
    if !off.is_empty() {
        return Err(format!(
            "the hero does not run the vehicle spec's physics ({}): {}",
            match mode {
                Mode::Apply => "applied, but the read-back differs",
                Mode::Verify => "the world server should have applied it",
            },
            off.join("; ")
        ));
    }
    Ok(())
}

/// The file's physics on a CARLA 1.0 (Chaos) control: SI to Unreal where 1.0 wants it (the
/// wheel radius in centimetres), the torque curve normalised to `max_torque`, the centre of
/// mass absolute in the actor frame, ABS and traction control off (the car's own ECU is not
/// CARLA's). What Chaos keeps from the blueprint's asset (the file's `not_applied`) is left
/// as the control has it.
#[cfg(feature = "carla-10")]
pub fn set(control: &mut VehiclePhysicsControl, p: &Physics) -> Result<(), String> {
    let v = &p.vehicle;
    control.mass = v.mass as f32;
    control.center_of_mass = Location {
        x: v.center_of_mass[0] as f32,
        y: v.center_of_mass[1] as f32,
        z: v.center_of_mass[2] as f32,
    };
    control.drag_coefficient = v.drag_coefficient as f32;
    control.downforce_coefficient = v.downforce_coefficient as f32;
    control.max_torque = v.max_torque as f32;
    control.torque_curve = v
        .torque_curve
        .iter()
        .map(|[x, y]| Vector2D {
            x: *x as f32,
            y: *y as f32,
        })
        .collect();
    control.max_rpm = v.max_rpm as f32;
    control.idle_rpm = v.idle_rpm as f32;
    control.brake_effect = v.brake_effect as f32;
    control.differential_type = v.differential_type()?;
    control.final_ratio = v.final_ratio as f32;
    control.forward_gear_ratios = v.forward_gear_ratios.iter().map(|r| *r as f32).collect();
    control.reverse_gear_ratios = v.reverse_gear_ratios.iter().map(|r| *r as f32).collect();
    control.change_up_rpm = v.change_up_rpm as f32;
    control.change_down_rpm = v.change_down_rpm as f32;
    control.transmission_efficiency = v.transmission_efficiency as f32;
    control.steering_curve = v
        .steering_curve
        .iter()
        .map(|[x, y]| Vector2D {
            x: *x as f32,
            y: *y as f32,
        })
        .collect();
    if control.wheels.len() != p.wheels.len() {
        return Err(format!(
            "the hero has {} wheels, the file {}",
            control.wheels.len(),
            p.wheels.len()
        ));
    }
    for (wheel, w) in control.wheels.iter_mut().zip(&p.wheels) {
        wheel.wheel_radius = (w.radius_m * 100.0) as f32; // CARLA 1.0: cm
        wheel.friction_force_multiplier = w.friction_force_multiplier as f32;
        wheel.max_steer_angle = w.max_steer_angle_deg as f32;
        wheel.max_brake_torque = w.max_brake_torque as f32;
        wheel.max_hand_brake_torque = w.max_handbrake_torque as f32;
        wheel.abs_enabled = false;
        wheel.traction_control_enabled = false;
    }
    Ok(())
}

#[cfg(feature = "carla-10")]
/// What a 1.0 actor's physics control says, in the file's units.
pub fn read_back(control: &VehiclePhysicsControl) -> ChaosReadBack {
    ChaosReadBack {
        mass: f64::from(control.mass),
        center_of_mass: [
            f64::from(control.center_of_mass.x),
            f64::from(control.center_of_mass.y),
            f64::from(control.center_of_mass.z),
        ],
        drag_coefficient: f64::from(control.drag_coefficient),
        max_torque: f64::from(control.max_torque),
        max_rpm: f64::from(control.max_rpm),
        final_ratio: f64::from(control.final_ratio),
        transmission_efficiency: f64::from(control.transmission_efficiency),
        differential_type: control.differential_type,
        wheels: control
            .wheels
            .iter()
            .map(|w| {
                [
                    f64::from(w.wheel_radius) / 100.0,
                    f64::from(w.friction_force_multiplier),
                    f64::from(w.max_steer_angle),
                    f64::from(w.max_brake_torque),
                    f64::from(w.max_hand_brake_torque),
                ]
            })
            .collect(),
    }
}

#[cfg(feature = "carla-10")]
/// The road's factor on the tires (as on 0.9.16: a world server scales the friction for a wet
/// road), 1 when it is above 1 or cannot be compared.
fn road_factor(p: &Physics, actor: &ChaosReadBack) -> f64 {
    match (p.wheels.first(), actor.wheels.first()) {
        (Some(w), Some(a)) if w.friction_force_multiplier > 0.0 => {
            let f = a[1] / w.friction_force_multiplier;
            if f > 1.0 + 1e-3 {
                1.0
            } else {
                f
            }
        }
        _ => 1.0,
    }
}

#[cfg(feature = "carla-10")]
/// Put the spec's physics on the hero (`apply` mode). CARLA 1.0 shares no tire config
/// between the vehicles of a blueprint (measured 2026-11-18: a spawn resets nothing on the
/// others), so no decoy; but an apply stops a moving car, so its motion is set back.
pub fn apply(_world: &mut World, vehicle: &Vehicle, p: &Physics) -> Result<(), String> {
    let mut control = vehicle
        .physics_control()
        .map_err(|e| format!("read the hero's physics: {e}"))?;
    set(&mut control, p)?;
    let motion = vehicle
        .velocity()
        .and_then(|v| vehicle.angular_velocity().map(|w| (v, w)))
        .ok();
    vehicle
        .apply_physics_control(&control)
        .map_err(|e| format!("apply the vehicle spec's physics: {e}"))?;
    let n = |v: &Vector3D| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    if let Some((v, w)) = motion.filter(|(v, w)| n(v) > 1e-3 || n(w) > 1e-3) {
        let sent_at = crate::apply_trace::mono_ns();
        vehicle
            .set_target_velocity(&v)
            .and_then(|()| vehicle.set_target_angular_velocity(&w))
            .map_err(|e| format!("set the hero's velocity back: {e}"))?;
        crate::apply_trace::applied(sent_at, None);
    }
    Ok(())
}

#[cfg(feature = "carla-10")]
/// The hero runs the spec's physics; an error says what it runs instead.
pub fn check(vehicle: &Vehicle, p: &Physics, mode: Mode) -> Result<(), String> {
    let back = read_back(
        &vehicle
            .physics_control()
            .map_err(|e| format!("read the hero's physics back: {e}"))?,
    );
    let factor = if mode == Mode::Verify {
        road_factor(p, &back)
    } else {
        1.0
    };
    let off = p.differences(&back, factor);
    if !off.is_empty() {
        return Err(format!(
            "the hero does not run the vehicle spec's physics ({}): {}",
            match mode {
                Mode::Apply => "applied, but the read-back differs",
                Mode::Verify => "the world server should have applied it",
            },
            off.join("; ")
        ));
    }
    Ok(())
}

/// The exit status when the hero lost the spec's physics mid-run and did not get it back
/// within [`GRACE_FRAMES`] (3 is the episode change, `clock::EPISODE_CHANGED_EXIT`).
pub const PHYSICS_DRIFT_EXIT: i32 = 4;

/// Drift exits on one hero of one episode after which a respawned acb refuses that hero
/// (stays up, attaches nothing) instead of running and exiting again.
pub const MAX_DRIFT_EXITS: u32 = 2;

/// The drift exits so far, kept across acb processes in a file per CARLA server: one line,
/// `<episode id> <hero actor id> <count>`. Another episode or another hero starts again at 0.
#[derive(Debug, Clone)]
pub struct DriftLedger {
    path: std::path::PathBuf,
}

impl DriftLedger {
    /// The ledger of the CARLA server at `host:port` (in the system's temp directory).
    pub fn for_server(host: &str, port: u16) -> Self {
        let name = format!("acb-physics-drift-{}-{port}", host.replace(['/', ':'], "_"));
        Self::at(std::env::temp_dir().join(name))
    }

    pub fn at(path: std::path::PathBuf) -> Self {
        Self { path }
    }

    pub fn path(&self) -> &std::path::Path {
        &self.path
    }

    /// Drift exits recorded on this hero in this episode.
    pub fn count(&self, episode: u64, hero: u32) -> u32 {
        let Ok(text) = std::fs::read_to_string(&self.path) else {
            return 0;
        };
        let f: Vec<&str> = text.split_whitespace().collect();
        match f.as_slice() {
            [e, h, n] if e.parse() == Ok(episode) && h.parse() == Ok(hero) => {
                n.parse().unwrap_or(0)
            }
            _ => 0,
        }
    }

    /// One more drift exit on this hero in this episode: the count now.
    pub fn record(&self, episode: u64, hero: u32) -> std::io::Result<u32> {
        let n = self.count(episode, hero) + 1;
        std::fs::write(&self.path, format!("{episode} {hero} {n}\n"))?;
        Ok(n)
    }
}

/// Frames the hero has, after a spawn, to be on the file again before it is called off:
/// `verify` waits for the world server, which re-applies after the tick that showed it the
/// spawn; `apply` re-applies each frame it reads the hero off (CARLA answers a read sent
/// right after an apply with the old control: the apply is asynchronous).
pub const GRACE_FRAMES: u32 = 20;

/// What the hero runs after a frame, as [`Keeper::frame`] found it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Kept {
    /// Nothing spawned, or nothing to look at this frame.
    Quiet,
    /// The hero runs the file.
    Runs,
    /// It had lost the file and has it back (what was off).
    Reapplied(String),
    /// Off, and the grace is not over yet (`apply` re-applied it this frame).
    Waiting,
    /// Off past the grace: why.
    Off(String),
}

/// Keeps the hero on the file after attach: a spawn (a new highest actor id in a frame)
/// starts a look of up to [`GRACE_FRAMES`] frames.
#[derive(Debug)]
pub struct Keeper {
    mode: Mode,
    highest: Option<u32>,
    /// Frames left to see the file back on.
    grace: Option<u32>,
    /// What was off, once it was, so its return is told.
    was_off: Option<String>,
}

impl Keeper {
    pub fn new(mode: Mode) -> Self {
        Self {
            mode,
            highest: None,
            grace: None,
            was_off: None,
        }
    }

    /// One frame whose highest actor id is `highest`. `check` reads the hero back (an error
    /// says what is off); `apply` puts the file on it (`apply` mode only).
    pub fn frame(
        &mut self,
        highest: u32,
        check: impl FnOnce() -> Result<(), String>,
        apply: impl FnOnce() -> Result<(), String>,
    ) -> Kept {
        // The attach checked the hero already: the first frame only starts the watch.
        if self.highest.is_some_and(|h| h != highest) {
            self.grace = Some(GRACE_FRAMES);
        }
        self.highest = Some(highest);
        let Some(left) = self.grace else {
            return Kept::Quiet;
        };
        match check() {
            Ok(()) => {
                self.grace = None;
                match self.was_off.take() {
                    Some(off) => Kept::Reapplied(off),
                    None => Kept::Runs,
                }
            }
            Err(off) if left > 1 => {
                self.grace = Some(left - 1);
                let off = match self.mode {
                    Mode::Apply => match apply() {
                        Ok(()) => off,
                        Err(e) => format!("{off}; re-applying failed: {e}"),
                    },
                    Mode::Verify => off,
                };
                // The first thing found off is what was lost; later reads add nothing.
                self.was_off.get_or_insert(off);
                Kept::Waiting
            }
            Err(off) => {
                self.grace = None;
                self.was_off = None;
                Kept::Off(off)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(not(feature = "carla-10"))]
    const FILE: &str = "carla_physics.yaml";
    #[cfg(feature = "carla-10")]
    const FILE: &str = "carla_physics_1.0.yaml";

    fn shipped() -> Physics {
        Physics::load(format!(
            "{}/../../deps/sim_vehicle_spec/generated/tesla_model3/{FILE}",
            env!("CARGO_MANIFEST_DIR")
        ))
        .unwrap()
    }

    #[cfg(feature = "carla-10")]
    #[test]
    fn the_1_0_file_is_the_carla_1_0_body() {
        let p = shipped();
        assert_eq!(p.carla, "1.0");
        assert_eq!(p.vehicle.final_ratio, 9.084);
        assert!(p.wheels.iter().all(|w| w.radius_m == 0.336));
    }

    #[cfg(feature = "carla-10")]
    #[test]
    fn a_wet_road_is_still_the_spec_car_on_chaos() {
        let p = shipped();
        let mut back = p.as_read_back();
        for w in &mut back.wheels {
            w[1] *= 0.75;
        }
        assert!((road_factor(&p, &back) - 0.75).abs() < 1e-9);
        assert!(p.differences(&back, road_factor(&p, &back)).is_empty());
        // the blueprint's own multiplier, above the file's, is not a road
        for w in &mut back.wheels {
            w[1] = 3.5;
        }
        assert_eq!(road_factor(&p, &back), 1.0);
        assert!(!p.differences(&back, 1.0).is_empty());
    }

    #[test]
    fn a_launch_names_one_file_for_either_release() {
        let p = std::path::Path::new("/s/generated/tesla_model3/carla_physics.yaml");
        let got = file_for_build(p);
        #[cfg(feature = "carla-10")]
        assert_eq!(got, p.with_file_name("carla_physics_1.0.yaml"));
        #[cfg(not(feature = "carla-10"))]
        assert_eq!(got, p);
        let own = std::path::Path::new("/x/my_physics.yaml");
        assert_eq!(file_for_build(own), own);
    }

    #[test]
    fn modes_parse() {
        assert_eq!(Mode::parse("apply"), Ok(Mode::Apply));
        assert_eq!(Mode::parse(" verify"), Ok(Mode::Verify));
        assert!(Mode::parse("check").is_err());
    }

    #[test]
    fn another_blueprint_is_refused_with_both_names() {
        let p = shipped();
        assert_eq!(wrong_blueprint(&p, "vehicle.tesla.model3"), None);
        let why = wrong_blueprint(&p, "vehicle.audi.etron").unwrap();
        assert!(why.contains("vehicle.audi.etron") && why.contains("vehicle.tesla.model3"));
    }

    #[cfg(not(feature = "carla-10"))]
    #[test]
    fn a_wet_road_is_still_the_spec_car() {
        let p = shipped();
        let mut back = p.as_read_back();
        for w in &mut back.wheels {
            w[0] *= 0.75;
        }
        assert!((road_factor(&p, &back) - 0.75).abs() < 1e-9);
        assert!(p.differences(&back, road_factor(&p, &back)).is_empty());
    }

    #[cfg(not(feature = "carla-10"))]
    #[test]
    fn the_blueprints_own_tires_are_not_a_road() {
        let p = shipped();
        let mut back = p.as_read_back();
        for w in &mut back.wheels {
            w[0] = 3.5; // CARLA's reset after another Model 3 spawned
        }
        assert_eq!(road_factor(&p, &back), 1.0);
        let off = p.differences(&back, road_factor(&p, &back));
        assert!(off.iter().any(|d| d.contains("tire_friction")), "{off:?}");
    }

    #[test]
    fn apply_puts_the_file_back_after_a_spawn_only() {
        let mut k = Keeper::new(Mode::Apply);
        let never = || -> Result<(), String> { panic!("no look without a spawn") };
        assert_eq!(
            k.frame(40, never, || Ok(())),
            Kept::Quiet,
            "the attach looked"
        );
        assert_eq!(k.frame(40, never, || Ok(())), Kept::Quiet);
        // A sensor of another client: looked at, fine.
        assert_eq!(
            k.frame(41, || Ok(()), || panic!("nothing to apply")),
            Kept::Runs
        );
        assert_eq!(k.frame(41, never, || panic!()), Kept::Quiet);
        // Another Model 3: off, applied; the next frame reads it back.
        let mut applied = false;
        let kept = k.frame(
            42,
            || Err("tire_friction".into()),
            || {
                applied = true;
                Ok(())
            },
        );
        assert!(applied);
        assert_eq!(kept, Kept::Waiting);
        assert_eq!(
            k.frame(42, || Ok(()), || panic!()),
            Kept::Reapplied("tire_friction".into())
        );
        assert_eq!(k.frame(42, never, || panic!()), Kept::Quiet);
    }

    #[test]
    fn verify_waits_for_the_world_server_then_calls_it_off() {
        let mut k = Keeper::new(Mode::Verify);
        k.frame(40, || panic!("the attach looked"), || panic!());
        assert_eq!(k.frame(41, || Err("f".into()), || panic!()), Kept::Waiting);
        assert_eq!(
            k.frame(41, || Ok(()), || panic!()),
            Kept::Reapplied("f".into())
        );
        assert_eq!(
            k.frame(41, || panic!("done looking"), || panic!()),
            Kept::Quiet
        );
        assert_eq!(
            k.frame(42, || Err("f".into()), || panic!("verify never applies")),
            Kept::Waiting
        );
        for _ in 0..GRACE_FRAMES - 2 {
            assert_eq!(k.frame(42, || Err("f".into()), || panic!()), Kept::Waiting);
        }
        assert_eq!(
            k.frame(42, || Err("f".into()), || panic!()),
            Kept::Off("f".into())
        );
        assert_eq!(k.frame(42, || panic!("done"), || panic!()), Kept::Quiet);
    }

    #[test]
    fn the_ledger_counts_per_hero_and_episode() {
        let path = std::env::temp_dir().join(format!("acb-ledger-test-{}", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let l = DriftLedger::at(path.clone());
        assert_eq!(l.count(7, 40), 0, "no file");
        assert_eq!(l.record(7, 40).unwrap(), 1);
        assert_eq!(l.record(7, 40).unwrap(), 2);
        assert_eq!(
            l.count(7, 40),
            MAX_DRIFT_EXITS,
            "a respawned acb refuses this hero now"
        );
        assert_eq!(
            l.count(7, 41),
            0,
            "another hero (the next scenario's) starts again"
        );
        assert_eq!(l.count(8, 40), 0, "and so does another episode");
        assert_eq!(l.record(8, 40).unwrap(), 1, "and replaces the old line");
        assert_eq!(l.count(7, 40), 0);
        std::fs::write(&path, "garbage").unwrap();
        assert_eq!(l.count(8, 40), 0, "an unreadable ledger counts nothing");
        std::fs::remove_file(&path).unwrap();
    }

    #[cfg(not(feature = "carla-10"))]
    #[test]
    fn a_drift_the_world_server_never_fixes_ends_the_run_naming_the_field() {
        // verify mode, a spawn resets the tires and nobody puts them back: past the grace,
        // Off carries the read-back's words (field, the file's value, the actor's).
        let p = shipped();
        let mut back = p.as_read_back();
        for w in &mut back.wheels {
            w[0] = 3.5;
        }
        let check = || {
            let off = p.differences(&back, road_factor(&p, &back));
            if off.is_empty() {
                Ok(())
            } else {
                Err(off.join("; "))
            }
        };
        let mut k = Keeper::new(Mode::Verify);
        k.frame(40, || panic!("the attach looked"), || panic!());
        let mut last = Kept::Quiet;
        for _ in 0..GRACE_FRAMES {
            last = k.frame(41, check, || panic!("verify never applies"));
        }
        let Kept::Off(why) = last else {
            panic!("{last:?}")
        };
        assert!(
            why.contains("wheels[0].tire_friction: file 1.2, actor 3.5"),
            "{why}"
        );
    }
}
