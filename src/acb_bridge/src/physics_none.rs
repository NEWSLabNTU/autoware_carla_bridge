//! `carla_physics` none in `verify` mode (scensim issue 247, part 2): the launch told acb the
//! hero runs its blueprint's own physics, so acb uses the blueprint's pedal maps. If the CARLA
//! world server applied the vehicle spec's physics anyway, the car answers Autoware's commands
//! with another car's dynamics and overshoots silently (247: 7.05 m/s against 4.17 asked).
//!
//! acb cannot read the blueprint's stock physics without spawning an actor of the blueprint,
//! and in CARLA 0.9.16 that spawn resets the tires of every live vehicle of it, the hero's too:
//! a probe would cause the drift it checks. So it checks the other way round. It finds the
//! spec's physics file for its own car (by vehicle_config's spec_hash, among the
//! `share/sim_vehicle_spec/generated/<car>/` directories of the ament prefixes), for the body
//! this build runs (`carla_physics.yaml` on 0.9.16, `carla_physics_1.0.yaml` on 1.0), and
//! refuses the hero when it runs that physics: the world server applied the spec while acb
//! was told none. A hero that runs neither is left alone (its blueprint's, or a hand-made
//! car's): nothing says it is wrong.

use std::path::{Path, PathBuf};

use carla_physics_spec::{chaos, CarlaPhysics, ReadBack};

/// The CARLA body a physics file is for: 0.9.16's PhysX vehicle or 1.0's Chaos vehicle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Body {
    // each build runs one body; both are kept (and tested) in either
    #[cfg_attr(feature = "carla-10", allow(dead_code))]
    PhysX,
    #[cfg_attr(not(feature = "carla-10"), allow(dead_code))]
    Chaos,
}

impl Body {
    /// The file name of this body's physics in sim_vehicle_spec's generated directory.
    pub fn file_name(self) -> &'static str {
        match self {
            Body::PhysX => "carla_physics.yaml",
            Body::Chaos => "carla_physics_1.0.yaml",
        }
    }
}

/// The body this build runs.
#[cfg(not(feature = "carla-10"))]
pub const BUILD_BODY: Body = Body::PhysX;
#[cfg(feature = "carla-10")]
pub const BUILD_BODY: Body = Body::Chaos;

/// The ament prefixes of the environment (`AMENT_PREFIX_PATH`).
pub fn ament_prefixes() -> Vec<PathBuf> {
    std::env::var_os("AMENT_PREFIX_PATH")
        .map(|v| std::env::split_paths(&v).collect())
        .unwrap_or_default()
}

/// The spec's physics file for `body` whose `spec_hash` is `spec_hash`, under the first prefix
/// that has one (`<prefix>/share/sim_vehicle_spec/generated/<car>/<body's file>`), or None.
pub fn spec_file_for(prefixes: &[PathBuf], spec_hash: &str, body: Body) -> Option<PathBuf> {
    if spec_hash.is_empty() {
        return None;
    }
    for prefix in prefixes {
        let generated = prefix.join("share/sim_vehicle_spec/generated");
        let Ok(entries) = std::fs::read_dir(&generated) else {
            continue;
        };
        let mut cars: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
        cars.sort();
        for car in cars {
            let file = car.join(body.file_name());
            if file_spec_hash(&file).as_deref() == Some(spec_hash) {
                return Some(file);
            }
        }
    }
    None
}

/// A physics file's `spec_hash`, None when it cannot be read.
fn file_spec_hash(file: &Path) -> Option<String> {
    let text = std::fs::read_to_string(file).ok()?;
    let doc: serde_yaml::Value = serde_yaml::from_str(&text).ok()?;
    doc.get("spec_hash")?.as_str().map(str::to_string)
}

/// The road's factor on the tires (the world server scales them all alike for a wet road):
/// the actor's over the file's, at most 1.
fn road_factor(file: Option<f64>, actor: Option<f64>) -> f64 {
    match (file, actor) {
        (Some(f), Some(a)) if f > 0.0 && a / f <= 1.0 + 1e-3 => a / f,
        _ => 1.0,
    }
}

fn refusal(spec_hash: &str, path: &Path, read: &[(&str, f64)]) -> String {
    format!(
        "carla_physics none, but the hero runs the vehicle spec's physics (spec {}, {}): the \
         CARLA world server applied it while this bridge was told the hero runs its blueprint's \
         own, so its pedal maps are the blueprint's and the car answers Autoware's commands with \
         another car's dynamics (scensim issue 247). Read back, expected the blueprint's: {}. \
         Pass carla_physics:={} (or run the world server with vehicle_physics:=none)",
        &spec_hash[..spec_hash.len().min(12)],
        path.display(),
        read.iter()
            .map(|(name, v)| format!("{name} {v:.4} (the spec's)"))
            .collect::<Vec<_>>()
            .join(", "),
        path.display()
    )
}

/// The refusal when the hero runs the 0.9.16 spec physics `p` (read back as `back`) though
/// acb was told `carla_physics` none; None when it does not.
#[cfg_attr(feature = "carla-10", allow(dead_code))]
pub fn refusal_physx(p: &CarlaPhysics, back: &ReadBack, path: &Path) -> Option<String> {
    let factor = road_factor(
        p.wheels.first().map(|w| w.tire_friction),
        back.wheels.first().map(|w| w[0]),
    );
    if !p.differences(back, factor).is_empty() {
        return None;
    }
    Some(refusal(
        &p.spec_hash,
        path,
        &[
            ("mass", back.mass),
            (
                "tire_friction",
                back.wheels.first().map_or(f64::NAN, |w| w[0]),
            ),
            ("peak_torque", back.peak_torque),
        ],
    ))
}

/// As [`refusal_physx`], for CARLA 1.0's Chaos physics.
#[cfg_attr(not(feature = "carla-10"), allow(dead_code))]
pub fn refusal_chaos(
    p: &chaos::ChaosPhysics,
    back: &chaos::ReadBack,
    path: &Path,
) -> Option<String> {
    let factor = road_factor(
        p.wheels.first().map(|w| w.friction_force_multiplier),
        back.wheels.first().map(|w| w[1]),
    );
    if !p.differences(back, factor).is_empty() {
        return None;
    }
    Some(refusal(
        &p.spec_hash,
        path,
        &[
            ("mass", back.mass),
            (
                "friction_force_multiplier",
                back.wheels.first().map_or(f64::NAN, |w| w[1]),
            ),
            ("max_torque", back.max_torque),
        ],
    ))
}

/// The refusal for the body this build runs ([`refusal_physx`] or [`refusal_chaos`]).
#[cfg(not(feature = "carla-10"))]
pub fn refusal_for_build(p: &CarlaPhysics, back: &ReadBack, path: &Path) -> Option<String> {
    refusal_physx(p, back, path)
}
#[cfg(feature = "carla-10")]
pub fn refusal_for_build(
    p: &chaos::ChaosPhysics,
    back: &chaos::ReadBack,
    path: &Path,
) -> Option<String> {
    refusal_chaos(p, back, path)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// sim_vehicle_spec's generated directory for the Model 3, as acb's deps pin it.
    fn generated() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../deps/sim_vehicle_spec/generated/tesla_model3")
    }

    /// An ament prefix holding the Model 3's two physics files where an install puts them.
    fn prefix() -> PathBuf {
        let t = std::env::temp_dir().join(format!("acb-physics-none-{}", std::process::id()));
        let dir = t.join("share/sim_vehicle_spec/generated/tesla_model3");
        std::fs::create_dir_all(&dir).unwrap();
        for body in [Body::PhysX, Body::Chaos] {
            std::fs::copy(
                generated().join(body.file_name()),
                dir.join(body.file_name()),
            )
            .unwrap();
        }
        t
    }

    fn physx() -> CarlaPhysics {
        CarlaPhysics::load(generated().join(Body::PhysX.file_name())).unwrap()
    }

    fn chaos_physics() -> chaos::ChaosPhysics {
        chaos::ChaosPhysics::load(generated().join(Body::Chaos.file_name())).unwrap()
    }

    #[test]
    fn the_spec_file_is_found_by_its_hash_for_each_body() {
        let prefix = prefix();
        let hash = physx().spec_hash;
        for body in [Body::PhysX, Body::Chaos] {
            let got = spec_file_for(
                &[PathBuf::from("/nonexistent"), prefix.clone()],
                &hash,
                body,
            );
            assert_eq!(
                got,
                Some(
                    prefix
                        .join("share/sim_vehicle_spec/generated/tesla_model3")
                        .join(body.file_name())
                ),
                "{body:?}"
            );
        }
        assert_eq!(spec_file_for(&[prefix], &"0".repeat(64), Body::PhysX), None);
    }

    #[test]
    fn a_hero_on_the_spec_physics_is_refused_naming_hash_and_path_physx() {
        let p = physx();
        let path =
            PathBuf::from("/x/share/sim_vehicle_spec/generated/tesla_model3/carla_physics.yaml");
        let why = refusal_physx(&p, &p.as_read_back(), &path).expect("refused");
        assert!(why.contains(&p.spec_hash[..12]), "{why}");
        assert!(
            why.contains(&format!("carla_physics:={}", path.display())),
            "{why}"
        );
        assert!(why.contains("mass"), "{why}");
    }

    #[test]
    fn a_hero_on_the_spec_physics_is_refused_naming_hash_and_path_chaos() {
        let p = chaos_physics();
        let path = PathBuf::from(
            "/x/share/sim_vehicle_spec/generated/tesla_model3/carla_physics_1.0.yaml",
        );
        let why = refusal_chaos(&p, &p.as_read_back(), &path).expect("refused");
        assert!(why.contains(&p.spec_hash[..12]), "{why}");
        assert!(
            why.contains(&format!("carla_physics:={}", path.display())),
            "{why}"
        );
        assert!(why.contains("mass"), "{why}");
    }

    #[test]
    fn a_wet_road_does_not_hide_it() {
        // the world server scales every tire alike for a wet road: still the spec's car
        let p = physx();
        let mut back = p.as_read_back();
        for w in &mut back.wheels {
            w[0] *= 0.7;
        }
        assert!(refusal_physx(&p, &back, Path::new("/f")).is_some());
        let c = chaos_physics();
        let mut back = c.as_read_back();
        for w in &mut back.wheels {
            w[1] *= 0.7;
        }
        assert!(refusal_chaos(&c, &back, Path::new("/f")).is_some());
    }

    #[test]
    fn a_hero_on_other_physics_is_left_alone() {
        // the blueprint's own (another mass, CARLA's stock tires): nothing says it is wrong
        let p = physx();
        let mut back = p.as_read_back();
        back.mass += 85.0;
        for w in &mut back.wheels {
            w[0] = 3.5;
        }
        assert_eq!(refusal_physx(&p, &back, Path::new("/f")), None);
        let c = chaos_physics();
        let mut back = c.as_read_back();
        back.mass += 85.0;
        assert_eq!(refusal_chaos(&c, &back, Path::new("/f")), None);
    }
}
