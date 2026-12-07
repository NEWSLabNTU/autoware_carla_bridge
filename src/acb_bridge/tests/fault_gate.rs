//! scensim #198, plan task C1: the fault gate's window, count and refusals.
use std::collections::HashMap;

use acb_bridge::fault_gate::{Done, FaultGate};

const BASE: i64 = 1_000_000_000_000;
const FRAME: i64 = 50_000_000; // 20 Hz
const NAN: f64 = f64::NAN;

fn gate() -> FaultGate {
    let ids: HashMap<String, String> = [
        ("top", "top"),
        ("camera6/camera_link", "camera6"),
        ("imu_link", "imu"),
        ("gnss_link", "gnss"),
    ]
    .iter()
    .map(|(k, v)| (k.to_string(), v.to_string()))
    .collect();
    FaultGate::new(ids)
}

#[test]
fn a_dropout_drops_exactly_its_window_at_20_hz() {
    let g = gate();
    let t = BASE + 100 * FRAME;
    g.on_frame(t);
    let a = g.request("f1", "sensor_dropout", "top", 1.5, NAN);
    assert!(a.applied, "{}", a.reason);
    assert_eq!((a.onset_sim_ns, a.end_sim_ns), (t, t + 1_500_000_000));
    let mut dropped = 0;
    for k in 0..=60 {
        let stamp = t + k * FRAME;
        g.on_frame(stamp);
        let pass_top = g.pass("top", stamp);
        assert!(g.pass("imu_link", stamp), "another sensor is untouched");
        if !pass_top {
            dropped += 1;
            assert!(stamp > t && stamp <= t + 1_500_000_000, "dropped at {k}");
        }
    }
    assert_eq!(dropped, 30);
    assert_eq!(
        g.take_done(),
        vec![Done {
            id: "f1".into(),
            sensor: "top".into(),
            affected: 30
        }]
    );
    assert!(g.take_done().is_empty());
}

#[test]
fn the_reports_are_named_velocity_and_steering() {
    let g = gate();
    g.on_frame(BASE);
    assert!(
        g.request("f", "sensor_dropout", "velocity", 0.1, NAN)
            .applied
    );
    assert!(!g.pass("velocity", BASE + FRAME));
    assert!(g.pass("steering", BASE + FRAME));
}

#[test]
fn a_second_fault_on_a_faulted_sensor_is_refused() {
    let g = gate();
    g.on_frame(BASE);
    assert!(g.request("a", "sensor_dropout", "top", 1.0, NAN).applied);
    let b = g.request("b", "sensor_dropout", "top", 1.0, NAN);
    assert!(!b.applied);
    assert!(b.reason.contains("already faulted"), "{}", b.reason);
    assert!(g.request("c", "sensor_dropout", "imu", 1.0, NAN).applied);
}

#[test]
fn an_unknown_sensor_is_refused_with_the_cars_sensors() {
    let g = gate();
    g.on_frame(BASE);
    let a = g.request("f", "sensor_dropout", "lidar_top", 1.0, NAN);
    assert!(!a.applied);
    for s in ["camera6", "gnss", "imu", "top", "steering", "velocity"] {
        assert!(a.reason.contains(s), "{}", a.reason);
    }
    assert_eq!(
        g.known(),
        ["camera6", "gnss", "imu", "steering", "top", "velocity"]
    );
}

#[test]
fn the_ecus_sensors_are_refused_on_carla() {
    let g = gate();
    g.on_frame(BASE);
    let a = g.request("f", "sensor_dropout", "ecu.wheel_speed.fl", 1.0, NAN);
    assert!(!a.applied);
    assert!(
        a.reason.contains("does not drive the car on CARLA"),
        "{}",
        a.reason
    );
}

#[test]
fn a_bad_kind_duration_or_no_frame_yet_is_refused() {
    let g = gate();
    let a = g.request("f", "sensor_dropout", "top", 1.0, NAN);
    assert!(
        !a.applied && a.reason.contains("no world frame yet"),
        "{}",
        a.reason
    );
    g.on_frame(BASE);
    let k = g.request("f", "sensor_freeze", "top", 1.0, NAN);
    assert!(
        !k.applied && k.reason.contains("sensor_dropout"),
        "{}",
        k.reason
    );
    for d in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let a = g.request("f", "sensor_dropout", "top", d, NAN);
        assert!(
            !a.applied && a.reason.contains("duration"),
            "{d}: {}",
            a.reason
        );
    }
}

#[test]
fn concurrent_sensor_threads_count_every_drop_once() {
    let g = std::sync::Arc::new(gate());
    g.on_frame(BASE);
    assert!(g.request("f", "sensor_dropout", "top", 10.0, NAN).applied);
    let threads: Vec<_> = (0..4)
        .map(|i| {
            let g = g.clone();
            std::thread::spawn(move || {
                for k in 0..50 {
                    g.pass("top", BASE + 1 + (i * 50 + k) as i64);
                }
            })
        })
        .collect();
    for t in threads {
        t.join().unwrap();
    }
    g.on_frame(BASE + 12_000_000_000);
    assert_eq!(g.take_done()[0].affected, 200);
}

// --- C3/C4: the names a fault uses, and the end-of-fault record --------------------------------

#[test]
fn the_vehicle_config_maps_each_carla_key_to_its_spec_id() {
    let yaml = r#"
sensors:
  top: {id: top, blueprint: sensor.lidar.ray_cast, parameters: {}}
  camera6/camera_link: {id: camera6, blueprint: sensor.camera.rgb}
  imu_link: {blueprint: sensor.other.imu}
"#;
    let c: acb_bridge::VehicleConfig = serde_yaml::from_str(yaml).unwrap();
    let ids = c.fault_ids();
    assert_eq!(ids["top"], "top");
    assert_eq!(ids["camera6/camera_link"], "camera6");
    // a file from before the spec named ids: the key stands for itself
    assert_eq!(ids["imu_link"], "imu_link");
}

#[test]
fn a_done_fault_is_one_json_line() {
    let d = Done {
        id: "f1".into(),
        sensor: "top".into(),
        affected: 30,
    };
    let v: serde_json::Value =
        serde_json::from_str(&acb_bridge::fault_gate::done_json(&d)).unwrap();
    assert_eq!(v["id"], "f1");
    assert_eq!(v["sensor"], "top");
    assert_eq!(v["affected"], 30);
}

#[test]
fn a_ros_stamp_reads_as_its_sim_ns() {
    let t = builtin_interfaces::msg::Time {
        sec: 1000,
        nanosec: 50_000_000,
    };
    assert_eq!(acb_bridge::fault_gate::stamp_ns(&t), BASE + FRAME);
}

// --- scensim #196, plan task C1: the actuator kinds and targets on CARLA ------------------------

#[test]
fn every_actuator_kind_is_taken_on_its_target() {
    for (kind, target, value) in [
        ("drive_loss", "drive", NAN),
        ("drive_loss", "drive", 0.3),
        ("drive_loss", "drive", 0.0),
        ("drive_stuck", "drive", NAN),
        ("brake_loss", "brake", NAN),
        ("brake_loss", "brake", 0.5),
        ("steer_stuck", "steering", NAN),
        ("steer_assist_loss", "steering", NAN),
        ("steer_assist_loss", "steering", 0.6),
    ] {
        let g = gate();
        g.on_frame(BASE);
        let a = g.request("f", kind, target, 1.5, value);
        assert!(a.applied, "{kind} on {target}: {}", a.reason);
        assert_eq!((a.onset_sim_ns, a.end_sim_ns), (BASE, BASE + 1_500_000_000));
    }
}

#[test]
fn a_brake_circuit_or_wheel_is_refused_by_name_on_carla() {
    let g = gate();
    g.on_frame(BASE);
    for target in [
        "brake.front",
        "brake.rear",
        "brake.fl",
        "brake.fr",
        "brake.rl",
        "brake.rr",
    ] {
        let a = g.request("f", "brake_loss", target, 1.0, 0.5);
        assert!(!a.applied, "{target}");
        assert!(
            a.reason.contains(target) && a.reason.contains("not available on CARLA"),
            "{target}: {}",
            a.reason
        );
    }
    // none of them took the brake: the whole-car brake is still free
    assert!(g.request("b", "brake_loss", "brake", 1.0, 0.5).applied);
}

#[test]
fn an_unknown_kind_or_target_is_refused_with_what_is_valid() {
    let g = gate();
    g.on_frame(BASE);
    let a = g.request("f", "drive_melt", "drive", 1.0, NAN);
    assert!(!a.applied);
    for k in [
        "drive_melt",
        "sensor_dropout",
        "drive_loss",
        "drive_stuck",
        "brake_loss",
        "steer_stuck",
        "steer_assist_loss",
    ] {
        assert!(a.reason.contains(k), "{k}: {}", a.reason);
    }
    let a = g.request("f", "drive_loss", "steering", 1.0, NAN);
    assert!(
        !a.applied && a.reason.contains("steering") && a.reason.contains("drive"),
        "{}",
        a.reason
    );
    let a = g.request("f", "brake_loss", "brake.middle", 1.0, NAN);
    assert!(
        !a.applied && a.reason.contains("brake.middle") && a.reason.contains("brake"),
        "{}",
        a.reason
    );
    let a = g.request("f", "steer_stuck", "wheel", 1.0, NAN);
    assert!(
        !a.applied && a.reason.contains("wheel") && a.reason.contains("steering"),
        "{}",
        a.reason
    );
}

#[test]
fn a_value_out_of_range_is_refused_by_name() {
    let g = gate();
    g.on_frame(BASE);
    for (kind, target, value, name) in [
        ("drive_loss", "drive", 1.0, "remaining"),
        ("drive_loss", "drive", -0.1, "remaining"),
        ("drive_loss", "drive", f64::INFINITY, "remaining"),
        ("brake_loss", "brake", 1.5, "remaining"),
        ("brake_loss", "brake", -1.0, "remaining"),
        ("steer_assist_loss", "steering", 0.0, "rate"),
        ("steer_assist_loss", "steering", 1.0, "rate"),
        ("steer_assist_loss", "steering", f64::NEG_INFINITY, "rate"),
    ] {
        let a = g.request("f", kind, target, 1.0, value);
        assert!(!a.applied, "{kind} {value}");
        assert!(
            a.reason.contains(kind)
                && a.reason.contains(name)
                && a.reason.contains(&format!("{value:?}")),
            "{kind} {value}: {}",
            a.reason
        );
    }
    // nothing was taken: each target is still free
    assert!(g.request("d", "drive_loss", "drive", 1.0, NAN).applied);
}

#[test]
fn a_kind_without_a_value_ignores_whatever_value_comes() {
    // the deployed scensim agent sends no value, so ROS fills in 0.0: never refused for it
    for (kind, target, value) in [
        ("sensor_dropout", "top", 0.0),
        ("sensor_dropout", "imu", 0.5),
        ("sensor_dropout", "velocity", f64::INFINITY),
        ("sensor_dropout", "gnss", NAN),
        ("drive_stuck", "drive", 0.0),
        ("drive_stuck", "drive", 7.0),
        ("drive_stuck", "drive", f64::INFINITY),
        ("steer_stuck", "steering", 0.0),
        ("steer_stuck", "steering", -1.0),
    ] {
        let g = gate();
        g.on_frame(BASE);
        let a = g.request("f", kind, target, 1.0, value);
        assert!(a.applied, "{kind} {value}: {}", a.reason);
    }
}

#[test]
fn a_sensor_dropout_with_value_zero_drops_as_before() {
    let g = gate();
    g.on_frame(BASE);
    let a = g.request("f", "sensor_dropout", "top", 1.0, 0.0);
    assert!(a.applied, "{}", a.reason);
    assert!(!g.pass("top", BASE + FRAME));
    assert!(g.pass("imu_link", BASE + FRAME));
}

#[test]
fn a_second_fault_on_a_faulted_target_is_refused() {
    let g = gate();
    g.on_frame(BASE);
    assert!(g.request("a", "drive_loss", "drive", 1.0, 0.5).applied);
    let b = g.request("b", "drive_stuck", "drive", 1.0, NAN);
    assert!(
        !b.applied && b.reason.contains("drive is already faulted (fault a)"),
        "{}",
        b.reason
    );
    assert!(g.request("c", "steer_stuck", "steering", 1.0, NAN).applied);
    let d = g.request("d", "steer_assist_loss", "steering", 1.0, NAN);
    assert!(
        !d.applied && d.reason.contains("already faulted (fault c)"),
        "{}",
        d.reason
    );
    assert!(g.request("e", "brake_loss", "brake", 1.0, NAN).applied);
    let f = g.request("f", "brake_loss", "brake", 1.0, 0.5);
    assert!(
        !f.applied && f.reason.contains("already faulted (fault e)"),
        "{}",
        f.reason
    );
    // the steering report (a sensor fault) and the steering actuator are two tables
    assert!(
        g.request("g", "sensor_dropout", "steering", 1.0, 0.0)
            .applied
    );
}

#[test]
fn an_actuator_fault_before_a_frame_or_without_a_duration_is_refused() {
    let g = gate();
    let a = g.request("f", "drive_loss", "drive", 1.0, NAN);
    assert!(
        !a.applied && a.reason.contains("no world frame yet"),
        "{}",
        a.reason
    );
    g.on_frame(BASE);
    for d in [0.0, -1.0, NAN, f64::INFINITY] {
        let a = g.request("f", "brake_loss", "brake", d, NAN);
        assert!(
            !a.applied && a.reason.contains("duration"),
            "{d}: {}",
            a.reason
        );
    }
}

#[test]
fn the_service_passes_fault_srvs_value() {
    use sim_vehicle_interfaces::srv::fault::Fault_Request;
    let g = gate();
    g.on_frame(BASE);
    let req = |id: &str, kind: &str, sensor: &str, value: f64| Fault_Request {
        id: id.into(),
        kind: kind.into(),
        sensor: sensor.into(),
        duration_s: 1.0,
        value,
    };
    let a = acb_bridge::fault_gate::answer(&g, &req("f", "brake_loss", "brake", 2.0));
    assert!(!a.applied && a.reason.contains("2.0"), "{}", a.reason);
    let a = acb_bridge::fault_gate::answer(&g, &req("g", "drive_loss", "drive", 0.25));
    assert!(a.applied, "{}", a.reason);
    assert_eq!((a.onset_sim_ns, a.end_sim_ns), (BASE, BASE + 1_000_000_000));
}
