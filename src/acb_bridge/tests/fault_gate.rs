//! scensim #198, plan task C1: the fault gate's window, count and refusals.
use std::collections::HashMap;

use acb_bridge::fault_gate::{Done, FaultGate};

const BASE: i64 = 1_000_000_000_000;
const FRAME: i64 = 50_000_000; // 20 Hz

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
    let a = g.request("f1", "sensor_dropout", "top", 1.5);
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
    assert!(g.request("f", "sensor_dropout", "velocity", 0.1).applied);
    assert!(!g.pass("velocity", BASE + FRAME));
    assert!(g.pass("steering", BASE + FRAME));
}

#[test]
fn a_second_fault_on_a_faulted_sensor_is_refused() {
    let g = gate();
    g.on_frame(BASE);
    assert!(g.request("a", "sensor_dropout", "top", 1.0).applied);
    let b = g.request("b", "sensor_dropout", "top", 1.0);
    assert!(!b.applied);
    assert!(b.reason.contains("already faulted"), "{}", b.reason);
    assert!(g.request("c", "sensor_dropout", "imu", 1.0).applied);
}

#[test]
fn an_unknown_sensor_is_refused_with_the_cars_sensors() {
    let g = gate();
    g.on_frame(BASE);
    let a = g.request("f", "sensor_dropout", "lidar_top", 1.0);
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
    let a = g.request("f", "sensor_dropout", "ecu.wheel_speed.fl", 1.0);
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
    let a = g.request("f", "sensor_dropout", "top", 1.0);
    assert!(
        !a.applied && a.reason.contains("no world frame yet"),
        "{}",
        a.reason
    );
    g.on_frame(BASE);
    let k = g.request("f", "sensor_freeze", "top", 1.0);
    assert!(
        !k.applied && k.reason.contains("sensor_dropout"),
        "{}",
        k.reason
    );
    for d in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let a = g.request("f", "sensor_dropout", "top", d);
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
    assert!(g.request("f", "sensor_dropout", "top", 10.0).applied);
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
