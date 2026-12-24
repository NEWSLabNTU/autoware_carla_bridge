//! scensim #198, plan task C1: the fault gate's window, count and refusals.
use std::collections::HashMap;

use acb_bridge::fault_gate::{ActuatorDone, Done, FaultGate, Pedals};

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
            affected: 30,
            actuator: None,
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
        actuator: None,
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

// --- scensim #196, plan tasks C2 and C3: at the control, and the done record --------------------

fn pedals(throttle: f32, brake: f32, steer: f32) -> Pedals {
    Pedals {
        throttle,
        brake,
        steer,
    }
}

/// Runs frames 0..=n from BASE, with the control `command(k)` applied at each, and gives what
/// the gate let through; the fault was asked at BASE.
fn run(g: &FaultGate, n: i64, command: impl Fn(i64) -> Pedals) -> Vec<Pedals> {
    (0..=n)
        .map(|k| {
            let at = BASE + k * FRAME;
            g.on_frame(at);
            let mut p = command(k);
            g.on_control(at, &mut p);
            p
        })
        .collect()
}

fn faulted(kind: &str, target: &str, duration_s: f64, value: f64) -> FaultGate {
    let g = gate();
    g.on_frame(BASE);
    let a = g.request("f", kind, target, duration_s, value);
    assert!(a.applied, "{}", a.reason);
    g
}

#[test]
fn drive_loss_scales_the_throttle_over_exactly_its_frames() {
    let g = faulted("drive_loss", "drive", 1.5, 0.25);
    let out = run(&g, 40, |_| pedals(0.8, 0.1, -0.3));
    for (k, p) in out.iter().enumerate() {
        let inside = (1..=30).contains(&k);
        assert_eq!(
            p.throttle,
            if inside { 0.8 * 0.25 } else { 0.8 },
            "frame {k}"
        );
        assert_eq!((p.brake, p.steer), (0.1, -0.3), "frame {k}");
    }
}

#[test]
fn drive_loss_without_a_value_takes_all_the_throttle() {
    let g = faulted("drive_loss", "drive", 1.0, NAN);
    let out = run(&g, 1, |_| pedals(0.6, 0.0, 0.0));
    assert_eq!(out[1].throttle, 0.0);
}

#[test]
fn brake_loss_scales_the_brake() {
    let g = faulted("brake_loss", "brake", 1.0, 0.4);
    let out = run(&g, 25, |_| pedals(0.0, 0.5, 0.2));
    for (k, p) in out.iter().enumerate() {
        let inside = (1..=20).contains(&k);
        assert_eq!(p.brake, if inside { 0.5 * 0.4 } else { 0.5 }, "frame {k}");
        assert_eq!((p.throttle, p.steer), (0.0, 0.2), "frame {k}");
    }
}

#[test]
fn drive_stuck_holds_the_window_first_frames_throttle_and_lets_go_after_it() {
    // the command changes on every frame, inside the window too
    let g = faulted("drive_stuck", "drive", 1.5, 0.0);
    let throttle = |k: i64| 0.1 + 0.01 * k as f32;
    let brake = |k: i64| 0.02 * k as f32;
    let out = run(&g, 40, |k| pedals(throttle(k), brake(k), 0.0));
    assert_eq!(
        out[0].throttle,
        throttle(0),
        "before the window: as commanded"
    );
    for (k, p) in out.iter().enumerate().take(31).skip(1) {
        assert_eq!(
            p.throttle,
            throttle(1),
            "frame {k}: held at the first frame's"
        );
        assert_eq!(p.brake, brake(k as i64), "frame {k}: braking still works");
    }
    for (k, p) in out.iter().enumerate().skip(31) {
        assert_eq!(p.throttle, throttle(k as i64), "frame {k}: released");
    }
}

#[test]
fn steer_stuck_holds_the_window_first_frames_steer_and_lets_go_after_it() {
    let g = faulted("steer_stuck", "steering", 1.0, NAN);
    let steer = |k: i64| -0.5 + 0.03 * k as f32;
    let out = run(&g, 25, |k| pedals(0.3, 0.0, steer(k)));
    assert_eq!(out[0].steer, steer(0));
    for (k, p) in out.iter().enumerate().take(21).skip(1) {
        assert_eq!(p.steer, steer(1), "frame {k}: held");
        assert_eq!(p.throttle, 0.3, "frame {k}");
    }
    assert_eq!(
        out[21].steer,
        steer(21),
        "released on the first frame outside"
    );
}

#[test]
fn steer_assist_loss_gives_its_rate_over_its_window_and_leaves_the_pedals() {
    let g = faulted("steer_assist_loss", "steering", 1.0, NAN);
    assert_eq!(g.steer_rate_factor(BASE), None, "the frame it was asked at");
    assert_eq!(
        g.steer_rate_factor(BASE + FRAME),
        Some(0.2),
        "the default rate"
    );
    assert_eq!(g.steer_rate_factor(BASE + 20 * FRAME), Some(0.2));
    assert_eq!(g.steer_rate_factor(BASE + 21 * FRAME), None);
    let out = run(&g, 3, |_| pedals(0.4, 0.1, 0.7));
    assert!(out.iter().all(|p| *p == pedals(0.4, 0.1, 0.7)));
    let g = faulted("steer_assist_loss", "steering", 1.0, 0.6);
    assert_eq!(g.steer_rate_factor(BASE + FRAME), Some(0.6));
}

#[test]
fn faults_on_two_targets_combine() {
    let g = gate();
    g.on_frame(BASE);
    assert!(g.request("d", "drive_loss", "drive", 1.0, 0.5).applied);
    assert!(g.request("b", "brake_loss", "brake", 1.0, 0.25).applied);
    assert!(g.request("s", "steer_stuck", "steering", 1.0, NAN).applied);
    let out = run(&g, 2, |k| pedals(0.4, 0.8, 0.1 * k as f32));
    assert_eq!(out[1], pedals(0.2, 0.2, 0.1));
    assert_eq!(out[2], pedals(0.2, 0.2, 0.1));
}

#[test]
fn without_a_fault_in_force_the_control_is_bit_identical() {
    let values = [
        pedals(0.123_456_79, 0.0, -0.0),
        pedals(0.0, 0.987_654_3, 0.333_333_34),
        pedals(1.0, 1.0, -1.0),
        pedals(f32::MIN_POSITIVE, 1e-30, -0.612_345_7),
    ];
    let bits = |p: &Pedals| (p.throttle.to_bits(), p.brake.to_bits(), p.steer.to_bits());
    let check = |g: &FaultGate, at: i64| {
        for v in values {
            let mut p = v;
            g.on_control(at, &mut p);
            assert_eq!(bits(&p), bits(&v), "at {at}");
        }
    };
    // no fault at all, and before a first frame
    check(&gate(), BASE);
    // a sensor fault in force
    let g = gate();
    g.on_frame(BASE);
    assert!(g.request("s", "sensor_dropout", "top", 1.0, 0.0).applied);
    check(&g, BASE + FRAME);
    // actuator faults, at their onset frame and past their end
    for (kind, target) in [
        ("drive_loss", "drive"),
        ("drive_stuck", "drive"),
        ("brake_loss", "brake"),
        ("steer_stuck", "steering"),
        ("steer_assist_loss", "steering"),
    ] {
        let g = faulted(kind, target, 1.0, NAN);
        check(&g, BASE);
        check(&g, BASE + 21 * FRAME);
        assert_eq!(g.steer_rate_factor(BASE + 21 * FRAME), None);
    }
}

#[test]
fn an_actuator_fault_counts_its_frames_and_is_done_with_its_approximation() {
    let g = faulted("drive_loss", "drive", 1.5, 0.3);
    // frame 50 is the end plus the grace exactly: still kept
    run(&g, 50, |_| pedals(0.5, 0.0, 0.0));
    assert!(g.take_done().is_empty(), "kept for the grace past its end");
    g.on_frame(BASE + 51 * FRAME);
    let done = g.take_done();
    assert_eq!(done.len(), 1);
    let d = &done[0];
    assert_eq!((d.id.as_str(), d.sensor.as_str()), ("f", "drive"));
    assert_eq!(d.affected, 30, "1.5 s at 20 Hz");
    let a = d.actuator.as_ref().expect("an actuator fault's record");
    assert_eq!(a.kind, "drive_loss");
    assert_eq!(a.value, Some(0.3));
    assert!(
        a.approximation.contains("throttle x remaining"),
        "{}",
        a.approximation
    );
}

#[test]
fn each_kind_names_what_carla_does() {
    for (kind, target, value, want_value, says) in [
        (
            "drive_loss",
            "drive",
            NAN,
            Some(0.0),
            "throttle x remaining",
        ),
        ("drive_stuck", "drive", 0.0, None, "throttle held"),
        ("brake_loss", "brake", 0.5, Some(0.5), "brake x remaining"),
        ("steer_stuck", "steering", NAN, None, "steer held"),
        ("steer_assist_loss", "steering", NAN, Some(0.2), "rate"),
    ] {
        let g = faulted(kind, target, 0.1, value);
        run(&g, 3, |_| pedals(0.5, 0.5, 0.5));
        g.on_frame(BASE + 2_000_000_000);
        let done = g.take_done();
        let a = done[0].actuator.as_ref().unwrap();
        assert_eq!((a.kind.as_str(), a.value), (kind, want_value));
        assert!(
            a.approximation.contains(says),
            "{kind}: {}",
            a.approximation
        );
        assert_eq!(done[0].affected, 2, "{kind}: 0.1 s at 20 Hz");
    }
}

#[test]
fn an_actuator_done_record_carries_kind_value_and_approximation() {
    let d = Done {
        id: "f2".into(),
        sensor: "brake".into(),
        affected: 20,
        actuator: Some(ActuatorDone {
            kind: "brake_loss".into(),
            value: Some(0.25),
            approximation: "brake x remaining".into(),
        }),
    };
    let v: serde_json::Value =
        serde_json::from_str(&acb_bridge::fault_gate::done_json(&d)).unwrap();
    assert_eq!(v["id"], "f2");
    assert_eq!(v["sensor"], "brake");
    assert_eq!(v["affected"], 20);
    assert_eq!(v["kind"], "brake_loss");
    assert_eq!(v["value"], 0.25);
    assert_eq!(v["approximation"], "brake x remaining");
    // a kind without a value: null, never NaN (not JSON)
    let d = Done {
        actuator: Some(ActuatorDone {
            kind: "steer_stuck".into(),
            value: None,
            approximation: "steer held".into(),
        }),
        ..d
    };
    let v: serde_json::Value =
        serde_json::from_str(&acb_bridge::fault_gate::done_json(&d)).unwrap();
    assert!(v["value"].is_null());
}

#[test]
fn a_sensor_faults_done_record_is_unchanged() {
    let g = gate();
    g.on_frame(BASE);
    assert!(g.request("f", "sensor_dropout", "top", 0.1, 0.0).applied);
    g.on_frame(BASE + 2_000_000_000);
    let done = g.take_done();
    assert_eq!(done[0].actuator, None);
    let v: serde_json::Value =
        serde_json::from_str(&acb_bridge::fault_gate::done_json(&done[0])).unwrap();
    let keys: Vec<&String> = v.as_object().unwrap().keys().collect();
    assert_eq!(keys, ["affected", "id", "sensor"]);
}

// --- scensim #363: half a frame of tolerance at an actuator window's end -------------------

/// Frames 0..=n stamped as CARLA stamps them in a long run: one step plus `drift_ns` each
/// (`elapsed_seconds` gains about 1 ns a frame); the fault was asked at frame 0.
fn run_drifting(g: &FaultGate, n: i64, drift_ns: i64) -> Vec<Pedals> {
    (0..=n)
        .map(|k| {
            let at = BASE + k * (FRAME + drift_ns);
            g.on_frame(at);
            let mut p = pedals(0.8, 0.5, 0.0);
            g.on_control(at, &mut p);
            p
        })
        .collect()
}

fn affected_after(g: &FaultGate, last_ns: i64) -> u64 {
    g.on_frame(last_ns + GRACE + FRAME);
    let done = g.take_done();
    assert_eq!(done.len(), 1, "the fault is done");
    done[0].affected
}

const GRACE: i64 = acb_bridge::fault_gate::GRACE_NS;

#[test]
fn a_drifting_clock_keeps_the_windows_last_frame() {
    for (duration_s, frames) in [(2.0, 40_i64), (8.0, 160)] {
        let g = faulted("drive_loss", "drive", duration_s, 0.0);
        let out = run_drifting(&g, frames + 2, 1);
        for (k, p) in out.iter().enumerate() {
            let inside = (1..=frames as usize).contains(&k);
            assert_eq!(
                p.throttle,
                if inside { 0.0 } else { 0.8 },
                "{duration_s} s, frame {k}"
            );
        }
        let last = BASE + (frames + 2) * (FRAME + 1);
        assert_eq!(
            affected_after(&g, last),
            frames as u64,
            "{duration_s} s at 20 Hz"
        );
    }
}

#[test]
fn a_frame_a_full_step_past_the_end_stays_out() {
    // exact stamps: the frame at end + one step is outside; so is one at end + 0.6 steps
    let g = faulted("drive_stuck", "drive", 2.0, 0.0);
    run(&g, 40, |_| pedals(0.3, 0.0, 0.0));
    let end = BASE + 2_000_000_000;
    let mut p = pedals(0.9, 0.0, 0.0);
    g.on_control(end + FRAME, &mut p);
    assert_eq!(p.throttle, 0.9, "a full step past the end");
    let mut p = pedals(0.9, 0.0, 0.0);
    g.on_control(end + FRAME * 6 / 10, &mut p);
    assert_eq!(p.throttle, 0.9, "0.6 of a step past the end");
    let mut p = pedals(0.9, 0.0, 0.0);
    g.on_control(end + FRAME / 2, &mut p);
    assert_eq!(
        p.throttle, 0.3,
        "half a step past the end: still the window's"
    );
}

#[test]
fn the_onset_rule_is_unchanged() {
    // the frame the fault was asked at is outside; the next one is the window's first
    let g = faulted("drive_loss", "drive", 2.0, 0.0);
    let mut p = pedals(0.8, 0.0, 0.0);
    g.on_control(BASE, &mut p);
    assert_eq!(p.throttle, 0.8, "the asking frame");
    let mut p = pedals(0.8, 0.0, 0.0);
    g.on_control(BASE + 1, &mut p);
    assert_eq!(p.throttle, 0.0, "just after the onset");
}

/// Frames 0..=n from BASE with the frames in `skipped` never reaching the gate, as when the
/// main loop falls behind and takes the newest frame; the fault was asked at frame 0.
fn run_skipping(g: &FaultGate, n: i64, skipped: &[i64]) {
    for k in (0..=n).filter(|k| !skipped.contains(k)) {
        let at = BASE + k * FRAME;
        g.on_frame(at);
        let mut p = pedals(0.8, 0.5, 0.0);
        g.on_control(at, &mut p);
    }
}

#[test]
fn a_skipped_frame_is_still_counted_scensim_370() {
    // v3 counted the frames the loop saw: 39 of 40 when one was skipped inside the window
    for skipped in [
        vec![5],
        vec![1],
        vec![17, 18, 30],
        vec![40],
        vec![39, 40],
        vec![],
    ] {
        let g = faulted("drive_loss", "drive", 2.0, 0.0);
        run_skipping(&g, 42, &skipped);
        assert_eq!(
            affected_after(&g, BASE + 42 * FRAME),
            40,
            "skipped {skipped:?}"
        );
    }
    let g = faulted("brake_loss", "brake", 8.0, 0.0);
    run_skipping(&g, 162, &[3, 77, 160]);
    assert_eq!(affected_after(&g, BASE + 162 * FRAME), 160, "8 s at 20 Hz");
}

#[test]
fn a_skipped_frame_on_a_drifting_clock_is_still_counted() {
    let g = faulted("drive_stuck", "drive", 2.0, 0.0);
    for k in (0..=42_i64).filter(|k| ![12, 40].contains(k)) {
        g.on_frame(BASE + k * (FRAME + 1));
    }
    assert_eq!(affected_after(&g, BASE + 42 * (FRAME + 1)), 40);
}

#[test]
fn a_fault_asked_on_the_first_frame_counts_before_the_step_is_known() {
    let g = faulted("drive_loss", "drive", 0.1, 0.0);
    // frame 1 is the gate's second: the step is learnt on it
    g.on_frame(BASE + FRAME);
    g.on_frame(BASE + 2 * FRAME);
    g.on_frame(BASE + 3 * FRAME);
    assert_eq!(affected_after(&g, BASE + 3 * FRAME), 2, "0.1 s at 20 Hz");
}

#[test]
fn a_window_start_without_a_command_asks_for_a_resend_scensim_370() {
    // the onset frame's command went out unfaulted; the command for frame 1 never arrives
    let g = faulted("drive_loss", "drive", 2.0, 0.0);
    let mut last = pedals(0.6, 0.0, 0.1);
    let mut p = last;
    g.on_control(BASE, &mut p);
    assert_eq!(p.throttle, 0.6, "the asking frame's command");
    g.on_frame(BASE + FRAME);
    assert!(g.needs_resend(BASE + FRAME), "the window starts on frame 1");
    g.on_control(BASE + FRAME, &mut last);
    assert_eq!(last.throttle, 0.0, "the resent control carries the fault");
    assert_eq!(last.steer, 0.1);
    assert!(!g.needs_resend(BASE + FRAME), "once is enough");
    // commands come again; none asks for a resend inside the window
    for k in 2..=40 {
        g.on_frame(BASE + k * FRAME);
        assert!(!g.needs_resend(BASE + k * FRAME), "frame {k}");
        let mut p = pedals(0.6, 0.0, 0.1);
        g.on_control(BASE + k * FRAME, &mut p);
        assert_eq!(p.throttle, 0.0, "frame {k}");
    }
    // frame 41's command does not come either: the window's end asks for the unfaulted one
    g.on_frame(BASE + 41 * FRAME);
    assert!(
        g.needs_resend(BASE + 41 * FRAME),
        "the window ends after frame 40"
    );
    let mut p = pedals(0.6, 0.0, 0.1);
    g.on_control(BASE + 41 * FRAME, &mut p);
    assert_eq!(p.throttle, 0.6, "outside the window");
    assert!(!g.needs_resend(BASE + 42 * FRAME));
}

#[test]
fn a_hold_resent_at_its_start_holds_the_control_carla_was_running() {
    let g = faulted("drive_stuck", "drive", 2.0, 0.0);
    let mut p = pedals(0.42, 0.0, 0.0);
    g.on_control(BASE, &mut p);
    g.on_frame(BASE + FRAME);
    assert!(g.needs_resend(BASE + FRAME));
    let mut resent = pedals(0.42, 0.0, 0.0);
    g.on_control(BASE + FRAME, &mut resent);
    let mut p = pedals(0.9, 0.0, 0.0);
    g.on_control(BASE + 2 * FRAME, &mut p);
    assert_eq!(p.throttle, 0.42, "held at the resent control's throttle");
}

#[test]
fn no_resend_without_a_window_edge_a_control_or_a_pedal_fault() {
    let g = gate();
    g.on_frame(BASE);
    assert!(!g.needs_resend(BASE + FRAME), "no control yet");
    let mut p = pedals(0.5, 0.0, 0.0);
    g.on_control(BASE, &mut p);
    assert!(!g.needs_resend(BASE + FRAME), "no fault");
    let g = faulted("drive_loss", "drive", 2.0, 0.0);
    assert!(!g.needs_resend(BASE + FRAME), "a fault but no control yet");
    let g = faulted("steer_assist_loss", "steering", 2.0, 0.2);
    let mut p = pedals(0.5, 0.0, 0.0);
    g.on_control(BASE, &mut p);
    assert!(
        !g.needs_resend(BASE + FRAME),
        "steer_assist_loss acts on the next command"
    );
}
