mod apply_trace;
mod autoware;
mod autoware_detection;
mod bridge;
mod carla_vehicle;
mod carla_version;
mod clock;
mod command_watchdog;
mod conn_probe;
mod control_trace;
mod coordinate_conversion;
mod error;
mod fault_gate;
mod gnss_noise;
mod ground_truth_objects;
mod log_writer;
mod longitudinal_map;
mod map_projector;
mod pedal_lag;
mod physics_none;
mod pilot_lockstep;
mod sensor_config;
mod sensor_release;
mod tf_bridge;
mod tick_follower;
mod traffic_light_publisher;
mod types;
mod utils;
mod vehicle_control;
mod vehicle_physics;

use bridge::{actor_bridge::BridgeType, sensor_bridge::SensorBridge};

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::Duration,
};

use carla::client::{ActorBase, Client};
use carla_vehicle::CarlaVehicle;
use clock::SimClock;
use error::Result;
use rclrs::CreateBasicExecutor;

/// Map a configured sensor type to the publisher that handles it.
///
/// `None` means "nothing publishes this", with the reason logged once per sensor. Both
/// the registration pass and the bridge-creation pass go through here so they cannot
/// disagree about what is supported.
fn bridge_sensor_type(
    link_name: &str,
    sensor_type: sensor_config::SensorType,
) -> Option<bridge::sensor_bridge::SensorType> {
    use sensor_config::SensorType as ConfigType;

    match sensor_type {
        ConfigType::Camera => Some(bridge::sensor_bridge::SensorType::CameraRgb),
        ConfigType::Lidar => Some(bridge::sensor_bridge::SensorType::LidarRayCast),
        ConfigType::SemanticLidar => Some(bridge::sensor_bridge::SensorType::LidarRayCastSemantic),
        ConfigType::Imu => Some(bridge::sensor_bridge::SensorType::Imu),
        ConfigType::Gnss => Some(bridge::sensor_bridge::SensorType::Gnss),
        ConfigType::Radar => Some(bridge::sensor_bridge::SensorType::Radar),
        ConfigType::Unsupported => {
            tracing::warn!(
                "Sensor '{link_name}' has a blueprint this bridge does not recognise; it will \
                 publish nothing. Check its `carla.blueprint` in the vehicle spec (sim_vehicle_spec)"
            );
            None
        }
    }
}

/// Create sensor bridges for all sensors spawned by CarlaVehicle
///
/// This iterates over the sensor types (derived from VehicleConfig blueprints)
/// and creates a SensorBridge for each sensor that was spawned in CARLA.
/// The bridges handle CARLA sensor callbacks and publish data to ROS topics.
#[allow(clippy::too_many_arguments)]
fn create_sensor_bridges(
    node: rclrs::Node,
    carla_vehicle: &CarlaVehicle,
    autoware: &autoware::Autoware,
    clock: SimClock,
    faults: &std::sync::Arc<fault_gate::FaultGate>,
    vehicle_config: &sensor_config::VehicleConfig,
    gnss_noise: &gnss_noise::GnssNoiseSettings,
    gnss_geo: &map_projector::GnssGeo,
) -> Result<Vec<SensorBridge>> {
    let sensor_types = carla_vehicle.get_sensor_types();
    let sensors = carla_vehicle.get_sensors();
    let mut bridges = Vec::new();

    for (link_name, sensor_type) in sensor_types {
        // Get the sensor actor from the HashMap
        let sensor = match sensors.get(link_name) {
            Some(s) => s.clone(),
            None => {
                tracing::warn!(
                    "Sensor '{}' not found in spawned sensors, skipping",
                    link_name
                );
                continue;
            }
        };

        // Map sensor_config::SensorType to bridge::sensor_bridge::SensorType
        let Some(mapped_type) = bridge_sensor_type(link_name, *sensor_type) else {
            continue;
        };

        // Create bridge type from sensor type
        let bridge_type = BridgeType::Sensor(mapped_type, link_name.clone());

        // Create sensor bridge
        match SensorBridge::new(
            node.clone(),
            sensor,
            bridge_type,
            autoware,
            clock.clone(),
            faults.clone(),
            vehicle_config.sensors.get(link_name),
            (gnss_noise, gnss_geo),
        ) {
            Ok(bridge) => {
                tracing::info!(
                    "Created sensor bridge for '{}' (type: {:?})",
                    link_name,
                    sensor_type
                );
                bridges.push(bridge);
            }
            Err(e) => {
                tracing::error!("Failed to create sensor bridge for '{}': {}", link_name, e);
                // Continue with other sensors rather than failing completely
            }
        }
    }

    Ok(bridges)
}

/// Bridge configuration loaded from ROS parameters
///
/// Parameters are declared with defaults and can be overridden via:
/// - Launch file: `<param name="carla_address" value="192.168.1.1"/>`
/// - Command line: `--ros-args -p carla_address:=192.168.1.1`
struct BridgeParams {
    pub carla_address: String,
    pub carla_port: u16,
    pub vehicle_name: String,
    pub vehicle_config: String,
    /// Sensor frames from `vehicle_config` not to spawn, comma-separated (e.g.
    /// `camera6/camera_link`). Lets a launch drop a sensor nothing consumes -- the traffic
    /// light camera when signals come from CARLA (carla-scenario-bridge roadmap 015) --
    /// without a second copy of the config. Unknown names are warned about and ignored.
    pub disabled_sensors: String,
    /// Publish the true pose as the pose estimator's output (scensim issue 195): a debug
    /// option, for an autopilot run without its own estimator
    pub truth_pose_estimate: bool,
    /// Publish `/clock` (CARLA `elapsed_seconds` plus BASE_NS, see `clock`).
    ///
    /// An emergency off, not a mode switch: this bridge owns `/clock` in every domain
    /// (roadmap 015). Turning it off leaves every stamp unchanged -- they are CARLA frame
    /// times either way -- and only silences the topic, for a domain where something else
    /// still publishes one (an SSv2 that has not been switched to `clock_source:
    /// simulator`); two publishers make every localization node log "Detected jump back in
    /// time. Clearing TF buffer".
    pub publish_clock: bool,
    /// Scenario runner's release-notice PUB socket, or empty to disable the channel.
    ///
    /// The runner despawns the vehicle we attached sensors to, destroying them while we
    /// are still listening. It tells us first over this channel so we can stop them; see
    /// `sensor_release` and docs/issues/015.
    pub release_notify_endpoint: String,
    /// Where to send the acknowledgement (the runner's PULL socket).
    pub release_ack_endpoint: String,
    /// Report the measured front-wheel angle on `/vehicle/status/steering_status`.
    ///
    /// **Defaults to false**, which echoes the command. Measured is the honest answer and
    /// was the default until an A/B measurement showed it destabilises Autoware's lateral
    /// controller here: the command maps to the wheel *limit* while the vehicle turns at
    /// the Ackermann *mean*, so honest feedback sits ~18% below the command and MPC winds
    /// up against it. Turn this on once the command mapping is calibrated. See
    /// docs/issues/009 and 006.
    pub report_measured_steering: bool,
    pub steering_multiplier: f64,
    /// Divide the steer command by CARLA's `steering_curve` at the current speed.
    /// **Defaults to true.** CARLA scales the achieved wheel angle down with speed (0.9 at
    /// 20 km/h on the Tesla), which the Ackermann inverse alone does not know about; false
    /// restores the standstill-only mapping for A/B runs. See roadmap 014, "Steering".
    pub compensate_steering_curve: bool,
    /// Steering actuator rate limit in deg/s; 0 = off (the default). With
    /// `steer_time_constant_s`, models a production actuator in place of CARLA's ~150 deg/s
    /// wheels; 20 deg/s is tier4/scenario_simulator_v2#1849's value. Roadmap 014.
    pub steer_rate_limit_deg_s: f64,
    /// Steering first-order lag time constant in s; 0 = off (the default); #1849: 0.2.
    pub steer_time_constant_s: f64,
    pub publish_ground_truth_objects: bool,
    /// The GNSS receiver's error (`gnss_noise_*`; scensim issue 195 A9), with the process's
    /// seed (drawn at start when `gnss_noise_seed` was -1).
    pub gnss_noise: gnss_noise::GnssNoiseSettings,
    /// `gnss_noise_seed` itself, read again at every GNSS registration (scensim #148): a run
    /// sets it (`ros2 param set`) before its ego spawns; -1 then keeps the process's seed.
    pub gnss_noise_seed: rclrs::MandatoryParameter<i64>,
    pub ground_truth_range_m: f64,
    /// the map dir's `carla/traffic_lights.yaml` (generated by carla_world); empty (or `none`) turns the
    /// signal publisher off. See `traffic_light_publisher`.
    pub traffic_light_map_path: String,
    /// The table in the stack's state directory (`<state_dir>/<map>/carla/traffic_lights.yaml`,
    /// written by scensim_carla_world at the first Initialize on a map), read before
    /// `traffic_light_map_path` when it exists; empty: none. Roadmap 076 A9.
    pub traffic_light_state_path: String,
    /// Map-frame position of CARLA's world origin, from `map_origin_path` (the map dir's
    /// `carla/map_origin.yaml`; empty or absent = zero, as for the TUM towns).
    pub map_origin: coordinate_conversion::MapOrigin,
    /// The map's projector (`map_projector_path`, the map dir's `map_projector_info.yaml`) and
    /// the map origin: the GNSS fix is the sensor's map point through its inverse (issue 195).
    pub gnss_geo: map_projector::GnssGeo,
    /// `map_projector_path` as given (its directory names the map in a refusal).
    pub map_projector_path: String,
    pub honor_emergency_cmd: bool,
    /// Accept MANUAL on `/control/control_mode_request` and drive the car with a scripted
    /// lane-keeping driver while it is MANUAL (`vehicle_control::ControlMode`). Off by
    /// default: the stock ego simulation refuses MANUAL.
    pub allow_manual: bool,
    /// Brake to a stop when `/control/command/control_cmd` is older than this, in seconds of
    /// simulation time; 0 disables (`vehicle_control::watch_commands`, docs/issues/024).
    pub control_cmd_timeout_s: f64,
    pub control_trace_path: String,
    /// Where `apply_trace` writes, empty for off (scensim issue 135).
    pub apply_trace_path: String,
    /// The world server's tick gate (`host:port`, scensim's `SCENSIM_TICK_GATE`), empty for
    /// off: with it the pilot runs in lockstep and acb applies the control stamped for each
    /// frame before it answers the frame (pilot_lockstep, scensim #201).
    pub tick_gate: String,
    /// How long, in ms of wall time, acb waits for the pilot's control for a frame in lockstep
    /// before it counts a miss (below the gate's `tick_gate_timeout_ms`, scensim checks).
    pub lockstep_control_wait_ms: f64,
    /// The per-frame lockstep log (JSON lines), empty for none.
    pub lockstep_log_path: String,
    pub accel_map_path: String,
    pub brake_map_path: String,
    /// The Autoware vehicle package's `spec_hash.yaml` (autoware_sim_vehicle, roadmap 051);
    /// empty: not checked. Compared with `vehicle_config`'s spec_hash at start.
    pub autoware_spec_hash_file: String,
    /// sim_vehicle_spec's carla_physics.yaml, or "none" (the blueprint's own physics).
    pub carla_physics: String,
    /// `apply` (acb's own launches) or `verify` (a scenario's CARLA world server applied it).
    pub carla_physics_mode: String,
    /// Rear axle's position along the actor's x axis (metres, CARLA axes), overriding the
    /// measurement from CARLA's wheels. `None` -- the default -- measures it. An escape
    /// hatch for blueprints without wheel physics; see `CarlaVehicle::measure_base_link`.
    pub base_link_offset_x: Option<f64>,
}

impl BridgeParams {
    /// Declare and read all bridge parameters from a ROS node
    fn from_node(node: &rclrs::Node) -> Result<Self> {
        use error::BridgeError;

        // Declare parameters with defaults
        let carla_address = node
            .declare_parameter("carla_address")
            .default("127.0.0.1".into())
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let carla_port = node
            .declare_parameter("carla_port")
            .default(2000i64)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let vehicle_name = node
            .declare_parameter("vehicle_name")
            .default("hero".into())
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let vehicle_config = node
            .declare_parameter("vehicle_config")
            .default("".into())
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let disabled_sensors = node
            .declare_parameter("disabled_sensors")
            .default("".into())
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // scensim issue 195: the true pose as the pose estimator's output, a debug option
        // (scensim's `direct_localization`, whose runs never count as an evaluation)
        let truth_pose_estimate = node
            .declare_parameter("truth_pose_estimate")
            .default(false)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        // Retired (scensim issue 195): the true pose straight to /localization/kinematic_state
        // and /tf, the EKF bypassed. Declared only to refuse it by name (no shims).
        let retired_publish_direct_localization = node
            .declare_parameter::<bool>("publish_direct_localization")
            .optional()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        if retired_publish_direct_localization.get().is_some() {
            return Err(BridgeError::ConfigError(
                "publish_direct_localization is retired (scensim issue 195): the true pose goes \
                 out as the pose estimator's output instead, truth_pose_estimate:=true (scensim's \
                 direct_localization, a debug option). Remove the parameter"
                    .into(),
            ));
        }

        let publish_clock = node
            .declare_parameter("publish_clock")
            .default(true)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let release_notify_endpoint = node
            .declare_parameter("release_notify_endpoint")
            .default("tcp://127.0.0.1:5556".into())
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let release_ack_endpoint = node
            .declare_parameter("release_ack_endpoint")
            .default("tcp://127.0.0.1:5557".into())
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let report_measured_steering = node
            .declare_parameter("report_measured_steering")
            .default(false)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let steering_multiplier = node
            .declare_parameter("steering_multiplier")
            .default(1.0)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let compensate_steering_curve = node
            .declare_parameter("compensate_steering_curve")
            .default(true)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let steer_rate_limit_deg_s = node
            .declare_parameter("steer_rate_limit_deg_s")
            .default(0.0)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let steer_time_constant_s = node
            .declare_parameter("steer_time_constant_s")
            .default(0.0)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let publish_ground_truth_objects = node
            .declare_parameter("publish_ground_truth_objects")
            .default(false)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // Retired (scensim issue 195 A6): the bridge no longer publishes the true pose on
        // /initialpose when it attaches; Autoware localizes from the GNSS and NDT, as on a
        // real car. Declared only to refuse it by name (no shims), whatever its value.
        let retired_seed_localization_on_attach = node
            .declare_parameter::<bool>("seed_localization_on_attach")
            .optional()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        if retired_seed_localization_on_attach.get().is_some() {
            return Err(BridgeError::ConfigError(
                "seed_localization_on_attach is retired (scensim issue 195 A6): the bridge no \
                 longer re-seeds Autoware with the true pose; Autoware's GNSS initializer \
                 places the estimate. Remove the parameter"
                    .into(),
            ));
        }

        // The GNSS receiver's error (gnss_noise.rs): an RTK fix's by default.
        let defaults = gnss_noise::GnssNoiseSettings::default();
        let gnss_noise_enabled = node
            .declare_parameter("gnss_noise_enabled")
            .default(defaults.enabled)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let gnss_noise_horizontal_stddev_m = node
            .declare_parameter("gnss_noise_horizontal_stddev_m")
            .default(defaults.horizontal_stddev_m)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let gnss_noise_vertical_stddev_m = node
            .declare_parameter("gnss_noise_vertical_stddev_m")
            .default(defaults.vertical_stddev_m)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let gnss_noise_bias_stddev_m = node
            .declare_parameter("gnss_noise_bias_stddev_m")
            .default(defaults.bias_stddev_m)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        // the receiver's heading and attitude (L1b; /autoware_orientation)
        let gnss_noise_heading_stddev_deg = node
            .declare_parameter("gnss_noise_heading_stddev_deg")
            .default(defaults.heading_stddev_deg)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let gnss_noise_attitude_stddev_deg = node
            .declare_parameter("gnss_noise_attitude_stddev_deg")
            .default(defaults.attitude_stddev_deg)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        // -1: a fresh seed, drawn here and logged. Settable while acb runs (scensim #148):
        // each GNSS registration reads it again; ROS refuses a value below -1.
        let gnss_noise_seed = node
            .declare_parameter("gnss_noise_seed")
            .default(-1i64)
            .range(rclrs::ParameterRange {
                lower: Some(-1),
                upper: None,
                step: None,
            })
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let gnss_noise = gnss_noise::GnssNoiseSettings {
            enabled: gnss_noise_enabled.get(),
            horizontal_stddev_m: gnss_noise_horizontal_stddev_m.get(),
            vertical_stddev_m: gnss_noise_vertical_stddev_m.get(),
            bias_stddev_m: gnss_noise_bias_stddev_m.get(),
            seed: gnss_noise::GnssNoiseSettings::seed_from_param(gnss_noise_seed.get())
                .map_err(BridgeError::ConfigError)?,
            heading_stddev_deg: gnss_noise_heading_stddev_deg.get(),
            attitude_stddev_deg: gnss_noise_attitude_stddev_deg.get(),
        };
        gnss_noise.validate().map_err(BridgeError::ConfigError)?;
        let gnss_noise = gnss_noise.with_seed();

        // Off by default: measured on this stack, the flag is true in 29% of samples while
        // driving while Autoware commands acceleration, so acting on it brakes against a
        // normal control command. See docs/issues/021.
        // Where to write when each actuation left, against CARLA's frames, empty for off. See
        // apply_trace (scensim issue 135).
        let apply_trace_path = node
            .declare_parameter("apply_trace_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        // The pilot in lockstep (scensim #201): the tick gate, acb's wait, its per-frame log.
        let tick_gate = node
            .declare_parameter("tick_gate")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let lockstep_control_wait_ms = node
            .declare_parameter("lockstep_control_wait_ms")
            .default(600.0)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        let lockstep_log_path = node
            .declare_parameter("lockstep_log_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;
        // Where to write per-stage control latency, empty for off. See control_trace.
        let control_trace_path = node
            .declare_parameter("control_trace_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let honor_emergency_cmd = node
            .declare_parameter("honor_emergency_cmd")
            .default(false)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // Off by default, as SSv2's stock ego simulation: MANUAL refused, the report always
        // AUTONOMOUS. On, a driver's takeover is accepted and reported (vehicle_control).
        let allow_manual = node
            .declare_parameter("allow_manual")
            .default(false)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // A drive-by-wire interface times its commands out (pacmod_interface:
        // command_timeout_ms 1000); CARLA does not, so the bridge must (docs/issues/024).
        let control_cmd_timeout_s = node
            .declare_parameter("control_cmd_timeout_s")
            .default(1.0)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let ground_truth_range_m = node
            .declare_parameter("ground_truth_range_m")
            .default(100.0)
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let traffic_light_map_path = node
            .declare_parameter("traffic_light_map_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let traffic_light_state_path = node
            .declare_parameter("traffic_light_state_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // Where CARLA's world origin sits in the map frame. csb reads the same file for the
        // scenario's poses; a map converted to OpenDRIVE with an offset needs it in both.
        let map_origin_path = node
            .declare_parameter("map_origin_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // The map's projector: the GNSS fix is made through its exact inverse (scensim issue
        // 195), so gnss_poser, which projects with the same file, returns the sensor's position.
        let map_projector_path = node
            .declare_parameter("map_projector_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // Measured pedal response, in the shape Autoware's raw_vehicle_cmd_converter uses.
        // Empty means fall back to the single-constant conversion this replaced.
        let accel_map_path = node
            .declare_parameter("accel_map_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let brake_map_path = node
            .declare_parameter("brake_map_path")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let autoware_spec_hash_file = node
            .declare_parameter("autoware_spec_hash_file")
            .default(Arc::from(""))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let carla_physics = node
            .declare_parameter("carla_physics")
            .default(Arc::from("none"))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        let carla_physics_mode = node
            .declare_parameter("carla_physics_mode")
            .default(Arc::from("apply"))
            .mandatory()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // Optional, with no default: unset means "measure the rear axle from the wheels",
        // which is right for every blueprint with wheel physics. See roadmap 014 in
        // carla-scenario-bridge, "Pose reference point".
        let base_link_offset_x = node
            .declare_parameter::<f64>("base_link_offset_x")
            .optional()
            .map_err(|e| BridgeError::Rclrs(e.into()))?;

        // Get parameter values
        let carla_address_val: Arc<str> = carla_address.get();
        let carla_port_val: i64 = carla_port.get();
        let vehicle_name_val: Arc<str> = vehicle_name.get();
        let vehicle_config_val: Arc<str> = vehicle_config.get();
        let truth_pose_estimate_val: bool = truth_pose_estimate.get();
        let publish_clock_val: bool = publish_clock.get();
        let release_notify_val: Arc<str> = release_notify_endpoint.get();
        let release_ack_val: Arc<str> = release_ack_endpoint.get();
        let report_measured_steering_val: bool = report_measured_steering.get();
        let steering_multiplier_val: f64 = steering_multiplier.get();
        let compensate_steering_curve_val: bool = compensate_steering_curve.get();
        let steer_rate_limit_deg_s_val: f64 = steer_rate_limit_deg_s.get();
        let steer_time_constant_s_val: f64 = steer_time_constant_s.get();
        let publish_ground_truth_objects_val: bool = publish_ground_truth_objects.get();
        let ground_truth_range_m_val: f64 = ground_truth_range_m.get();
        let traffic_light_map_path_val: Arc<str> = traffic_light_map_path.get();
        let traffic_light_state_path_val: Arc<str> = traffic_light_state_path.get();
        let map_origin_path_val: Arc<str> = map_origin_path.get();
        let map_origin = coordinate_conversion::MapOrigin::load(&map_origin_path_val)
            .map_err(BridgeError::ConfigError)?;
        if map_origin != coordinate_conversion::MapOrigin::default() {
            tracing::info!(
                "Map origin: CARLA's world origin is at map ({:.3}, {:.3}, {:.3}) ({})",
                map_origin.x,
                map_origin.y,
                map_origin.z,
                map_origin_path_val
            );
        }
        let map_projector_path_val: Arc<str> = map_projector_path.get();
        let gnss_geo = map_projector::GnssGeo::load(&map_projector_path_val, map_origin)
            .map_err(BridgeError::ConfigError)?;
        if map_projector_path_val.is_empty() || &*map_projector_path_val == "none" {
            tracing::warn!(
                "GNSS: no map_projector_path; fixes through CARLA's convention, {:?}",
                gnss_geo.projector
            );
        } else {
            tracing::info!(
                "GNSS: fixes through {:?} ({})",
                gnss_geo.projector,
                map_projector_path_val
            );
        }
        let honor_emergency_cmd_val: bool = honor_emergency_cmd.get();
        let control_trace_path_val: Arc<str> = control_trace_path.get();
        let apply_trace_path_val: Arc<str> = apply_trace_path.get();
        let accel_map_path_val: Arc<str> = accel_map_path.get();
        let brake_map_path_val: Arc<str> = brake_map_path.get();

        // Validate required parameters
        if vehicle_config_val.is_empty() {
            return Err(BridgeError::ConfigError(
                "vehicle_config parameter is required but not set".into(),
            ));
        }

        Ok(Self {
            carla_address: carla_address_val.to_string(),
            carla_port: carla_port_val as u16,
            vehicle_name: vehicle_name_val.to_string(),
            vehicle_config: vehicle_config_val.to_string(),
            disabled_sensors: {
                let v: Arc<str> = disabled_sensors.get();
                v.to_string()
            },
            truth_pose_estimate: truth_pose_estimate_val,
            publish_clock: publish_clock_val,
            release_notify_endpoint: release_notify_val.to_string(),
            release_ack_endpoint: release_ack_val.to_string(),
            report_measured_steering: report_measured_steering_val,
            steering_multiplier: steering_multiplier_val,
            compensate_steering_curve: compensate_steering_curve_val,
            steer_rate_limit_deg_s: steer_rate_limit_deg_s_val,
            steer_time_constant_s: steer_time_constant_s_val,
            publish_ground_truth_objects: publish_ground_truth_objects_val,
            gnss_noise,
            gnss_noise_seed,
            ground_truth_range_m: ground_truth_range_m_val,
            traffic_light_map_path: traffic_light_map_path_val.to_string(),
            traffic_light_state_path: traffic_light_state_path_val.to_string(),
            map_origin,
            gnss_geo,
            map_projector_path: map_projector_path_val.to_string(),
            honor_emergency_cmd: honor_emergency_cmd_val,
            allow_manual: allow_manual.get(),
            control_cmd_timeout_s: control_cmd_timeout_s.get(),
            control_trace_path: control_trace_path_val.to_string(),
            apply_trace_path: apply_trace_path_val.to_string(),
            tick_gate: {
                let v: Arc<str> = tick_gate.get();
                v.to_string()
            },
            lockstep_control_wait_ms: lockstep_control_wait_ms.get(),
            lockstep_log_path: {
                let v: Arc<str> = lockstep_log_path.get();
                v.to_string()
            },
            accel_map_path: accel_map_path_val.to_string(),
            brake_map_path: brake_map_path_val.to_string(),
            autoware_spec_hash_file: {
                let v: Arc<str> = autoware_spec_hash_file.get();
                v.to_string()
            },
            carla_physics: {
                let v: Arc<str> = carla_physics.get();
                v.to_string()
            },
            carla_physics_mode: {
                let v: Arc<str> = carla_physics_mode.get();
                v.to_string()
            },
            base_link_offset_x: base_link_offset_x.get(),
        })
    }
}

/// Longest single `spin` inside `pump_ros_for`. rclrs 0.7 waits out the whole timeout on an
/// empty queue (see the main loop's spin), so this bounds how late the pump can overrun its
/// deadline, not how often it wakes.
const IDLE_SPIN_SLICE: Duration = Duration::from_millis(100);

/// The next spin timeout for a pump with `remaining` time left, or `None` when it is done.
/// The session client's RPC timeout.
const CLIENT_RPC_TIMEOUT: Duration = Duration::from_secs(30);

fn idle_spin_slice(remaining: Duration, max: Duration) -> Option<Duration> {
    if remaining.is_zero() {
        None
    } else {
        Some(remaining.min(max))
    }
}

/// How long a main-loop pass without a new CARLA frame serves ROS (scensim #361).
const FRAMELESS_SPIN: Duration = Duration::from_millis(2);

/// A main-loop pass without a new CARLA frame: count it, and serve ROS for one short slice.
///
/// A fault request (`/scensim/vehicle/fault`) blocks the scenario's step until it is answered,
/// so in lockstep the world sends no frame while one waits. The executor used to spin only
/// after a frame, so acb answered 3 s late, after the agent had given up, and every fault on
/// CARLA was recorded as refused (scensim #361). `poll` is the executor's spin.
fn frameless_pass(idle_ticks: &mut u64, poll: &mut dyn FnMut(Duration)) {
    *idle_ticks += 1;
    poll(FRAMELESS_SPIN);
}

/// The main loop's side of a lockstep frame (pilot_lockstep::Port): the 1 ms spin that runs
/// the control callback, the synchronous apply, the gate's DONE.
struct LockstepPort<'a> {
    executor: &'a mut rclrs::Executor,
    control: &'a vehicle_control::VehicleControlBridge,
    session: &'a pilot_lockstep::Session,
}

impl pilot_lockstep::Port<(std::time::Instant, autoware_control_msgs::msg::Control)>
    for LockstepPort<'_>
{
    fn poll(&mut self) {
        self.executor
            .spin(rclrs::SpinOptions::default().timeout(Duration::from_millis(1)));
    }

    fn apply(
        &mut self,
        (received, msg): (std::time::Instant, autoware_control_msgs::msg::Control),
    ) -> error::Result<()> {
        self.control.apply_stamped(received, &msg)
    }

    fn done(&mut self, frame: u64) -> error::Result<()> {
        self.session.done(frame)
    }
}

/// Serve ROS callbacks for `duration`, in place of sleeping through it.
///
/// Everything the node owns is registered before the first vehicle exists -- the
/// `/control/control_mode_request` service, Autoware's `/robot_description` and `/tf`
/// subscriptions, `/clock` -- and before this existed nothing spun the executor again until
/// a hero was found and the main loop started. A service call made while no ego existed was
/// therefore not refused or queued-and-answered: it sat unanswered for minutes. Measured
/// 2026-09-27: two `control_mode_request` probes made before the spawn both timed out at
/// 30 s, then got their replies when the ego appeared. So every wait that has no vehicle to
/// work on -- connecting, waiting for the hero, backing off after a failed attach -- pumps
/// the executor instead of sleeping.
///
/// Drains with `SpinOptions::default()`, like the main loop, so a burst is served in one
/// pass rather than one callback per slice.
fn pump_ros_for(executor: &mut rclrs::Executor, duration: Duration) {
    let deadline = std::time::Instant::now() + duration;
    while let Some(slice) = idle_spin_slice(
        deadline.saturating_duration_since(std::time::Instant::now()),
        IDLE_SPIN_SLICE,
    ) {
        executor.spin(rclrs::SpinOptions::default().timeout(slice));
    }
}

/// Connect to CARLA with infinite retry loop.
///
/// Returns a connected Client with timeout configured. Checks the `running` flag
/// between attempts to allow graceful shutdown via Ctrl-C. The back-off between attempts
/// keeps the ROS executor spinning (`pump_ros_for`), so the node's services answer while
/// CARLA is down.
///
/// A server of another CARLA release than this binary was built for is an error, not a
/// retry: the bridge exits with both versions in the message.
fn connect_to_carla(
    params: &BridgeParams,
    running: &AtomicBool,
    executor: &mut rclrs::Executor,
) -> Result<Option<Client>> {
    tracing::info!(
        "Connecting to CARLA at {}:{}...",
        params.carla_address,
        params.carla_port
    );

    loop {
        match Client::connect(&params.carla_address, params.carla_port, None) {
            Ok(mut client) => {
                if let Err(e) = client.set_timeout(CLIENT_RPC_TIMEOUT) {
                    tracing::warn!("Failed to set timeout: {e}, retrying in 5 seconds...");
                    pump_ros_for(executor, Duration::from_secs(5));
                    continue;
                }
                match client.server_version() {
                    Ok(server) => {
                        if let Err(e) = carla_version::check(carla_version::BUILT_FOR, &server) {
                            tracing::error!("{e}");
                            return Err(error::BridgeError::ConfigError(e));
                        }
                        tracing::info!(
                            "CARLA server version {server} matches this build ({})",
                            carla_version::BUILT_FOR
                        );
                    }
                    Err(e) => {
                        tracing::warn!(
                            "Cannot read the CARLA server version: {e}, retrying in 5 seconds..."
                        );
                        pump_ros_for(executor, Duration::from_secs(5));
                        continue;
                    }
                }
                match client.world() {
                    Ok(_) => {
                        tracing::info!("Connected to CARLA successfully");
                        return Ok(Some(client));
                    }
                    Err(e) => {
                        tracing::warn!("CARLA not ready: {e}, retrying in 5 seconds...");
                    }
                }
            }
            Err(e) => {
                tracing::warn!("Failed to connect to CARLA: {e}, retrying in 5 seconds...");
            }
        }

        if !running.load(Ordering::SeqCst) {
            tracing::info!("Shutdown requested while connecting to CARLA");
            return Ok(None);
        }

        pump_ros_for(executor, Duration::from_secs(5));
    }
}

/// What a failed tick wait means.
///
/// A timeout is **not** evidence that CARLA is gone. Whoever owns the tick -- SSv2 through
/// `carla_world` -- pauses between frames routinely: Autoware initialisation alone
/// runs to `initialize_duration`, 120 s by default, during which no frame is sent at all.
/// Treating those quiet periods as disconnection tears down a perfectly healthy bridge.
///
/// Only a genuine transport failure counts. See `docs/roadmap/011-robustness.md` (gap 8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TickOutcome {
    /// No tick arrived in time. Normal while the simulation is paused.
    Idle,
    /// The connection to CARLA looks gone.
    ConnectionLost,
}

/// Why the main loop stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SessionExit {
    /// Ctrl-C. Tear down and exit.
    Shutdown,
    /// CARLA is gone. Reconnect, then rebuild everything.
    CarlaLost,
    /// Autoware restarted. CARLA is fine; rebuild sensors and bridges against the vehicle
    /// that exists now, without dropping the CARLA connection.
    AutowareRestarted,
    /// The vehicle was destroyed (a scenario runner despawned it between runs). CARLA and
    /// Autoware are fine; destroy the orphaned sensors and wait for the next spawn.
    VehicleLost,
}

/// Classify a CARLA error from a tick wait.
fn classify_tick_error(error: &carla::CarlaError) -> TickOutcome {
    use carla::{CarlaError, ConnectionError};

    match error {
        // The wait expired with no tick. Says nothing about the connection.
        CarlaError::Connection(ConnectionError::Timeout { .. }) => TickOutcome::Idle,
        // Anything else on this path -- an explicit disconnect, an FFI failure, a
        // resource error -- means the world handle is no longer usable.
        _ => TickOutcome::ConnectionLost,
    }
}

/// Ask the *server* whether an actor still exists, over RPC.
///
/// Unlike a frame snapshot this works while the simulation is paused, and unlike
/// `World::actor` / `Actor::is_alive` it cannot answer from the client's own registry:
/// `World::actors()` is a fresh `get_actors` call. Returns `true` on a transport error,
/// so a hiccup is never mistaken for a despawn -- the tick path owns connection loss.
/// The roadmap 051 start check without SSv2: the CARLA sensors (`vehicle_config`) and
/// Autoware's vehicle package must come from one vehicle spec. A warning, not a refusal: on
/// its own acb has no third party to say which is stale, and a scenario's bridge refuses.
fn check_spec_hash(carla_sensors: &str, autoware_file: &str) {
    if autoware_file.is_empty() || autoware_file == "none" {
        return;
    }
    match sensor_config::autoware_spec_hash(std::path::Path::new(autoware_file)) {
        Ok(autoware) => match sensor_config::spec_disagreement(carla_sensors, &autoware) {
            Some(why) => tracing::warn!("{why}: rebuild the stale one (sim_vehicle_spec)"),
            None => tracing::info!(
                "Vehicle spec: {} (the CARLA sensors and Autoware's vehicle package agree)",
                &autoware[..autoware.len().min(12)]
            ),
        },
        Err(e) => tracing::warn!("No Autoware spec_hash to compare: {e}"),
    }
}

fn actor_still_exists(world: &carla::client::World, id: carla::rpc::ActorId) -> bool {
    match world.actors() {
        Ok(actors) => actors.iter().any(|actor| actor.id() == id),
        Err(e) => {
            tracing::debug!("Actor existence check failed: {e}");
            true
        }
    }
}

/// Wait for one CARLA frame.
///
/// `Ok(None)` is the wait expiring with no frame -- normal while the simulation is
/// paused. `Ok(Some(snapshot))` is the newest frame not yet handled.
///
/// Frames come from an `on_tick` callback through a queue that the follower drains to the
/// newest, not from `wait_for_tick_or_timeout`, which waits for the *next* tick after the
/// call and so loses every frame that completes while this loop is busy publishing. See
/// `tick_follower` and roadmap 014 (gap 7).
///
/// **Read the world's state from the returned snapshot, never from `World::snapshot()`.**
/// `World::snapshot()` answers from the client's cached episode state, so once frames
/// stop arriving it keeps returning the last one it saw, forever, with every actor in it
/// still "present". This function used to throw the return value away
/// (`let _ = world.wait_for_tick_or_timeout(timeout)?;`) and then call `World::snapshot()`
/// -- so a paused simulation was indistinguishable from a running one, and a vehicle
/// destroyed after the last frame stayed alive in the bridge's eyes indefinitely. See
/// `docs/issues/014-*`.
///
/// `Err` does not necessarily mean CARLA is gone; classify it with [`classify_tick_error`].
fn carla_tick(
    follower: &mut tick_follower::TickFollower,
    timeout: Duration,
) -> std::result::Result<Option<carla::client::WorldSnapshot>, carla::CarlaError> {
    follower.next_frame(timeout)
}

/// Poll CARLA actors until a vehicle with the given role_name is found.
///
/// Returns `Some(vehicle)` when found, or `None` if Ctrl-C is received.
/// Logs progress every 5 seconds.
/// How a wait for the scenario's vehicle ended.
enum WaitOutcome {
    /// Vehicle found, with the world (episode) it lives in.
    Found(carla::client::World, carla::client::Vehicle),
    /// Ctrl-C.
    Shutdown,
    /// Nothing found for a whole reconnect interval. The server may have been
    /// restarted underneath this client (0.9.16 crashes on its sensor-stream
    /// teardown race routinely); a stale client can keep answering from the dead
    /// session without erroring, so the caller should reconnect and retry.
    Stale,
}

/// Consider reconnecting after this much fruitless waiting — but only after checking that
/// the connection is actually dead. See `connection_is_dead`.
const WAIT_RECONNECT_INTERVAL: Duration = Duration::from_secs(60);

/// Whether this client has genuinely lost the server, as opposed to merely having nothing to
/// look at yet.
///
/// This distinction is the whole point. An earlier version reconnected on the timer alone,
/// reasoning that "reconnecting with nothing attached is free". It is not free: a *fresh*
/// CARLA client's first `world()` waits for a world snapshot, and a snapshot only arrives on a
/// tick. Between scenarios the bridge holds CARLA in synchronous mode and stops ticking, so a
/// reconnect there can never complete — every attempt times out at 30 s, forever, and the
/// bridge that was merely waiting is now permanently unable to serve:
///
/// ```text
/// Still waiting for vehicle (role_name=hero)... (59s elapsed)
/// No vehicle after 60s; refreshing the CARLA connection in case the server was replaced
/// CARLA not ready: Simulation error: time-out of 30000ms while waiting for the simulator
/// ```
///
/// Waiting more than 60 s is ordinary: a scenario takes that long to reach the point of
/// spawning an ego. So the timer alone cannot mean the server was replaced.
///
/// An *established* client has no such problem, because it already has an episode. Asking it
/// for the world settings is a direct RPC that needs no tick, so it answers on a live server
/// and fails on a dead one, which is exactly the question being asked.
fn connection_is_dead(client: &Client) -> bool {
    match client.world().and_then(|world| world.settings()) {
        Ok(_) => false,
        Err(e) => {
            tracing::warn!("CARLA stopped answering an established connection: {e}");
            true
        }
    }
}

fn wait_for_vehicle(
    client: &mut Client,
    vehicle_name: &str,
    running: &AtomicBool,
    executor: &mut rclrs::Executor,
) -> WaitOutcome {
    use carla::client::ActorBase;
    tracing::info!("Waiting for vehicle (role_name={vehicle_name}) in CARLA...");
    let mut start = std::time::Instant::now();
    let mut last_log = std::time::Instant::now();
    let mut probe = conn_probe::ConnectionProbe::new(CLIENT_RPC_TIMEOUT);
    loop {
        if !running.load(Ordering::SeqCst) {
            return WaitOutcome::Shutdown;
        }
        // A dead connection must go at once, not after the 60 s below: its world-tick
        // subscription would reattach to the next server on the port and stall it
        // (conn_probe).
        if probe.dead(client) {
            tracing::info!("The CARLA connection is dead; refreshing it");
            return WaitOutcome::Stale;
        }
        if start.elapsed() > WAIT_RECONNECT_INTERVAL {
            if connection_is_dead(client) {
                tracing::info!(
                    "No vehicle after {}s and CARLA is not answering; refreshing the \
                     connection in case the server was replaced",
                    WAIT_RECONNECT_INTERVAL.as_secs()
                );
                return WaitOutcome::Stale;
            }
            // Alive, just nothing spawned yet. Keep the connection and keep waiting: throwing
            // it away here is what used to strand the bridge for the rest of the session.
            tracing::info!(
                "No vehicle after {}s, but CARLA is still answering; keeping the connection",
                WAIT_RECONNECT_INTERVAL.as_secs()
            );
            start = std::time::Instant::now();
        }
        // Re-fetch the world every poll: a scenario runner may load a different map
        // between spawns, which starts a NEW episode. A world handle from before the
        // reload keeps answering from the dead episode, so the new vehicle is never
        // seen and the bridge waits forever with the stack starving behind it.
        let world = match client.world() {
            Ok(w) => w,
            Err(e) => {
                tracing::warn!("Failed to get world while waiting for vehicle: {e}");
                pump_ros_for(executor, Duration::from_secs(1));
                continue;
            }
        };
        // Observe a tick before reading the actor list.
        //
        // A CARLA client's actor list comes from the episode snapshot, and a client that has
        // never seen a tick has no snapshot: in synchronous mode it reports zero actors on a
        // perfectly healthy server. Measured directly, one server, one instant:
        //
        //     old client (has seen ticks): 174 actors, snapshot frame 4345539
        //     new client (never ticked)  :   0 actors, snapshot frame 0
        //
        // This loop used to poll `actors()` and sleep, never observing anything. That works
        // while CARLA is asynchronous, which is how it is before a scenario starts -- and
        // fails completely when this bridge connects *after* the simulation bridge has taken
        // the world synchronous. The ego then exists, and this loop waits for it forever:
        //
        //     Still waiting for vehicle (role_name=hero)... (45s elapsed)
        //
        // Measured against a live server with another client ticking: a fresh client reports
        // 0 vehicles immediately and for the first ~2 s of polling, then catches up; with a
        // tick observed first it sees them at once. So the blind window is real but short
        // while something is ticking, and unbounded when nothing is.
        //
        // Whether this is what produced the intermittent "the bridge never found the ego"
        // failures is NOT established -- those lasted far longer than two seconds, and the
        // logs of them are equally consistent with the ego simply not existing yet. This is
        // fixed because a poll that cannot see a populated world is wrong on its own terms,
        // not because it is known to be that bug.
        //
        // `wait_for_tick_or_timeout` observes without driving: it never calls `tick()`, so the
        // rule that only the simulation bridge ticks (invariant 1) still holds. A timeout is
        // not an error here -- between scenarios nobody ticks at all, and the poll below still
        // works in asynchronous mode.
        let _ = world.wait_for_tick_or_timeout(Duration::from_millis(500));

        match world.actors() {
            Ok(actors) => match actors.filter("vehicle.*") {
                Ok(vehicles) => {
                    for actor in vehicles.iter() {
                        if let Ok(attrs) = actor.attributes() {
                            let matches = attrs
                                .iter()
                                .any(|a| a.id() == "role_name" && a.value_string() == vehicle_name);
                            if matches {
                                tracing::info!(
                                    "Found vehicle: ID={} type={} role_name={}",
                                    actor.id(),
                                    actor.type_id(),
                                    vehicle_name,
                                );
                                if let carla::client::ActorKind::Vehicle(v) = actor.into_kinds() {
                                    return WaitOutcome::Found(world, v);
                                }
                            }
                        }
                    }
                }
                Err(e) => tracing::warn!("Failed to filter actors: {e}"),
            },
            Err(e) => tracing::warn!("Failed to get actors: {e}"),
        }
        if last_log.elapsed() >= Duration::from_secs(5) {
            tracing::info!(
                "Still waiting for vehicle (role_name={vehicle_name})... ({:.0}s elapsed)",
                start.elapsed().as_secs_f32()
            );
            last_log = std::time::Instant::now();
        }
        // Not a sleep: the node's services and subscriptions must answer while there is no
        // ego (`pump_ros_for`). The tick wait above still blocks for up to 500 ms, so a call
        // made now is answered within about that.
        pump_ros_for(executor, Duration::from_secs(1));
    }
}

/// What every exit that runs no destructors (`std::process::exit`: an episode change, a physics
/// drift) does first: leave the tick gate, so it stops waiting for this bridge (scensim #201),
/// and flush the log.
fn before_exit() {
    pilot_lockstep::leave_on_exit();
    log_writer::flush();
}

fn main() -> Result<()> {
    // Install color-eyre for better error reporting
    color_eyre::install().expect("Failed to install color-eyre");

    // Initialize tracing subscriber with env filter.
    //
    // Through a writer thread, never straight to stdout: stdout is a file on a disk that
    // can hold a `write()` for seconds, and the main loop logs. See log_writer.
    let (log, log_guard) =
        log_writer::NonBlockingLog::new(std::io::stdout(), log_writer::QUEUE_LINES);
    // Flushed by an exit that runs no destructors too (an episode change, clock.rs).
    log_writer::keep_for_exit(log_guard);
    clock::before_exit(before_exit);
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(log)
        .init();

    // Flag for graceful shutdown when Ctrl-C is pressed
    let running = Arc::new(AtomicBool::new(true));
    {
        let running = running.clone();
        ctrlc::set_handler(move || {
            tracing::info!("Ctrl-C received, shutting down...");
            running.store(false, Ordering::SeqCst);
        })
        .expect("Failed to set Ctrl-C handler");
    }

    // === Step 1: Initialize ROS 2 ===
    // Initialize ROS first so it can handle --ros-args from launch system
    tracing::info!("Initializing ROS 2...");
    let ctx = rclrs::Context::new(std::env::args(), rclrs::InitOptions::default())?;
    let mut executor = ctx.create_basic_executor();
    let node = executor.create_node("acb_bridge")?;
    tracing::info!("ROS 2 node created: acb_bridge");

    // === Step 2: Read parameters from ROS node ===
    let params = BridgeParams::from_node(&node)?;
    tracing::info!("=== Autoware-CARLA Bridge (Autoware-centric) ===");
    // When each actuation left, against CARLA's frames, off unless a path is given (issue 135).
    if !params.apply_trace_path.is_empty() {
        match apply_trace::install(std::path::Path::new(&params.apply_trace_path)) {
            Ok(()) => tracing::info!("Apply trace -> {}", params.apply_trace_path),
            Err(e) => tracing::error!(
                "Cannot open the apply trace at {}: {e}; continuing without it",
                params.apply_trace_path
            ),
        }
    }
    if params.truth_pose_estimate {
        // scensim issue 195: a debug option; the autopilot must run without its own pose
        // estimator (Autoware: the profile's ndt:=none), and scensim marks the run.
        tracing::warn!(
            "truth_pose_estimate is ENABLED: this bridge publishes CARLA's true pose on {} as \
             the pose estimator's output. A debug run, never an evaluation of localization.",
            autoware::POSE_ESTIMATE_TOPIC
        );
    } else {
        tracing::info!("truth_pose_estimate: false (the autopilot localizes from its sensors)");
    }
    if params.publish_clock {
        tracing::info!("publish_clock: true (this bridge owns /clock in its ROS domain)");
    } else {
        tracing::warn!(
            "publish_clock: false -- /clock is OFF. Stamps are still CARLA frame times;              whatever publishes /clock here must publish the same time base"
        );
    }

    // Simulation time: CARLA frame time plus BASE_NS, for every stamp and for /clock.
    // /clock runs on a client of its own from the moment CARLA answers -- not from hero
    // attach -- and keeps running across vehicle sessions within its episode; another
    // episode ends this process. See clock.rs.
    let sim_clock = SimClock::new(&node, params.publish_clock)?;
    let _clock_thread = clock::spawn_clock_source(
        params.carla_address.clone(),
        params.carla_port,
        sim_clock.clone(),
        running.clone(),
    );

    // Signal state from CARLA's lights (roadmap 015). Like the clock: its own client, from
    // node start, so it does not depend on a hero or on csb being up.
    let _signal_thread = traffic_light_publisher::spawn(
        &node,
        sim_clock.clone(),
        traffic_light_publisher::Config {
            address: params.carla_address.clone(),
            port: params.carla_port,
            map_path: params.traffic_light_map_path.clone().into(),
            state_path: params.traffic_light_state_path.clone().into(),
            vehicle_name: params.vehicle_name.clone(),
            range_m: params.ground_truth_range_m,
        },
        running.clone(),
    )?;

    // `/control/control_mode_request`, answered as SSv2's stock ego simulation answers it.
    // Node-lifetime, like the clock: it must not disappear between vehicle sessions.
    let control_mode = Arc::new(vehicle_control::ControlMode::new(params.allow_manual));
    let _control_mode_service =
        vehicle_control::ControlModeService::new(&node, control_mode.clone())?;

    // === Step 3: Create Autoware coordinator and wait for Autoware ===
    tracing::info!("Creating Autoware coordinator...");
    let mut autoware =
        autoware::Autoware::new(node.clone(), params.truth_pose_estimate, params.map_origin)?;

    tracing::info!("Waiting for Autoware to start...");
    tracing::info!("(Start Autoware planning simulator with sample_sensor_kit)");
    tracing::info!("Listening for /robot_description topic...");

    // Wait for Autoware indefinitely (user controls timeout via Ctrl-C)
    let start_time = std::time::Instant::now();
    let mut last_log_time = std::time::Instant::now();
    let mut attempt_count = 0u32;

    loop {
        executor.spin(rclrs::SpinOptions::spin_once().timeout(Duration::from_millis(100)));

        if autoware.is_alive() {
            tracing::info!(
                "Autoware detected after {} attempts ({:.1}s)",
                attempt_count,
                start_time.elapsed().as_secs_f32()
            );
            break;
        }

        attempt_count += 1;

        if last_log_time.elapsed() >= Duration::from_secs(5) {
            tracing::info!(
                "Still waiting for Autoware... (attempt {}, {:.0}s elapsed)",
                attempt_count,
                start_time.elapsed().as_secs_f32()
            );
            tracing::info!("  Expecting /robot_description topic with URDF data");
            last_log_time = std::time::Instant::now();
        }

        if !running.load(Ordering::SeqCst) {
            tracing::info!("Shutdown requested while waiting for Autoware");
            return Ok(());
        }
    }

    tracing::info!("Autoware detected!");

    // === Step 4: Load vehicle configuration (sensor definitions) ===
    tracing::info!(
        "Loading vehicle configuration from: {}",
        params.vehicle_config
    );
    let mut vehicle_config = sensor_config::VehicleConfig::from_file(&params.vehicle_config)?;

    // === Step 5: Wait for the mount of every sensor to spawn ===
    // By name, not by count: a car with one sensor has one transform, and waiting for more
    // attached it 10 s late.
    let wanted = vehicle_config.enabled_links(&params.disabled_sensors);
    tracing::info!("Waiting for the TF of {wanted:?}...");
    let tf_start_time = std::time::Instant::now();
    let tf_timeout = Duration::from_secs(10);

    loop {
        executor.spin(rclrs::SpinOptions::spin_once().timeout(Duration::from_millis(100)));

        let missing: Vec<&String> = wanted
            .iter()
            .filter(|link| {
                autoware
                    .get_tf_buffer()
                    .lookup_transform("base_link", link)
                    .is_err()
            })
            .collect();
        if missing.is_empty() {
            tracing::info!("TF ready: every sensor's mount is known");
            break;
        }

        if tf_start_time.elapsed() >= tf_timeout {
            tracing::warn!(
                "TF timeout after {tf_timeout:?}: no transform from base_link to {missing:?}; \
                 available frames: {:?}",
                autoware.get_tf_buffer().get_all_frames()
            );
            break;
        }

        if !running.load(Ordering::SeqCst) {
            tracing::info!("Shutdown requested while waiting for TF");
            return Ok(());
        }
    }

    // Drift exits so far on this CARLA server (vehicle_physics::DriftLedger).
    let drift_ledger =
        vehicle_physics::DriftLedger::for_server(&params.carla_address, params.carla_port);

    check_spec_hash(&vehicle_config.spec_hash, &params.autoware_spec_hash_file);
    // Sensor faults (scensim #198): one gate and its service for the node's lifetime, by the
    // spec's sensor ids (carla_sensors.yaml's id)
    let faults = std::sync::Arc::new(fault_gate::FaultGate::new(vehicle_config.fault_ids()));
    let fault_service = fault_gate::FaultService::new(&node, faults.clone())?;
    // The vehicle spec's physics (roadmap 051 K3): put on, or checked on, every hero.
    // carla_physics none under a scenario (verify): the spec's file for this car, to refuse a
    // hero the world server put on it anyway (scensim issue 247, physics_none)
    let mut undeclared_spec = None;
    let carla_physics = if params.carla_physics.is_empty() || params.carla_physics == "none" {
        tracing::info!("carla_physics none: the hero runs its blueprint's own physics");
        let mode = vehicle_physics::Mode::parse(&params.carla_physics_mode)
            .map_err(error::BridgeError::ConfigError)?;
        if mode == vehicle_physics::Mode::Verify {
            match physics_none::spec_file_for(
                &physics_none::ament_prefixes(),
                &vehicle_config.spec_hash,
                physics_none::BUILD_BODY,
            ) {
                Some(path) => match vehicle_physics::Physics::load(&path) {
                    Ok(p) => {
                        tracing::info!(
                            "carla_physics none (verify): a hero on the vehicle spec's physics \
                             ({}) is refused (scensim issue 247)",
                            path.display()
                        );
                        undeclared_spec = Some((p, path));
                    }
                    Err(e) => tracing::warn!(
                        "carla_physics none (verify): cannot read {} ({e}); a hero the world \
                         server put on the spec's physics goes unnoticed",
                        path.display()
                    ),
                },
                None => tracing::warn!(
                    "carla_physics none (verify): no {} for spec {:?} in the ament prefixes; a \
                     hero the world server put on the spec's physics goes unnoticed",
                    physics_none::BUILD_BODY.file_name(),
                    vehicle_config.spec_hash
                ),
            }
        }
        None
    } else {
        let file = vehicle_physics::file_for_build(std::path::Path::new(&params.carla_physics));
        let p = vehicle_physics::Physics::load(&file).map_err(error::BridgeError::ConfigError)?;
        let mode = vehicle_physics::Mode::parse(&params.carla_physics_mode)
            .map_err(error::BridgeError::ConfigError)?;
        if !vehicle_config.spec_hash.is_empty() && vehicle_config.spec_hash != p.spec_hash {
            tracing::warn!(
                "carla_physics was generated from spec {}, vehicle_config from {}: rebuild \
                 the stale one (sim_vehicle_spec)",
                &p.spec_hash[..p.spec_hash.len().min(12)],
                &vehicle_config.spec_hash[..vehicle_config.spec_hash.len().min(12)]
            );
        }
        tracing::info!(
            "carla_physics {} ({mode:?}, the {} body{}): {} for {}, {} kg",
            file.display(),
            vehicle_physics::BODY,
            if file.as_path() == std::path::Path::new(&params.carla_physics) {
                String::new()
            } else {
                format!("; the launch named {}", params.carla_physics)
            },
            &p.spec_hash[..p.spec_hash.len().min(12)],
            p.blueprint,
            p.vehicle.mass
        );
        Some((p, mode))
    };
    let pedal_lags = carla_physics
        .as_ref()
        .map(|(p, _)| pedal_lag::Lags {
            brake_dead_time: p.command_lags.brake_dead_time,
            brake_time_constant: p.command_lags.brake_time_constant,
            motor_time_constant: p.command_lags.motor_time_constant,
        })
        .unwrap_or_default();
    for name in params
        .disabled_sensors
        .split(',')
        .map(str::trim)
        .filter(|n| !n.is_empty())
    {
        if vehicle_config.sensors.remove(name).is_some() {
            tracing::info!("Sensor {name} disabled by disabled_sensors; not spawning it");
        } else {
            tracing::warn!("disabled_sensors names {name}, which vehicle_config does not define");
        }
    }
    // A GNSS on a map whose projector has no inverse (an indoor or Local map) is refused before
    // anything spawns, in aib's words (scensim issue 195)
    let map_dir = std::path::Path::new(&params.map_projector_path)
        .parent()
        .map(|d| d.display().to_string())
        .unwrap_or_default();
    for (name, def) in &vehicle_config.sensors {
        if def.sensor_type() == sensor_config::SensorType::Gnss {
            params
                .gnss_geo
                .check(&map_dir, &format!("{name}; disabled_sensors:={name}"))
                .map_err(error::BridgeError::ConfigError)?;
        }
    }

    tracing::info!(
        "Vehicle config loaded: {} sensors to spawn",
        vehicle_config.sensors.len()
    );
    for (link_name, sensor_def) in &vehicle_config.sensors {
        tracing::info!(
            "  - {} (blueprint: {}, type: {:?})",
            link_name,
            sensor_def.blueprint,
            sensor_def.sensor_type()
        );
    }

    // ========================================================================
    // CARLA connection loop: connect → spawn → run → reconnect on disconnect
    // ========================================================================
    // False when only Autoware restarted: CARLA is still healthy, so its connection is
    // kept. (The simulation clock is not tied to this connection at all; see clock.rs.)
    let mut reconnect_carla = true;
    let mut client: Option<Client> = None;

    loop {
        // === Connect to CARLA ===
        if reconnect_carla || client.is_none() {
            client = match connect_to_carla(&params, &running, &mut executor)? {
                Some(c) => Some(c),
                None => return Ok(()), // Ctrl-C during connection
            };
        }
        let client = client.as_mut().expect("client connected above");

        // === Wait for vehicle then attach sensors ===
        tracing::info!(
            "Waiting for vehicle '{}' (spawned by scenario script)...",
            params.vehicle_name
        );
        // The world handle comes back WITH the vehicle: wait_for_vehicle re-fetches it
        // every poll, so a map reload between spawns (new episode) is picked up and the
        // sensors attach into the episode the vehicle actually lives in.
        let (mut world, hero_vehicle) =
            match wait_for_vehicle(client, &params.vehicle_name, &running, &mut executor) {
                WaitOutcome::Found(w, v) => {
                    // A hero of another episode (CARLA restarted, or another town loaded)
                    // ends this process before anything is attached (roadmap 051).
                    if let Ok(id) = w.id() {
                        sim_clock.check_episode(id);
                    }
                    apply_trace::set_world(&w);
                    (w, v)
                }
                WaitOutcome::Shutdown => return Ok(()),
                WaitOutcome::Stale => {
                    reconnect_carla = true;
                    continue;
                }
            };

        if let Some((physics, mode)) = &carla_physics {
            // A hero this acb already ended the run on MAX_DRIFT_EXITS times in this episode:
            // refused, without exiting, so a respawning supervisor does not loop (each loop
            // a whole Autoware start) on a drift nothing fixes.
            let episode = world.id().unwrap_or(0);
            let drifts = drift_ledger.count(episode, hero_vehicle.id());
            if drifts >= vehicle_physics::MAX_DRIFT_EXITS {
                tracing::error!(
                    "Refusing the hero (actor {}): this bridge ended the run {drifts} times on \
                     it in episode {episode} because it lost the vehicle spec's physics \
                     mid-run (status {}, ledger {}); not attaching. A new hero (the next \
                     scenario's) or a new episode is attached again; looking again in 30 s",
                    hero_vehicle.id(),
                    vehicle_physics::PHYSICS_DRIFT_EXIT,
                    drift_ledger.path().display()
                );
                pump_ros_for(&mut executor, Duration::from_secs(30));
                continue;
            }
            let blueprint = hero_vehicle.type_id();
            // CARLA applies physics at the next tick, and under a scenario the world server
            // applies it a tick after the hero appears: the check reads again for a while
            // before refusing.
            let mut result = match vehicle_physics::wrong_blueprint(physics, &blueprint) {
                Some(why) => Err(why),
                None if *mode == vehicle_physics::Mode::Apply => {
                    vehicle_physics::apply(&mut world, &hero_vehicle, physics)
                }
                None => Ok(()),
            };
            if result.is_ok() {
                result = vehicle_physics::check(&hero_vehicle, physics, *mode);
                for _ in 0..20 {
                    if result.is_ok() {
                        break;
                    }
                    pump_ros_for(&mut executor, Duration::from_millis(500));
                    result = vehicle_physics::check(&hero_vehicle, physics, *mode);
                }
            }
            match result {
                Ok(()) => tracing::info!(
                    "The hero runs the vehicle spec's physics ({})",
                    match mode {
                        vehicle_physics::Mode::Apply => "applied",
                        vehicle_physics::Mode::Verify => "verified",
                    }
                ),
                Err(why) => {
                    tracing::error!("{why}; looking again in 5 s");
                    pump_ros_for(&mut executor, Duration::from_secs(5));
                    continue;
                }
            }
        }

        if let (None, Some((spec, path))) = (&carla_physics, &undeclared_spec) {
            // The world server applies a tick after it sees the hero: watch for as long as the
            // verify check waits for it (20 x 0.5 s).
            let episode = world.id().unwrap_or(0);
            let drifts = drift_ledger.count(episode, hero_vehicle.id());
            let mut refused = None;
            for i in 0..20 {
                if i > 0 {
                    pump_ros_for(&mut executor, Duration::from_millis(500));
                }
                match hero_vehicle.physics_control() {
                    Ok(control) => {
                        let back = vehicle_physics::read_back(&control);
                        refused = physics_none::refusal_for_build(spec, &back, path);
                        if refused.is_some() {
                            break;
                        }
                    }
                    Err(e) => tracing::warn!("read the hero's physics back: {e}"),
                }
            }
            if let Some(why) = refused {
                if drifts >= vehicle_physics::MAX_DRIFT_EXITS {
                    tracing::error!(
                        "{why}. This bridge ended the run {drifts} times on this hero (actor \
                         {}) in episode {episode}; not attaching, looking again in 30 s",
                        hero_vehicle.id()
                    );
                    pump_ros_for(&mut executor, Duration::from_secs(30));
                    continue;
                }
                let n = drift_ledger
                    .record(episode, hero_vehicle.id())
                    .unwrap_or_else(|e| {
                        tracing::warn!(
                            "Recording the exit in {}: {e}",
                            drift_ledger.path().display()
                        );
                        0
                    });
                tracing::error!(
                    "{why}. Ending the run, exit status {} (exit {n} of {} on hero {} in \
                     episode {episode}; after that a respawned bridge refuses this hero)",
                    vehicle_physics::PHYSICS_DRIFT_EXIT,
                    vehicle_physics::MAX_DRIFT_EXITS,
                    hero_vehicle.id()
                );
                before_exit();
                std::process::exit(vehicle_physics::PHYSICS_DRIFT_EXIT);
            }
        }

        tracing::info!("Attaching sensors to hero vehicle...");
        let carla_vehicle = match CarlaVehicle::new(
            &mut world,
            hero_vehicle,
            &vehicle_config,
            autoware.get_tf_buffer(),
            params.base_link_offset_x,
        ) {
            Ok(v) => v,
            Err(e) => {
                tracing::error!("Failed to attach sensors to vehicle: {e}, reconnecting in 5s...");
                pump_ros_for(&mut executor, Duration::from_secs(5));
                continue;
            }
        };

        let carla_vehicle = Arc::new(Mutex::new(carla_vehicle));
        autoware.set_vehicle(carla_vehicle.clone());

        let vehicle_guard = carla_vehicle.lock().unwrap();
        let vehicle = vehicle_guard.get_vehicle().clone();
        let vehicle_shared = Arc::new(Mutex::new(Some(vehicle.clone())));
        let vehicle_id = vehicle.id();
        // For the VelocityReport, which is the rear axle's twist like the odometry's.
        let base_link_in_actor = *vehicle_guard.base_link_in_actor();
        drop(vehicle_guard);

        tracing::info!("Sensors attached to hero vehicle successfully!");

        // This vehicle is new to Autoware: report its seating once, when Autoware's own
        // localization puts the estimate on it.
        autoware.reset_seating();

        // === Register sensors with Autoware for topic mapping ===
        tracing::info!("Registering sensors with Autoware...");
        for (link_name, sensor_type) in carla_vehicle.lock().unwrap().get_sensor_types() {
            let Some(mapped_type) = bridge_sensor_type(link_name, *sensor_type) else {
                continue;
            };

            autoware.add_sensors(mapped_type, link_name.clone());
            tracing::info!(
                "  Registered sensor '{}' (type: {:?})",
                link_name,
                sensor_type
            );
        }

        // === Create sensor bridges ===
        //
        // Each sensor stamps with its measurement's own CARLA frame time plus BASE_NS
        // (`SimClock::stamp`): the same nanoseconds as that frame's `/clock`.

        // Optional: report CARLA's actors as perception output instead of deriving them
        // from the LiDAR. Off unless asked for, and only correct with Autoware's own
        // perception disabled -- see ground_truth_objects.
        let mut ground_truth_objects = if params.publish_ground_truth_objects {
            match ground_truth_objects::GroundTruthObjectPublisher::new(
                node.clone(),
                params.vehicle_name.to_string(),
                params.ground_truth_range_m,
                params.map_origin,
            ) {
                Ok(p) => Some(p),
                Err(e) => {
                    tracing::error!("Ground-truth object publisher failed to start: {e}");
                    None
                }
            }
        } else {
            None
        };

        tracing::info!("Creating sensor bridges...");
        // scensim #148: the seed gnss_noise_seed holds now, which a run sets before its ego
        // spawns; the receiver logs it ("GNSS <frame>: ... seed N")
        let gnss_noise = params
            .gnss_noise
            .at_registration(params.gnss_noise_seed.get())
            .map_err(error::BridgeError::ConfigError)?;
        let _sensor_bridges = create_sensor_bridges(
            node.clone(),
            &carla_vehicle.lock().unwrap(),
            &autoware,
            sim_clock.clone(),
            &faults,
            &vehicle_config,
            &gnss_noise,
            &params.gnss_geo,
        )?;
        tracing::info!("Created {} sensor bridges", _sensor_bridges.len());

        // A zero-rate IMU for each IMU topic, published once when the vehicle is gone,
        // beside `VehicleControlBridge::publish_standstill`. gyro_odometer only emits a
        // twist once it holds both a vehicle twist and an IMU sample, so a standstill
        // velocity alone never reaches the EKF. Created here, at attach, so the
        // subscribers have matched them long before the one message they carry.
        let standstill_imu: Vec<(Arc<rclrs::Publisher<sensor_msgs::msg::Imu>>, String)> = autoware
            .list_imu
            .iter()
            .filter_map(|(frame, topic)| {
                node.create_publisher::<sensor_msgs::msg::Imu>(topic.as_str())
                    .map_err(|e| tracing::warn!("No standstill IMU publisher on {topic}: {e}"))
                    .ok()
                    .map(|p| (Arc::new(p), frame.clone()))
            })
            .collect();

        // === Listen for release requests from the scenario runner ===
        // It owns the vehicle's lifetime and destroys these sensors with it. Being told
        // first is the difference between a clean teardown and this client retrying four
        // dead streams at 2.6 MB/s of server log; see docs/issues/015.
        let _release_listener = if params.release_notify_endpoint.is_empty() {
            tracing::info!("Sensor release channel disabled (no endpoint configured)");
            None
        } else {
            sensor_release::SensorReleaseListener::start(
                &params.release_notify_endpoint,
                &params.release_ack_endpoint,
                carla_vehicle.clone(),
                vehicle_id,
            )
        };

        // Tells the runner when the estimate is on this vehicle, so it can hold the
        // scenario at the spawn rather than letting Autoware route from the pose the
        // previous run left behind. Shares the release channel's endpoint.
        let seated_reporter = sensor_release::SeatedReporter::connect(&params.release_ack_endpoint);
        if seated_reporter.is_none() && !params.release_ack_endpoint.is_empty() {
            tracing::warn!(
                "No seated reporter: the scenario runner will wait out its own timeout \
                 before starting each run"
            );
        }

        // === Create vehicle control bridge ===
        tracing::info!("Creating vehicle control bridge...");
        // Measured pedal maps, when both are configured and readable. A missing or broken
        // map is not fatal: the bridge falls back to the constant conversion and says so,
        // because refusing to drive at all would be a worse failure than driving coarsely.
        // "none" as well as empty: a ROS launch argument cannot carry an empty value
        // (`accel_map_path:=` is rejected as malformed), so there has to be a word for off.
        let disabled = |p: &str| p.is_empty() || p.eq_ignore_ascii_case("none");
        let longitudinal = if disabled(&params.accel_map_path) || disabled(&params.brake_map_path) {
            tracing::info!(
                "Longitudinal pedal maps not configured; using the single-constant conversion. \
                 Set accel_map_path and brake_map_path for measured response."
            );
            None
        } else {
            match longitudinal_map::LongitudinalCalibration::load(
                std::path::Path::new(&params.accel_map_path),
                std::path::Path::new(&params.brake_map_path),
            ) {
                Ok(cal) => {
                    tracing::info!(
                        "Longitudinal pedal maps loaded from {} and {}",
                        params.accel_map_path,
                        params.brake_map_path
                    );
                    Some(cal)
                }
                Err(e) => {
                    tracing::error!(
                        "Could not load the longitudinal pedal maps ({e}); falling back to the \
                         single-constant conversion, which is wrong by a factor of two at full \
                         throttle. Fix the maps or clear the parameters to silence this."
                    );
                    None
                }
            }
        };

        // Per-stage control latency, off unless a path is given.
        let control_trace = if params.control_trace_path.is_empty() {
            None
        } else {
            match control_trace::ControlTrace::create(std::path::Path::new(
                &params.control_trace_path,
            )) {
                Ok(t) => {
                    tracing::info!("Control latency trace -> {}", params.control_trace_path);
                    Some(std::sync::Arc::new(t))
                }
                Err(e) => {
                    tracing::error!(
                        "Cannot open the control trace at {}: {e}; continuing without it",
                        params.control_trace_path
                    );
                    None
                }
            }
        };

        // The pilot in lockstep (scensim #201): its own client, through which each frame's
        // control is applied synchronously, and the tick gate, joined now: every frame of this
        // vehicle session is answered.
        let mut lockstep = if params.tick_gate.is_empty() {
            None
        } else {
            let mut sync_client = Client::connect(&params.carla_address, params.carla_port, None)?;
            sync_client.set_timeout(CLIENT_RPC_TIMEOUT)?;
            tracing::info!(
                "Lockstep: the control stamped for each frame is applied before the frame is \
                 answered on the tick gate {} (waiting up to {:.0} ms; scensim #201)",
                params.tick_gate,
                params.lockstep_control_wait_ms
            );
            Some(pilot_lockstep::Session::start(
                &params.tick_gate,
                sync_client,
                params.lockstep_control_wait_ms,
                &params.lockstep_log_path,
            )?)
        };

        let vehicle_control = vehicle_control::VehicleControlBridge::new(
            node.clone(),
            vehicle_shared.clone(),
            params.report_measured_steering,
            params.steering_multiplier as f32,
            params.compensate_steering_curve,
            vehicle_control::SteerDynamics {
                rate_limit: (params.steer_rate_limit_deg_s as f32).to_radians(),
                time_constant: params.steer_time_constant_s as f32,
            },
            longitudinal,
            params.honor_emergency_cmd,
            control_trace.clone(),
            base_link_in_actor,
            control_mode.clone(),
            params.control_cmd_timeout_s,
            pedal_lags,
            lockstep
                .as_ref()
                .map(|l| (l.queue.clone(), l.client.clone())),
            faults.clone(),
        )?;
        tracing::info!("Vehicle control bridge created");

        // The same trace the control callback writes to, so command rows and loop rows share
        // one timeline and can be read against each other.
        let loop_trace = control_trace.clone();
        let mut last_loop_at = std::time::Instant::now();

        tracing::info!("=== Bridge running ===");

        // The hero kept on the vehicle spec's physics from here on (CARLA 0.9.16 resets a
        // blueprint's tires on every spawn of it; see vehicle_physics::Keeper).
        let mut physics_keeper = carla_physics
            .as_ref()
            .map(|(_, mode)| vehicle_physics::Keeper::new(*mode));

        // Reset heartbeat: the spawn retry loop may have taken a long time (e.g., if a
        // previous session left a vehicle actor blocking the spawn point). Without this
        // reset, the health check would immediately fail on the first tick.
        autoware.reset_heartbeat();

        // Main loop timing: 20 Hz, so a 50 ms tick timeout.
        //
        // This value is deliberately not configurable. It was worth a parameter back when a
        // timeout meant "CARLA is gone", because then it set how long a paused simulation
        // could pause before being declared dead -- and 150 ms was far too short, since SSv2
        // routinely pauses for Autoware's initialize_duration of 120 s. Now that a timeout
        // classifies as TickOutcome::Idle and only transport errors count toward the
        // reconnect counter, the timeout no longer decides anything: it only sets how
        // promptly a new frame is noticed, and how often the idle log ticks over.
        //
        // 50 ms is chosen against the frames it waits for. CARLA runs at a 100 ms step in
        // this workspace, so polling twice per step notices a frame without busy-waiting,
        // and the residual latency it can add is half a poll -- 25 ms against a 100 ms
        // frame. A knob here would let someone tune a number that no longer affects
        // robustness, which is how a parameter becomes a trap.
        const LOOP_RATE_HZ: u64 = 20;
        let loop_duration = Duration::from_millis(1000 / LOOP_RATE_HZ);

        // Consecutive *transport* failures. A tick timeout is not one of these -- see
        // TickOutcome.
        let mut consecutive_failures: u32 = 0;
        const MAX_CONSECUTIVE_FAILURES: u32 = 3;

        // Consecutive ticks with no frame. Only used to rate-limit the log; a paused
        // simulation is a normal state that can last minutes.
        let mut idle_ticks: u64 = 0;
        // The stamp of the last frame published, for the despawn standstill samples.
        let mut last_frame_stamp: Option<builtin_interfaces::msg::Time> = None;
        /// Roughly one loop period each, so this is ~2s of silence before the first note.
        const IDLE_TICKS_BEFORE_FIRST_LOG: u64 = 40;
        /// After that, roughly every 30s at a 50ms loop.
        const IDLE_TICK_LOG_INTERVAL: u64 = 600;
        /// How often to ask the server whether the vehicle still exists while no frames
        /// are arriving. ~0.5s at a 50ms loop.
        ///
        /// This interval is the width of the error storm in docs/issues/015: from the
        /// moment the scenario runner destroys our sensors until we notice and drop the
        /// connection, the server logs "Invalid session" at ~2.6 MB/s. Profiling a run
        /// showed exactly that shape -- a burst at each teardown, zero in between -- so
        /// the interval is the whole cost. At 2s it was ~10 MB and ~400k lines per run;
        /// 0.5s quarters it. One `get_actors` RPC per half second while paused is
        /// cheaper than the log it prevents.
        const IDLE_TICKS_BETWEEN_ACTOR_CHECKS: u64 = 10;

        /// How often the main loop reports its frame counts while frames are arriving.
        const STATUS_LOG_INTERVAL: Duration = Duration::from_secs(30);
        let mut last_status_log = std::time::Instant::now();

        // Follow frames through an `on_tick` callback from here on. Registered as late as
        // possible so the first drain does not count the frames spent attaching sensors as
        // skipped. Failing to register means the world handle is unusable: treat it as a
        // lost connection.
        let mut follower = match tick_follower::TickFollower::new(&world) {
            Ok(f) => Some(f),
            Err(e) => {
                tracing::error!("Cannot register the CARLA on_tick callback: {e}; reconnecting");
                None
            }
        };

        // === Main Loop ===
        let exit_reason = loop {
            if !running.load(Ordering::SeqCst) {
                break SessionExit::Shutdown;
            }
            let Some(follower) = follower.as_mut() else {
                break SessionExit::CarlaLost;
            };

            let loop_start = std::time::Instant::now();

            // One-shot, as soon as the estimate settles onto this vehicle.
            if autoware.take_seated() {
                if let Some(reporter) = &seated_reporter {
                    reporter.report(vehicle_id);
                }
            }

            // Check Autoware health
            autoware.health_check();
            if !autoware.is_alive() {
                tracing::warn!("Autoware connection lost! Cleaning up...");
                if let Err(e) = carla_vehicle.lock().unwrap().cleanup() {
                    tracing::warn!("Cleanup failed: {e}");
                }
                tracing::info!("Cleanup complete. Waiting for Autoware to restart...");

                loop {
                    executor
                        .spin(rclrs::SpinOptions::spin_once().timeout(Duration::from_millis(100)));

                    if autoware.is_alive() {
                        tracing::info!("Autoware reconnected!");
                        break;
                    }
                    if !running.load(Ordering::SeqCst) {
                        tracing::info!("Shutdown requested during Autoware wait");
                        return Ok(());
                    }
                }

                // Rebuild against whatever vehicle exists now. Sensors were destroyed by the
                // cleanup above, and the scenario owns the vehicle, so it may be the same
                // actor or a fresh one -- either way the bridges must be built again from
                // the current world rather than reused.
                tracing::info!("Rebuilding sensors and bridges for the reconnected Autoware");
                break SessionExit::AutowareRestarted;
            }

            // Wait for the next CARLA frame. A frame that did not arrive is `Ok(None)`,
            // not an error -- see carla_tick.
            let mut idle = |idle_ticks: &mut u64| {
                // The simulation is paused, not broken, or waits on a service acb serves
                // (a fault request): serve ROS, then log at a decreasing rate so a 120s
                // Autoware startup does not bury everything else.
                frameless_pass(idle_ticks, &mut |slice| {
                    executor.spin(rclrs::SpinOptions::default().timeout(slice));
                });
                if *idle_ticks == IDLE_TICKS_BEFORE_FIRST_LOG
                    || (*idle_ticks > IDLE_TICKS_BEFORE_FIRST_LOG
                        && idle_ticks.is_multiple_of(IDLE_TICK_LOG_INTERVAL))
                {
                    tracing::info!(
                        "No CARLA frame for {:.0}s; the simulation is paused (waiting for \
                         the scenario to advance frames)",
                        *idle_ticks as f64 * loop_duration.as_secs_f64()
                    );
                }
            };

            let snapshot = match carla_tick(follower, loop_duration) {
                Ok(Some(snapshot)) => {
                    consecutive_failures = 0;
                    idle_ticks = 0;
                    if last_status_log.elapsed() >= STATUS_LOG_INTERVAL {
                        tracing::info!(
                            "CARLA frames this session: {} processed, frames_skipped={} \
                             (newest frame {})",
                            follower.frames_processed(),
                            follower.frames_skipped(),
                            snapshot.frame()
                        );
                        last_status_log = std::time::Instant::now();
                    }
                    snapshot
                }
                Ok(None) => {
                    idle(&mut idle_ticks);

                    // A paused simulation sends no frames, but the server still answers
                    // RPCs -- so "no frame" is not the same as "no information". Ask it
                    // directly, every few seconds, whether the vehicle is still there.
                    //
                    // Without this the despawn is not noticed until the *next* run's
                    // first frame, which between scenario runs can be minutes away: the
                    // bridge sits holding sensors for an actor that is long gone, and its
                    // status topics stay silent for reasons no log line explains.
                    //
                    // This is a promptness fix, not a fix for the orphaned-stream error
                    // storm in docs/issues/015. That was the hypothesis; it was measured
                    // and it was wrong -- with the ego despawned and both clients idle,
                    // the server emits nothing at all (0 B/s). The storm grows *during*
                    // runs, not in the gap between them.
                    if idle_ticks.is_multiple_of(IDLE_TICKS_BETWEEN_ACTOR_CHECKS)
                        && !actor_still_exists(&world, vehicle_id)
                    {
                        tracing::info!(
                            "Vehicle '{}' (actor {vehicle_id}) is gone while the simulation \
                             is paused; releasing sensors now rather than waiting for a \
                             frame that may be minutes away",
                            params.vehicle_name
                        );
                        break SessionExit::VehicleLost;
                    }
                    continue;
                }
                Err(e) => match classify_tick_error(&e) {
                    TickOutcome::Idle => {
                        idle(&mut idle_ticks);
                        continue;
                    }
                    TickOutcome::ConnectionLost => {
                        consecutive_failures += 1;
                        if consecutive_failures >= MAX_CONSECUTIVE_FAILURES {
                            tracing::error!(
                                "CARLA disconnected ({consecutive_failures} consecutive \
                                 transport failures, last error: {e}), will reconnect..."
                            );
                            break SessionExit::CarlaLost;
                        }
                        tracing::warn!(
                            "CARLA transport error \
                             ({consecutive_failures}/{MAX_CONSECUTIVE_FAILURES}): {e}, retrying..."
                        );
                        std::thread::sleep(Duration::from_secs(1));
                        continue;
                    }
                },
            };

            // The scenario runner owns the vehicle and despawns it when a scenario ends.
            // Sensors die with the actor, so continuing to run against a destroyed
            // vehicle publishes nothing and permanently wedges the stack (every scenario
            // rerun used to require a full ego-stack restart because of this). Checked
            // only after a successful tick: during a pause the client's episode view is
            // stale, and a transport error already has its own exit path above.
            // Ask the *server* whether the actor still exists, rather than the handle.
            // libcarla's Actor::IsAlive() is a client-side flag that only flips when this
            // client destroys the actor -- and this bridge never destroys the vehicle, the
            // scenario runner does, from its own client. So `is_alive()` answered true
            // forever: the session never ended, the sensor publishers stayed up with no
            // CARLA data behind them, and the ego's Autoware ran on nothing. Its
            // diagnostics showed the shape of it -- localization scan-matching, perception
            // pointcloud rate and planning trajectory rate all ERROR, so
            // /system/operation_mode/availability said autonomous=False and the state
            // machine sat in PLANNING until the scenario timed out.
            // The snapshot the tick returned is the server's actor list for the frame that
            // just arrived. `World::snapshot()` is NOT a substitute -- it answers from the
            // client's cached episode state, so a paused simulation keeps handing back the
            // last frame with every actor still in it. Neither is `World::GetActor` nor
            // `Actor::IsAlive`: both can answer from the client's own registry and keep
            // reporting an actor this client remembers but the server destroyed.
            if !snapshot.contains(vehicle_id) {
                tracing::info!(
                    "Vehicle '{}' (actor {vehicle_id}) is gone from the world; releasing \
                     sensors and waiting for the next spawn",
                    params.vehicle_name
                );
                break SessionExit::VehicleLost;
            }

            // Everything this frame publishes carries the frame's own CARLA time plus BASE_NS
            // -- the value of its `/clock`, to the nanosecond -- never the node clock, which
            // is that `/clock` echoed back a frame late (roadmap 015). A frame of another
            // episode ends this process first (roadmap 051).
            sim_clock.check_episode(snapshot.id());
            let stamp = sim_clock.stamp(snapshot.timestamp().elapsed_seconds);
            // The frame the commands this iteration drains are sent after (issue 135).
            apply_trace::observe(snapshot.frame() as u64);

            if let (Some(keeper), Some((physics, mode))) = (physics_keeper.as_mut(), &carla_physics)
            {
                let highest = snapshot
                    .actor_snapshots()
                    .map(|a| a.id())
                    .max()
                    .unwrap_or(0);
                match keeper.frame(
                    highest,
                    || vehicle_physics::check(&vehicle, physics, *mode),
                    || vehicle_physics::apply(&mut world, &vehicle, physics),
                ) {
                    vehicle_physics::Kept::Quiet
                    | vehicle_physics::Kept::Runs
                    | vehicle_physics::Kept::Waiting => {}
                    vehicle_physics::Kept::Reapplied(off) => tracing::info!(
                        "The hero lost the vehicle spec's physics when an actor up to id \
                         {highest} spawned and has it back ({}): {off}",
                        match mode {
                            vehicle_physics::Mode::Apply => "re-applied",
                            vehicle_physics::Mode::Verify => "the world server re-applied it",
                        }
                    ),
                    vehicle_physics::Kept::Off(why) => {
                        // The run is not on the spec's car: end it (the stack ends with acb).
                        let episode = snapshot.id();
                        let n = drift_ledger
                            .record(episode, vehicle_id)
                            .unwrap_or_else(|e| {
                                tracing::warn!(
                                    "Cannot record the drift exit in {}: {e}",
                                    drift_ledger.path().display()
                                );
                                0
                            });
                        tracing::error!(
                            "Physics drift: {why} ({} frames after an actor up to id {highest} \
                             spawned{}). This run is not on the spec's car: ending it, exit \
                             status {} (drift exit {n} of {} on hero {vehicle_id} in episode \
                             {episode}; after that a respawned bridge refuses this hero)",
                            vehicle_physics::GRACE_FRAMES,
                            match mode {
                                vehicle_physics::Mode::Apply =>
                                    "; re-applying every frame did not take",
                                vehicle_physics::Mode::Verify =>
                                    "; the world server did not put it back",
                            },
                            vehicle_physics::PHYSICS_DRIFT_EXIT,
                            vehicle_physics::MAX_DRIFT_EXITS
                        );
                        // Our sensors first: the hero outlives us, and a respawned bridge
                        // attaches its own.
                        if let Err(e) = carla_vehicle.lock().unwrap().cleanup() {
                            tracing::warn!("Sensor cleanup before the drift exit failed: {e}");
                        }
                        before_exit();
                        std::process::exit(vehicle_physics::PHYSICS_DRIFT_EXIT);
                    }
                }
            }

            // Spin executor to process ROS callbacks (subscriptions).
            //
            // Drain the ready callbacks, rather than one per iteration.
            //
            // `spin_once` sets `only_next_available_work`, so each pass through this loop ran
            // exactly one callback. Measured over 3500 iterations the loop turns at 13.9 Hz
            // (median period 71.8 ms), which is a drain capacity of 13.9 callbacks a second.
            // Control commands alone arrive at 10 Hz -- vehicle_cmd_gate's `update_rate` --
            // leaving 3.9 a second for the gear, turn indicator, hazard light and emergency
            // subscriptions combined. The emergency topic alone was measured at 4.9 Hz, so
            // the margin was already negative on paper, and anything queued behind a control
            // command delays it by a whole iteration.
            //
            // What that costs was then measured end to end. Against a 19.3 Hz command
            // stream the bridge applied only 13.5 Hz of it -- 30% never reached CARLA -- and
            // what did arrive was a median of 500 ms stale, a standing backlog of about nine
            // command periods. A managed ego publishes 11.2 Hz, stays under the ceiling, and
            // shows 93% applied at zero median staleness. That difference is the whole of
            // the 3x longitudinal tracking gap between the two modes.
            //
            // So take all the ready work, with a SHORT bound. `SpinOptions::default()` was
            // tried once before and rejected, but at a 10 ms timeout: rclrs 0.7 waits out
            // the whole timeout rather than returning on an empty queue, so an idle pump
            // cost 10.68 ms at the median and the loop fell to 12.7 Hz. The waiting was the
            // problem, not the draining. At 1 ms an idle pump costs 1 ms against a loop
            // period of ~82 ms, and a busy one returns with the queue emptied.
            //
            // Draining is right rather than merely cheaper: only the newest command means
            // anything to an actuator, so a backlog is not work to get through, it is work
            // to discard. Consuming one per iteration keeps the stale ones and applies them
            // in order, which is the worst of both.
            // Commands drained by this spin are stamped with this frame (command watchdog).
            vehicle_control.set_frame_time(&stamp);
            let spin_start = std::time::Instant::now();
            executor.spin(rclrs::SpinOptions::default().timeout(Duration::from_millis(1)));
            if let Some(t) = &loop_trace {
                let now = std::time::Instant::now();
                t.record_loop(
                    now.duration_since(last_loop_at),
                    now.duration_since(spin_start),
                );
                last_loop_at = now;
            }

            // A fault's window edge on a frame no command came for (scensim #370)
            if let Err(e) = vehicle_control.resend_at_fault_edge(&faults) {
                tracing::warn!("Resend at a fault's window edge failed: {e}");
            }

            // Main tick: ground truth publishing
            if let Err(e) = autoware.tick(&stamp) {
                tracing::warn!("Autoware tick failed: {}", e);
            }

            if let Some(ref mut gt) = ground_truth_objects {
                if let Err(e) = gt.publish(&world, &snapshot, &stamp) {
                    tracing::warn!("Failed to publish ground-truth objects: {e}");
                }
            }

            // Sensor faults (scensim #198): the gate's clock, and the faults that ended
            fault_service.on_frame(fault_gate::stamp_ns(&stamp));

            // Publish vehicle status (velocity, steering, control mode)
            if let Err(e) = vehicle_control.publish_status(&stamp, &faults) {
                tracing::warn!("Failed to publish vehicle status: {e}");
            }

            // Autoware silent past control_cmd_timeout_s: brake to a stop (docs/issues/024)
            if let Err(e) = vehicle_control.watch_commands() {
                tracing::warn!("Command watchdog failed this frame: {e}");
            }

            // MANUAL (allow_manual:=true, a takeover accepted): the scripted driver
            if let Err(e) = vehicle_control.drive_manual(&world) {
                tracing::warn!("Manual driver failed this frame: {e}");
            }
            let frame_stamp_ns = pilot_lockstep::stamp_ns(&stamp);
            last_frame_stamp = Some(stamp);

            // The pilot in lockstep (scensim #201): this frame's control, applied before the
            // frame is answered on the tick gate, which holds the next tick until then.
            if let Some(ls) = lockstep.as_mut() {
                let queue = ls.queue.clone();
                let bound = ls.bound;
                let answer = {
                    let mut port = LockstepPort {
                        executor: &mut executor,
                        control: &vehicle_control,
                        session: &*ls,
                    };
                    pilot_lockstep::answer_frame(
                        &mut port,
                        &queue,
                        snapshot.frame() as u64,
                        frame_stamp_ns,
                        bound,
                    )
                };
                match answer {
                    Ok(a) => ls.record(&a),
                    Err(e) => tracing::warn!("Lockstep answer failed this frame: {e}"),
                }
            }

            // Rate limiting
            let next_iteration = loop_start + loop_duration;
            let now = std::time::Instant::now();
            if next_iteration > now {
                std::thread::sleep(next_iteration - now);
            }
        };

        // The vehicle is gone: leave Autoware believing it stopped, not still moving at
        // its last speed. See `VehicleControlBridge::publish_standstill`.
        //
        // Several pairs, not one: the EKF blends each twist in with a gain of about a
        // half, so a single zero sample measured only halved the carried speed (3.3 to
        // 1.7 m/s) and the pose-instability ERROR at the next scenario's first tick
        // remained. gyro_odometer turns each (velocity, IMU) pair into one twist only if
        // it has processed the previous pair, hence the short pause between pairs.
        //
        // Stamped with the last frame time seen: the vehicle's last instant. Skipped if no
        // frame was ever published for it.
        if let (SessionExit::VehicleLost, Some(stamp)) = (exit_reason, last_frame_stamp.clone()) {
            const STANDSTILL_SAMPLES: usize = 8;
            let stamp_sec = f64::from(stamp.sec) + f64::from(stamp.nanosec) / 1e9;
            let mut failed = None;
            for _ in 0..STANDSTILL_SAMPLES {
                for (publisher, frame) in &standstill_imu {
                    let msg = sensor_msgs::msg::Imu {
                        header: std_msgs::msg::Header {
                            stamp: stamp.clone(),
                            frame_id: frame.clone(),
                        },
                        // Identity, flagged unknown (covariance[0] = -1, REP 145): nothing
                        // downstream of gyro_odometer reads the orientation.
                        orientation: geometry_msgs::msg::Quaternion {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                            w: 1.0,
                        },
                        orientation_covariance: [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        angular_velocity: geometry_msgs::msg::Vector3 {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                        },
                        angular_velocity_covariance: [0.0; 9],
                        // At rest an accelerometer reads gravity, as the CARLA IMU does.
                        linear_acceleration: geometry_msgs::msg::Vector3 {
                            x: 0.0,
                            y: 0.0,
                            z: 9.81,
                        },
                        linear_acceleration_covariance: [0.0; 9],
                    };
                    if let Err(e) = publisher.publish(&msg) {
                        failed = Some(format!("IMU: {e}"));
                    }
                }
                if let Err(e) = vehicle_control.publish_standstill(&stamp) {
                    failed = Some(format!("velocity: {e}"));
                }
                pump_ros_for(&mut executor, Duration::from_millis(20));
            }
            match failed {
                None => tracing::info!(
                    "Reported the departed vehicle at rest ({STANDSTILL_SAMPLES} velocity and \
                     IMU samples on {} IMU topic(s)) at t={stamp_sec:.3}, so Autoware does not \
                     carry its last speed into the next scenario",
                    standstill_imu.len()
                ),
                Some(e) => tracing::warn!("Could not publish the standstill samples ({e})"),
            }
        }

        // Unregister the frame callback before the world handle goes away. Its counts are
        // the session's last word on whether the loop kept up.
        if let Some(f) = follower.take() {
            tracing::info!(
                "Frame follower stopped: {} frames processed, frames_skipped={}",
                f.frames_processed(),
                f.frames_skipped()
            );
        }

        // Clean up old vehicle before reconnecting or exiting
        tracing::info!("Cleaning up CARLA actors...");
        // Best-effort cleanup: CARLA may already be gone
        if let Err(e) = carla_vehicle.lock().unwrap().cleanup() {
            tracing::warn!("Cleanup failed (CARLA may be gone): {e}");
        }

        // Clear vehicle reference so stale pointers aren't used
        vehicle_shared.lock().unwrap().take();

        // And drop the coordinator's copy. `Autoware` outlives this loop, so its
        // `Arc<Mutex<CarlaVehicle>>` -- which holds a `Vehicle`, hence the episode, hence
        // the *client* -- would otherwise keep the old connection alive across a
        // reconnect, streaming sessions and all. See docs/issues/015.
        autoware.clear_vehicle();

        match exit_reason {
            SessionExit::Shutdown => {
                tracing::info!("Bridge shutdown complete");
                return Ok(());
            }
            SessionExit::CarlaLost => {
                tracing::info!("Attempting to reconnect to CARLA...");
                reconnect_carla = true;
            }
            SessionExit::AutowareRestarted => {
                // CARLA is healthy, so the connection is kept.
                tracing::info!("Rebuilding for the restarted Autoware; CARLA connection kept");
                reconnect_carla = false;
            }
            SessionExit::VehicleLost => {
                // Reconnect, even though CARLA is perfectly healthy.
                //
                // The scenario runner destroys the ego *and its children*, so this
                // bridge's sensors are destroyed underneath it while it is still
                // listening to their streams. There is no way to unsubscribe afterwards:
                // `Sensor::stop()` on a destroyed actor fails ("close: Bad file
                // descriptor"), and the listening client then retries the dead stream
                // forever. Measured against a plain two-client reproducer, the server
                // answers those retries at ~48,000 "Invalid session: no stream available
                // with id N" per second -- 2.6 MB/s of log -- until the server
                // segfaults. Killing the listening client drops the rate to zero
                // instantly; nothing else does.
                //
                // Dropping the connection is the only lever this side owns. It was
                // already the accidental cure: wait_for_vehicle reconnects after
                // WAIT_RECONNECT_INTERVAL, so a long idle gap self-healed after 60 s
                // while back-to-back scenario runs never got that far. Do it at once
                // instead. Reconnecting with nothing attached costs a few hundred ms.
                //
                // The real fix is ordering -- the listener must stop() before the owner
                // destroys -- and that needs the two processes to agree. See
                // docs/issues/015.
                tracing::info!(
                    "Waiting for the next vehicle spawn; reconnecting to CARLA to drop \
                     the sensor streams the scenario runner destroyed underneath us"
                );
                reconnect_carla = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use carla::{CarlaError, ConnectionError};

    fn timeout_error() -> CarlaError {
        CarlaError::Connection(ConnectionError::Timeout {
            operation: "wait_for_tick".to_string(),
            duration: Duration::from_millis(50),
            source: None,
        })
    }

    fn disconnected_error() -> CarlaError {
        CarlaError::Connection(ConnectionError::Disconnected {
            reason: "socket closed".to_string(),
            source: None,
        })
    }

    /// A pass without a new CARLA frame serves ROS once, in one short slice (scensim #361). A
    /// fault request blocks the scenario's step, so the world sends no frame until acb answers;
    /// a frame-less pass that does not spin answers only after the caller has given up.
    #[test]
    fn a_frameless_pass_serves_ros_once_in_a_short_slice() {
        let mut ticks = 0;
        let mut polls = Vec::new();
        for _ in 0..3 {
            frameless_pass(&mut ticks, &mut |slice| polls.push(slice));
        }
        assert_eq!(ticks, 3);
        assert_eq!(polls.len(), 3);
        assert!(polls
            .iter()
            .all(|s| *s > Duration::ZERO && *s <= Duration::from_millis(5)));
    }

    /// The idle pump spins in bounded slices and stops at its deadline: a wait with no
    /// vehicle keeps serving `/control/control_mode_request` without overrunning the wait.
    #[test]
    fn idle_spin_slices_are_bounded_and_end_at_the_deadline() {
        let max = Duration::from_millis(100);
        assert_eq!(idle_spin_slice(Duration::from_secs(5), max), Some(max));
        assert_eq!(
            idle_spin_slice(Duration::from_millis(30), max),
            Some(Duration::from_millis(30))
        );
        assert_eq!(idle_spin_slice(max, max), Some(max));
        assert_eq!(idle_spin_slice(Duration::ZERO, max), None);
    }

    /// A 1 s pump is ten slices of 100 ms, not one long blocking spin.
    #[test]
    fn a_one_second_pump_takes_ten_slices() {
        let mut remaining = Duration::from_secs(1);
        let mut slices = 0;
        while let Some(slice) = idle_spin_slice(remaining, IDLE_SPIN_SLICE) {
            assert!(slice <= IDLE_SPIN_SLICE);
            remaining -= slice;
            slices += 1;
        }
        assert_eq!(slices, 10);
    }

    /// Regression guard for gap 8. Whoever owns the tick pauses between frames routinely --
    /// Autoware startup alone can run to 120s with no frame sent. Treating that as
    /// disconnection tore down a healthy bridge.
    #[test]
    fn a_tick_timeout_is_not_a_disconnect() {
        assert_eq!(classify_tick_error(&timeout_error()), TickOutcome::Idle);
    }

    #[test]
    fn a_lost_connection_is_a_disconnect() {
        assert_eq!(
            classify_tick_error(&disconnected_error()),
            TickOutcome::ConnectionLost
        );
    }

    /// Anything that is not an explicit timeout leaves the world handle unusable, so it must
    /// count toward reconnection rather than being mistaken for an idle simulation.
    #[test]
    fn other_errors_count_as_connection_loss() {
        let internal = CarlaError::Internal(carla::InternalError::FfiError {
            message: "snapshot failed".to_string(),
            source: None,
        });
        assert_eq!(classify_tick_error(&internal), TickOutcome::ConnectionLost);
    }
}
