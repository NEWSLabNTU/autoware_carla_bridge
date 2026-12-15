use std::{collections::HashMap, sync::Arc};

use carla::client::ActorBase;
use rclrs::IntoPrimitiveOptions;

use crate::{
    autoware_detection::AutowareDetector,
    bridge::sensor_bridge::SensorType,
    carla_vehicle::CarlaVehicle,
    coordinate_conversion,
    error::{BridgeError, Result},
    tf_bridge::TFBuffer,
};
use std::sync::Mutex;

/// The pose estimator's output topic, which Autoware's EKF fuses (NDT's, under the profile's
/// `ndt:=none` empty): where `truth_pose_estimate` puts the true pose (scensim issue 195; aib's
/// `ground_truth.pose_estimate` publishes on the same topic).
pub const POSE_ESTIMATE_TOPIC: &str = "/localization/pose_estimator/pose_with_covariance";

/// The covariance the true pose is published with: position m^2 and angle rad^2 on the
/// diagonal, aib's `ground_truth.covariance` defaults, so both simulators weigh it alike.
pub const TRUTH_POSE_COVARIANCE: [f64; 2] = [0.01, 0.0003];

/// The true base_link pose in the map as the pose estimator's message (scensim issue 195):
/// `orientation` is (w, x, y, z), as the ground truth's.
pub fn truth_pose_estimate_msg(
    timestamp: &builtin_interfaces::msg::Time,
    position: &[f64; 3],
    orientation: &[f64; 4],
) -> geometry_msgs::msg::PoseWithCovarianceStamped {
    let mut msg = geometry_msgs::msg::PoseWithCovarianceStamped::default();
    msg.header.stamp = timestamp.clone();
    msg.header.frame_id = "map".to_string();
    let p = &mut msg.pose.pose;
    p.position.x = position[0];
    p.position.y = position[1];
    p.position.z = position[2];
    p.orientation.w = orientation[0];
    p.orientation.x = orientation[1];
    p.orientation.y = orientation[2];
    p.orientation.z = orientation[3];
    for i in 0..6 {
        msg.pose.covariance[i * 7] = TRUTH_POSE_COVARIANCE[usize::from(i >= 3)];
    }
    msg
}

/// Whether Autoware's estimate has been seen on the vehicle this bridge drives.
///
/// The scenario runner holds a run at the spawn until it hears this (docs/issues/022). The
/// estimate gets there by Autoware's own localization: its automatic initializer from the
/// GNSS, then NDT. This bridge used to also publish the true pose on `/initialpose` when it
/// attached (`seed_localization_on_attach`), which put an estimate on the car that no real
/// car could have; scensim issue 195 (A6) retired it, and the parameter is refused by name.
struct Seating {
    /// Seen and not yet collected by `take_seated`.
    seated: bool,
    /// Already reported for this vehicle, so it is announced once.
    reported: bool,
}

/// How close the EKF estimate must come to the vehicle's true pose to count as on it.
/// Generous: what this has to distinguish is a converged estimate from one stranded at the
/// previous run's goal, measured at 95 m.
const SEATED_TOLERANCE_M: f64 = 5.0;

/// How old the last `/localization/kinematic_state` may be and still count as the current
/// estimate. The topic runs at tens of hertz when localization is alive, so this is
/// generous; what it has to exclude is the previous run's final message, which is minutes
/// old and otherwise looks exactly like a live estimate in the wrong place.
const ESTIMATE_STALE_AFTER: std::time::Duration = std::time::Duration::from_secs(2);

/// Main Autoware ROS communication coordinator
///
/// Manages Autoware detection, ROS topic names, sensor configurations,
/// and coordinate transforms. This is the central hub for all Autoware-related
/// ROS communication.
pub struct Autoware {
    // === ROS Infrastructure ===
    /// ROS node handle
    /// NOTE: Kept for future use in creating additional ROS resources dynamically
    #[allow(dead_code)]
    node: rclrs::Node,

    // === Autoware Detection and Configuration ===
    /// Autoware instance detector (monitors /robot_description)
    detector: AutowareDetector,

    /// TF buffer for sensor transforms
    tf_buffer: TFBuffer,

    // === Pose Publishing Configuration ===
    /// Whether to publish the true pose as the pose estimator's output (scensim issue 195's
    /// `direct_localization`, a debug option). Ground truth is always published to
    /// /carla/ground_truth/* for debug/evaluation.
    truth_pose_estimate: bool,

    /// CARLA vehicle reference for getting ground truth pose
    vehicle: Option<Arc<Mutex<CarlaVehicle>>>,

    // === Ground Truth Publishers (Always Active) ===
    /// Publisher for ground truth pose (always published for debug/evaluation)
    /// Following AWSIM convention - we provide sensor data and let Autoware's
    /// localization compute the pose. This is always published for debugging/evaluation.
    pub_ground_truth: Arc<rclrs::Publisher<nav_msgs::msg::Odometry>>,

    /// Publisher for ground truth TF transforms (always published for debug/evaluation)
    pub_ground_truth_tf: Arc<rclrs::Publisher<tf2_msgs::msg::TFMessage>>,

    // === The true pose as the pose estimate (optional; scensim issue 195) ===
    /// Publisher of the true pose on POSE_ESTIMATE_TOPIC, when `truth_pose_estimate`
    pub_pose_estimate: Option<Arc<rclrs::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>>>,

    /// Whether the estimate has been seen on this vehicle (`take_seated`).
    seating: Mutex<Seating>,

    // Vehicle status is published by `vehicle_control.rs`, not here.
    //
    // This struct used to create publishers for vehicle/status/{actuation,steering,gear,
    // control_mode,turn_indicators,hazard_lights} and never publish to any of them. They
    // still advertised those topics on the ROS graph, and they targeted exactly the topics
    // vehicle_control owns -- so wiring them up would have put two publishers on one topic
    // inside a single process, the same class of bug as the /clock regression (invariant 4).
    // Removed rather than left as a trap. See docs/roadmap/011-robustness.md.

    // Vehicle commands are subscribed by `vehicle_control.rs`, not here.
    //
    // This struct used to subscribe to control/command/{actuation_cmd, gear_cmd,
    // turn_indicators_cmd, hazard_lights_cmd} and control/current_gate_mode, store each
    // in an `ArcSwap`, and never read any of them -- so the gear command and the light
    // commands looked wired while the vehicle never shifted and never blinked. They are
    // handled for real in `vehicle_control.rs` now; see docs/issues/004 and 005.

    // === Initial Pose (Modern Autoware API) ===
    /// Initial pose for vehicle spawning (from modern Autoware localization API)
    /// Set from /localization/kinematic_state when initialization_state becomes 3
    initial_pose: Arc<Mutex<Option<nalgebra::Isometry3<f32>>>>,
    /// Map-frame position of CARLA's world origin (`map_origin_path`).
    map_origin: crate::coordinate_conversion::MapOrigin,

    // === Localization State Monitoring ===
    /// Localization initialization state (from /localization/initialization_state)
    /// State values: 0=UNKNOWN, 1=UNINITIALIZED, 2=INITIALIZING, 3=INITIALIZED
    /// NOTE: Updated by callback, reserved for future Phase 4+ features
    #[allow(dead_code)]
    localization_init_state: Arc<Mutex<u16>>,

    /// Current kinematic state from localization (from /localization/kinematic_state)
    /// NOTE: Updated by callback, reserved for future Phase 4+ features
    #[allow(dead_code)]
    localization_kinematic_state: Arc<Mutex<Option<nav_msgs::msg::Odometry>>>,

    /// When the last `/localization/kinematic_state` arrived. Held separately from the
    /// message because the message alone cannot say whether it is still being published:
    /// the last one from a previous run stays readable forever, and reading it as the
    /// current estimate makes a topic that has gone quiet indistinguishable from an
    /// estimate that is 95 m away.
    localization_state_received_at: Arc<Mutex<Option<std::time::Instant>>>,

    /// Subscription to /localization/initialization_state (kept alive)
    _localization_init_state_sub:
        Arc<rclrs::Subscription<autoware_adapi_v1_msgs::msg::LocalizationInitializationState>>,

    /// Subscription to /localization/kinematic_state (kept alive)
    _localization_kinematic_state_sub: Arc<rclrs::Subscription<nav_msgs::msg::Odometry>>,

    // Sensor publish topic (dynamically built from sensor names)
    pub list_image_raw: HashMap<String, String>,
    pub list_camera_info: HashMap<String, String>,
    pub list_lidar: HashMap<String, String>,
    pub list_lidar_semantics: HashMap<String, String>,
    pub list_gnss: HashMap<String, String>,
    pub list_radar: HashMap<String, String>,
    pub list_imu: HashMap<String, String>,
}

impl Autoware {
    /// Create new Autoware instance with ROS node
    ///
    /// Initializes AutowareDetector to monitor for Autoware instances,
    /// creates TFBuffer for transform management, and sets up standard
    /// Autoware topic names. Does NOT wait for Autoware detection -
    /// call `wait_for_detection()` for that.
    ///
    /// After creation, call `set_vehicle()` to enable ground truth publishing.
    ///
    /// # Arguments
    /// * `node` - ROS node handle for subscriptions and publishers
    /// * `truth_pose_estimate` - Whether to publish the true pose on the pose estimator's
    ///   topic (POSE_ESTIMATE_TOPIC), for an autopilot run without its own estimator.
    ///   Ground truth is always published to /carla/ground_truth/*
    ///
    /// # Returns
    /// Result containing Autoware instance or error
    pub fn new(
        node: rclrs::Node,
        truth_pose_estimate: bool,
        map_origin: crate::coordinate_conversion::MapOrigin,
    ) -> Result<Self> {
        tracing::info!("Initializing Autoware coordinator...");
        tracing::info!(
            "The true pose as the pose estimate: {}",
            if truth_pose_estimate {
                "enabled"
            } else {
                "disabled"
            }
        );

        // Create AutowareDetector (monitors /robot_description)
        // NOTE: /robot_description is a latched topic published once at startup.
        // Health timeout must be effectively infinite since there's no continuous heartbeat.
        // Using Duration::MAX disables the health check (robot_description only arrives once).
        let detector = AutowareDetector::new(
            node.clone(),
            None,                           // detection_timeout: use default (60s)
            Some(std::time::Duration::MAX), // health_timeout: effectively infinite (latched topic)
        )?;

        // Create TFBuffer (subscribes to /tf_static)
        let tf_buffer = TFBuffer::new(node.clone())?;

        // Create ground truth publishers (always published for debug/evaluation)
        // Following AWSIM convention: we provide sensor data and let Autoware's localization
        // compute the pose. Ground truth is always published for debugging and evaluation.
        let pub_ground_truth =
            Arc::new(node.create_publisher::<nav_msgs::msg::Odometry>(
                "/carla/ground_truth/odom".reliable(),
            )?);

        let pub_ground_truth_tf = Arc::new(
            node.create_publisher::<tf2_msgs::msg::TFMessage>("/carla/ground_truth/tf".reliable())?,
        );

        tracing::info!("Ground truth publishers created (always active):");
        tracing::info!("  - /carla/ground_truth/odom (Odometry)");
        tracing::info!("  - /carla/ground_truth/tf (TF)");

        // The true pose as the pose estimator's output, if enabled (scensim issue 195): the
        // autopilot's EKF fuses it in place of NDT's, which the autopilot must not run.
        let pub_pose_estimate = if truth_pose_estimate {
            let p = Arc::new(
                node.create_publisher::<geometry_msgs::msg::PoseWithCovarianceStamped>(
                    POSE_ESTIMATE_TOPIC.reliable(),
                )?,
            );
            tracing::info!("  - {POSE_ESTIMATE_TOPIC} (the true pose, PoseWithCovarianceStamped)");
            Some(p)
        } else {
            tracing::info!("Autoware localization will compute pose from sensor data");
            None
        };

        // Create initial pose state (set via modern Autoware localization API)
        let initial_pose = Arc::new(Mutex::new(None));

        // Subscribe to Autoware localization initialization state
        let localization_init_state = Arc::new(Mutex::new(0u16)); // 0 = UNKNOWN
        let localization_init_state_cb = localization_init_state.clone();
        let initial_pose_from_localization = initial_pose.clone();
        let localization_kinematic_state: Arc<Mutex<Option<nav_msgs::msg::Odometry>>> =
            Arc::new(Mutex::new(None));
        let localization_kinematic_state_for_init = localization_kinematic_state.clone();

        let localization_init_state_sub = Arc::new(
            node.create_subscription::<autoware_adapi_v1_msgs::msg::LocalizationInitializationState, _>(
                "/localization/initialization_state".reliable().keep_last(1),
                move |msg: autoware_adapi_v1_msgs::msg::LocalizationInitializationState| {
                    let old_state = *localization_init_state_cb.lock().unwrap();
                    let new_state = msg.state;
                    *localization_init_state_cb.lock().unwrap() = new_state;

                    // When localization becomes INITIALIZED (state == 3), use kinematic state as initial pose
                    if old_state != 3 && new_state == 3 {
                        tracing::info!("Localization initialized (state changed from {} to 3)", old_state);

                        // Get current kinematic state and use it as initial pose
                        if let Some(kinematic_state) = localization_kinematic_state_for_init.lock().unwrap().as_ref() {
                            let pose = &kinematic_state.pose.pose;
                            tracing::info!(
                                "Using localization kinematic state as initial pose: ({:.2}, {:.2}, {:.2})",
                                pose.position.x,
                                pose.position.y,
                                pose.position.z
                            );

                            // Map-frame pose to a CARLA transform
                            let carla_isometry = map_origin.pose_to_carla_isometry(pose);
                            *initial_pose_from_localization.lock().unwrap() = Some(carla_isometry);
                        } else {
                            tracing::warn!("Localization initialized but no kinematic state available yet");
                        }
                    }
                },
            )?,
        );

        // Subscribe to kinematic state
        let localization_kinematic_state_cb = localization_kinematic_state.clone();
        let localization_state_received_at: Arc<Mutex<Option<std::time::Instant>>> =
            Arc::new(Mutex::new(None));
        let localization_state_received_at_cb = localization_state_received_at.clone();
        let localization_kinematic_state_sub =
            Arc::new(node.create_subscription::<nav_msgs::msg::Odometry, _>(
                "/localization/kinematic_state".reliable().keep_last(1),
                move |msg: nav_msgs::msg::Odometry| {
                    *localization_kinematic_state_cb.lock().unwrap() = Some(msg);
                    *localization_state_received_at_cb.lock().unwrap() =
                        Some(std::time::Instant::now());
                },
            )?);

        tracing::info!("Autoware coordinator initialized");

        Ok(Autoware {
            // === ROS Infrastructure ===
            node,

            // === Autoware Detection and Configuration ===
            detector,
            tf_buffer,

            // === Pose Publishing Configuration ===
            truth_pose_estimate,
            vehicle: None,

            // === Ground Truth Publishers (Always Active) ===
            pub_ground_truth,
            pub_ground_truth_tf,

            // === The true pose as the pose estimate (optional) ===
            pub_pose_estimate,
            seating: Mutex::new(Seating {
                seated: false,
                reported: false,
            }),

            // === Initial Pose ===
            initial_pose,
            map_origin,

            // === Localization State Monitoring ===
            localization_init_state,
            localization_kinematic_state,
            localization_state_received_at,
            _localization_init_state_sub: localization_init_state_sub,
            _localization_kinematic_state_sub: localization_kinematic_state_sub,

            // Sensor publish topic (will be populated dynamically)
            list_image_raw: HashMap::new(),
            list_camera_info: HashMap::new(),
            list_lidar: HashMap::new(),
            list_lidar_semantics: HashMap::new(),
            list_gnss: HashMap::new(),
            list_radar: HashMap::new(),
            list_imu: HashMap::new(),
        })
    }

    /// Register sensor topics for Autoware topic name mapping
    ///
    /// Must be called for each sensor before creating sensor bridges.
    /// Maps sensor names to their corresponding Autoware topic paths.
    pub fn add_sensors(&mut self, sensor_type: SensorType, sensor_name: String) {
        // Standard Autoware sensor topic patterns (no prefix for namespace flexibility)
        match sensor_type {
            SensorType::CameraRgb => {
                // A camera's sensor name is its TF frame, `<namespace>/camera_link`, but
                // Autoware's camera topics live under the namespace alone:
                // /sensing/camera/<namespace>/image_raw with frame_id
                // <namespace>/camera_link. Publishing the frame verbatim gives
                // /sensing/camera/camera6/camera_link/image_raw, which nothing subscribes
                // to -- and nothing complains, because a perception pipeline with no
                // images simply publishes empty results for as long as it runs.
                let namespace = sensor_name
                    .strip_suffix("/camera_link")
                    .unwrap_or(&sensor_name);
                let raw_key = format!("sensing/camera/{namespace}/image_raw");
                let info_key = format!("sensing/camera/{namespace}/camera_info");
                self.list_image_raw.insert(sensor_name.clone(), raw_key);
                self.list_camera_info.insert(sensor_name, info_key);
            }
            SensorType::Collision => {}
            SensorType::Imu => {
                let imu_key = format!("sensing/imu/{sensor_name}/imu_raw");
                self.list_imu.insert(sensor_name.clone(), imu_key);
            }
            SensorType::LidarRayCast => {
                // Publish to pointcloud_before_sync to feed into Autoware's pointcloud_preprocessor
                // This bypasses velodyne drivers (not needed for simulation)
                let lidar_key = format!("sensing/lidar/{sensor_name}/pointcloud_before_sync");
                self.list_lidar.insert(sensor_name.clone(), lidar_key);
            }
            SensorType::LidarRayCastSemantic => {
                // Publish to pointcloud_before_sync to feed into Autoware's pointcloud_preprocessor
                let lidar_key = format!("sensing/lidar/{sensor_name}/pointcloud_before_sync");
                self.list_lidar_semantics
                    .insert(sensor_name.clone(), lidar_key);
            }
            SensorType::Gnss => {
                let gnss_key = format!("sensing/gnss/{sensor_name}/nav_sat_fix");
                self.list_gnss.insert(sensor_name.clone(), gnss_key);
            }
            SensorType::Radar => {
                let radar_key = format!("sensing/radar/{sensor_name}/scan");
                self.list_radar.insert(sensor_name.clone(), radar_key);
            }
            SensorType::NotSupport => {}
        }
    }

    pub fn get_sensors_key(
        &self,
        sensor_type: SensorType,
        sensor_name: &str,
    ) -> Option<Vec<String>> {
        match sensor_type {
            SensorType::CameraRgb => {
                let raw_key = self.list_image_raw.get(sensor_name);
                let info_key = self.list_camera_info.get(sensor_name);
                if let (Some(raw_key), Some(info_key)) = (raw_key, info_key) {
                    return Some(vec![raw_key.to_owned(), info_key.to_owned()]);
                }
            }
            SensorType::Collision => {}
            SensorType::Imu => {
                let imu_key = self.list_imu.get(sensor_name);
                if let Some(imu_key) = imu_key {
                    return Some(vec![imu_key.to_owned()]);
                }
            }
            SensorType::LidarRayCast => {
                let lidar_key = self.list_lidar.get(sensor_name);
                if let Some(lidar_key) = lidar_key {
                    return Some(vec![lidar_key.to_owned()]);
                }
            }
            SensorType::LidarRayCastSemantic => {
                let lidar_key = self.list_lidar_semantics.get(sensor_name);
                if let Some(lidar_key) = lidar_key {
                    return Some(vec![lidar_key.to_owned()]);
                }
            }
            SensorType::Gnss => {
                let gnss_key = self.list_gnss.get(sensor_name);
                if let Some(gnss_key) = gnss_key {
                    return Some(vec![gnss_key.to_owned()]);
                }
            }
            SensorType::Radar => {
                let radar_key = self.list_radar.get(sensor_name);
                if let Some(radar_key) = radar_key {
                    return Some(vec![radar_key.to_owned()]);
                }
            }
            SensorType::NotSupport => {}
        };
        None
    }

    // === Autoware Detection Methods ===

    /// Wait for Autoware instance to be detected
    ///
    /// Blocks until `/robot_description` is received or timeout occurs.
    /// Verifies robot_state_publisher node and /tf_static topic.
    ///
    /// # Returns
    /// Result indicating success or timeout error
    ///
    /// NOTE: Alternative to is_alive() check, kept for explicit detection workflows
    #[allow(dead_code)]
    pub fn wait_for_detection(&self) -> Result<()> {
        tracing::info!("Waiting for Autoware detection...");
        self.detector.wait_for_detection()?;
        tracing::info!("Autoware detected successfully!");
        Ok(())
    }

    /// Check if Autoware is alive
    ///
    /// Returns true if Autoware was detected and hasn't been lost.
    pub fn is_alive(&self) -> bool {
        self.detector.is_alive()
    }

    /// Get URDF content from Autoware
    ///
    /// Returns the latest URDF XML received from `/robot_description`.
    ///
    /// # Returns
    /// Option containing URDF string if available
    #[allow(dead_code)]
    pub fn get_urdf(&self) -> Option<String> {
        self.detector.get_urdf()
    }

    /// Perform health check on Autoware connection
    ///
    /// Updates detection state based on recent activity.
    /// Should be called periodically in main loop.
    pub fn health_check(&self) {
        self.detector.health_check()
    }

    /// Reset the heartbeat timer
    ///
    /// Call this after a long wait (e.g., spawn retry loop) to prevent
    /// false health check failures caused by the elapsed wait time.
    pub fn reset_heartbeat(&self) {
        self.detector.reset_heartbeat()
    }

    /// Get diagnostic information about Autoware connection
    ///
    /// # Returns
    /// Diagnostic information including state and health
    ///
    /// NOTE: Diagnostic API kept for monitoring and debugging purposes
    #[allow(dead_code)]
    pub fn get_diagnostics(&self) -> crate::autoware_detection::DetectionDiagnostics {
        self.detector.get_diagnostics()
    }

    /// Get TF buffer for transform lookups
    ///
    /// Provides access to the TF buffer for looking up sensor transforms.
    ///
    /// # Returns
    /// Reference to TFBuffer
    pub fn get_tf_buffer(&self) -> &TFBuffer {
        &self.tf_buffer
    }

    /// Set the CARLA vehicle reference
    ///
    /// Must be called after vehicle spawn to enable ground truth publishing
    /// and localization initialization from CARLA vehicle pose.
    ///
    /// # Arguments
    /// * `vehicle` - Arc<Mutex<CarlaVehicle>> for shared access
    pub fn set_vehicle(&mut self, vehicle: Arc<Mutex<CarlaVehicle>>) {
        tracing::info!("Vehicle reference set for Autoware coordinator");
        self.vehicle = Some(vehicle);
    }

    /// Drop the vehicle reference.
    ///
    /// Must be called before reconnecting to CARLA. `CarlaVehicle` holds a `Vehicle`
    /// actor handle, which transitively holds the episode and therefore the *client* it
    /// came from -- and this struct outlives the connection loop, so a stale reference
    /// here keeps the old client alive with all of its streaming sessions. Those sessions
    /// then keep retrying streams whose sensors are gone, which is the error storm in
    /// docs/issues/015.
    pub fn clear_vehicle(&mut self) {
        if self.vehicle.take().is_some() {
            tracing::debug!("Vehicle reference cleared for Autoware coordinator");
        }
    }

    /// Main tick function - call once per frame
    ///
    /// Handles:
    /// 1. Getting vehicle pose/velocity from CARLA
    /// 2. Converting coordinates to ROS
    /// 3. Publishing ground truth
    /// 4. Handling localization initialization/re-initialization
    ///
    /// # Arguments
    /// * `stamp` - the frame's CARLA time plus BASE_NS (`SimClock::stamp`)
    ///
    /// # Returns
    /// Result indicating success or error
    pub fn tick(&self, stamp: &builtin_interfaces::msg::Time) -> Result<()> {
        // Get vehicle from stored reference
        let vehicle_arc = self.vehicle.as_ref().ok_or_else(|| {
            BridgeError::AutowareIssue("Vehicle not set - call set_vehicle() first".to_string())
        })?;

        let vehicle_guard = vehicle_arc.lock().unwrap();
        let vehicle = vehicle_guard.get_vehicle();

        // Get CARLA transform/velocity
        let transform = vehicle.transform()?;
        let velocity = vehicle.velocity()?;
        let angular_velocity = vehicle.angular_velocity()?;

        // `nav_msgs/Odometry` puts the pose in `header.frame_id` (map) and the twist in
        // `child_frame_id` (base_link) -- that is what the two frames are for. CARLA
        // reports both velocities in world coordinates, so rotate them into the vehicle
        // frame before the handedness flip. See docs/issues/007.
        let body_velocity = transform.rotation.inverse_rotate_vector(&velocity);
        let body_angular_velocity = transform.rotation.inverse_rotate_vector(&angular_velocity);
        // CARLA reports angular velocity in DEGREES per second (measured, see
        // docs/issues/008); `nav_msgs/Odometry` wants rad/s.
        let body_angular_velocity = carla::geom::Vector3D::new(
            body_angular_velocity.x.to_radians(),
            body_angular_velocity.y.to_radians(),
            body_angular_velocity.z.to_radians(),
        );

        // Convert to nalgebra for coordinate conversion
        let na_velocity = body_velocity.to_na();
        let na_angular_velocity = body_angular_velocity.to_na();

        // `base_link` is the rear-axle centre, not the actor origin: move the published
        // position there, in CARLA's frame so the Y-flip below stays the only one. The
        // orientation is the same at every point of a rigid body. See `CarlaVehicle::
        // measure_base_link` and carla-scenario-bridge docs/roadmap/014 "Pose reference
        // point". The same position is what the estimate is compared with (`watch_seating`).
        //
        // The twist moves there too: `child_frame_id` is base_link, so the twist is the rear
        // axle's. Longitudinal speed is the same everywhere on a rigid body, but lateral
        // velocity is not -- it differs by yaw_rate x offset (1.386 m on a model3, so
        // ~0.14 m/s at 0.1 rad/s), and publishing the origin's told Autoware the rear axle
        // slides sideways in every turn. Angular velocity is the same at every point.
        // Corrected in the body frame and CARLA's axes, before the one Y-flip below; see
        // `coordinate_conversion::velocity_at_offset` and roadmap 014.
        let base_link = coordinate_conversion::base_link_world_location(
            &nalgebra::Vector3::new(
                transform.location.x as f64,
                transform.location.y as f64,
                transform.location.z as f64,
            ),
            (
                transform.rotation.roll as f64,
                transform.rotation.pitch as f64,
                transform.rotation.yaw as f64,
            ),
            vehicle_guard.base_link_in_actor(),
        );

        // CARLA coordinates to the map frame
        let position = self.map_origin.carla_to_map(&base_link);

        // CARLA's rotation to ROS: LibCarla rotates by Rz(yaw) Ry(-pitch) Rx(-roll), so
        // mirrored into ROS's frame pitch and yaw change sign and roll does not
        // (`carla_to_ros_rotation`, checked against LibCarla's RotateVector). Not through
        // carla-rust's `Rotation::to_na()`, whose Euler order is not LibCarla's: that path
        // published (-roll, +pitch) and so a car on a slope pitched and rolled the wrong way
        // (roadmap 083 rotation audit; unchanged from 0.9.16 to 1.0).
        let orientation = coordinate_conversion::carla_euler_to_ros_quaternion(
            transform.rotation.roll as f64,
            transform.rotation.pitch as f64,
            transform.rotation.yaw as f64,
        );

        let base_link_velocity = coordinate_conversion::velocity_at_offset(
            &nalgebra::Vector3::new(
                na_velocity.x as f64,
                na_velocity.y as f64,
                na_velocity.z as f64,
            ),
            &nalgebra::Vector3::new(
                na_angular_velocity.x as f64,
                na_angular_velocity.y as f64,
                na_angular_velocity.z as f64,
            ),
            vehicle_guard.base_link_in_actor(),
        );
        let linear_vel = coordinate_conversion::carla_to_ros_velocity(&base_link_velocity);

        let angular_vel =
            coordinate_conversion::carla_to_ros_angular_velocity(&nalgebra::Vector3::new(
                na_angular_velocity.x as f64,
                na_angular_velocity.y as f64,
                na_angular_velocity.z as f64,
            ));

        // The frame's own time, not the node clock: bit-exact with that frame's `/clock`.
        let ros_timestamp = stamp.clone();

        // Publish ground truth
        self.publish_ground_truth(
            &ros_timestamp,
            &[position.x, position.y, position.z],
            &[orientation.w, orientation.i, orientation.j, orientation.k],
            &[linear_vel.x, linear_vel.y, linear_vel.z],
            &[angular_vel.x, angular_vel.y, angular_vel.z],
        )?;

        // Watch for Autoware's estimate arriving on this vehicle.
        self.watch_seating(&[position.x, position.y, position.z]);

        Ok(())
    }

    // === Initial Pose Methods ===

    /// Check if initial pose has been received
    ///
    /// Returns true if a pose has been received from /localization/kinematic_state
    /// when localization state becomes INITIALIZED (3).
    ///
    /// # Returns
    /// Boolean indicating if initial pose is available
    ///
    /// NOTE: Reserved for future Phase 4+ features
    #[allow(dead_code)]
    pub fn has_initial_pose(&self) -> bool {
        self.initial_pose.lock().unwrap().is_some()
    }

    /// Get the initial pose
    ///
    /// Returns a copy of the initial pose if available.
    ///
    /// # Returns
    /// Result containing the initial pose or error if not available
    ///
    /// NOTE: Alternative to take_initial_pose(), kept for non-consuming access
    #[allow(dead_code)]
    pub fn get_initial_pose(&self) -> Result<nalgebra::Isometry3<f32>> {
        self.initial_pose.lock().unwrap().ok_or_else(|| {
            crate::error::BridgeError::AutowareIssue("No initial pose available".to_string())
        })
    }

    /// Take the initial pose (consuming it)
    ///
    /// Returns the initial pose and clears it from the struct.
    /// Useful for one-time vehicle spawning.
    ///
    /// # Returns
    /// Result containing the initial pose or error if not available
    ///
    /// NOTE: Reserved for future Phase 4+ features
    #[allow(dead_code)]
    pub fn take_initial_pose(&self) -> Result<nalgebra::Isometry3<f32>> {
        self.initial_pose.lock().unwrap().take().ok_or_else(|| {
            crate::error::BridgeError::AutowareIssue("No initial pose available".to_string())
        })
    }

    /// Get ROS node handle
    ///
    /// Provides access to the ROS node for creating additional
    /// publishers or subscriptions.
    ///
    /// # Returns
    /// Clone of ROS node handle (cheap - uses Arc internally)
    ///
    /// NOTE: Public API method kept for dynamic ROS resource creation
    #[allow(dead_code)]
    pub fn node(&self) -> rclrs::Node {
        self.node.clone()
    }

    // === Vehicle Status Publishing ===

    /// Publish ground truth pose (for debugging/evaluation only)
    ///
    /// Publishes the vehicle's ground truth pose and twist from CARLA.
    /// The publishing behavior depends on the pose_publishing_mode:
    ///
    /// - Direct mode: Publishes to `/localization/kinematic_state` and `/tf` (main localization topics)
    /// - GroundTruth mode: Publishes to `/carla/ground_truth/odom` and `/carla/ground_truth/tf` (debug topics)
    ///
    /// In GroundTruth mode, following AWSIM convention: we provide sensor data (LiDAR, GNSS, IMU)
    /// and let Autoware's localization module (NDT + EKF) compute the vehicle pose from those sensors.
    ///
    /// # Arguments
    /// * `timestamp` - ROS timestamp for the message
    /// * `position` - Vehicle position (x, y, z) in map frame (meters)
    /// * `orientation` - Vehicle orientation quaternion (w, x, y, z)
    /// * `linear_velocity` - Linear velocity (x, y, z) in m/s
    /// * `angular_velocity` - Angular velocity (x, y, z) in rad/s
    ///
    /// # Returns
    /// Result indicating success or error
    pub fn publish_ground_truth(
        &self,
        timestamp: &builtin_interfaces::msg::Time,
        position: &[f64; 3],
        orientation: &[f64; 4],
        linear_velocity: &[f64; 3],
        angular_velocity: &[f64; 3],
    ) -> Result<()> {
        // Create Odometry message
        let mut odom = nav_msgs::msg::Odometry::default();
        odom.header.stamp = timestamp.clone();
        odom.header.frame_id = "map".to_string();
        odom.child_frame_id = "base_link".to_string();

        // Set pose
        odom.pose.pose.position.x = position[0];
        odom.pose.pose.position.y = position[1];
        odom.pose.pose.position.z = position[2];
        odom.pose.pose.orientation.w = orientation[0];
        odom.pose.pose.orientation.x = orientation[1];
        odom.pose.pose.orientation.y = orientation[2];
        odom.pose.pose.orientation.z = orientation[3];

        // Set twist
        odom.twist.twist.linear.x = linear_velocity[0];
        odom.twist.twist.linear.y = linear_velocity[1];
        odom.twist.twist.linear.z = linear_velocity[2];
        odom.twist.twist.angular.x = angular_velocity[0];
        odom.twist.twist.angular.y = angular_velocity[1];
        odom.twist.twist.angular.z = angular_velocity[2];

        // Create TF message
        let mut tf_msg = tf2_msgs::msg::TFMessage::default();
        let mut transform = geometry_msgs::msg::TransformStamped::default();
        transform.header.stamp = timestamp.clone();
        transform.header.frame_id = "map".to_string();
        transform.child_frame_id = "base_link".to_string();
        transform.transform.translation.x = position[0];
        transform.transform.translation.y = position[1];
        transform.transform.translation.z = position[2];
        transform.transform.rotation.w = orientation[0];
        transform.transform.rotation.x = orientation[1];
        transform.transform.rotation.y = orientation[2];
        transform.transform.rotation.z = orientation[3];
        tf_msg.transforms.push(transform);

        // Always publish ground truth (for debug/evaluation)
        self.pub_ground_truth.publish(&odom)?;
        self.pub_ground_truth_tf.publish(&tf_msg)?;

        // The true pose as the pose estimate, if enabled (scensim issue 195)
        if self.truth_pose_estimate {
            if let Some(pub_pose) = &self.pub_pose_estimate {
                pub_pose.publish(truth_pose_estimate_msg(timestamp, position, orientation))?;
            }
        }

        Ok(())
    }

    /// Start watching for the estimate on a newly attached vehicle: its seating is reported
    /// once, whatever the previous vehicle's was.
    pub fn reset_seating(&self) {
        *self.seating.lock().unwrap() = Seating {
            seated: false,
            reported: false,
        };
    }

    /// Distance from the EKF estimate to a given position, in metres, in the ground plane.
    ///
    /// `None` when there is no *live* estimate, which is not agreement. Liveness is the
    /// point: the last message from a previous run stays readable indefinitely, and was
    /// measured reading as a rock-steady 96.6 m gap for a full minute on a stack whose
    /// localization had simply not started publishing for this run yet.
    fn estimate_gap(&self, position: &[f64; 3]) -> Option<f64> {
        let received_at = (*self.localization_state_received_at.lock().unwrap())?;
        if received_at.elapsed() > ESTIMATE_STALE_AFTER {
            return None;
        }
        let state = self.localization_kinematic_state.lock().unwrap();
        let odom = state.as_ref()?;
        let p = &odom.pose.pose.position;
        Some((p.x - position[0]).hypot(p.y - position[1]))
    }

    /// Note when the live estimate first comes within SEATED_TOLERANCE_M of the vehicle.
    /// Called once per tick.
    fn watch_seating(&self, position: &[f64; 3]) {
        let mut seating = self.seating.lock().unwrap();
        if seating.reported {
            return;
        }
        if let Some(gap) = self.estimate_gap(position) {
            if gap <= SEATED_TOLERANCE_M {
                tracing::info!(
                    "Localization is on the vehicle: the estimate is {gap:.2} m from it"
                );
                seating.seated = true;
                seating.reported = true;
            }
        }
    }

    /// Collect the one-shot "the estimate is on this vehicle" event, if it has happened.
    ///
    /// Polled by the main loop, which owns the channel back to the scenario runner. The
    /// runner holds the scenario at the spawn until it hears this, so that Autoware routes
    /// from a pose belonging to the vehicle in front of it rather than from the one the
    /// previous run left behind -- see docs/issues/022.
    pub fn take_seated(&self) -> bool {
        let mut seating = self.seating.lock().unwrap();
        std::mem::take(&mut seating.seated)
    }

    /// Check if localization has been initialized (from /localization/initialization_state)
    ///
    /// Returns true if state == 3 (INITIALIZED)
    #[allow(dead_code)]
    pub fn is_localization_initialized(&self) -> bool {
        *self.localization_init_state.lock().unwrap() == 3
    }
}

#[cfg(test)]
mod truth_pose_estimate_tests {
    use super::*;

    /// scensim issue 195: the true pose goes out as the pose estimator's message, in the map
    /// frame, at the frame's stamp, with aib's covariance (position 0.01 m^2, angle 0.0003
    /// rad^2) on the diagonal and nothing off it.
    #[test]
    fn the_true_pose_is_the_pose_estimators_message() {
        let stamp = builtin_interfaces::msg::Time {
            sec: 1000,
            nanosec: 50,
        };
        let msg = truth_pose_estimate_msg(&stamp, &[1.0, -2.0, 0.3], &[0.9, 0.1, 0.2, 0.3]);
        assert_eq!(msg.header.frame_id, "map");
        assert_eq!((msg.header.stamp.sec, msg.header.stamp.nanosec), (1000, 50));
        let p = &msg.pose.pose;
        assert_eq!((p.position.x, p.position.y, p.position.z), (1.0, -2.0, 0.3));
        assert_eq!(
            (
                p.orientation.w,
                p.orientation.x,
                p.orientation.y,
                p.orientation.z
            ),
            (0.9, 0.1, 0.2, 0.3)
        );
        for r in 0..6 {
            for c in 0..6 {
                let want = match (r == c, r) {
                    (true, 0..=2) => 0.01,
                    (true, _) => 0.0003,
                    _ => 0.0,
                };
                assert_eq!(msg.pose.covariance[r * 6 + c], want, "covariance[{r}][{c}]");
            }
        }
    }

    #[test]
    fn it_goes_where_aibs_does() {
        assert_eq!(
            POSE_ESTIMATE_TOPIC,
            "/localization/pose_estimator/pose_with_covariance"
        );
    }
}
