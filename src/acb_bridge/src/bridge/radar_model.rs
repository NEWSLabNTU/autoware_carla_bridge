//! A CARLA radar detection as a `radar_msgs/RadarReturn`.
//!
//! CARLA measures azimuth in its left-handed sensor frame, positive to the right; ROS's is
//! positive to the left (REP-103), so the azimuth changes sign. Range, elevation (positive up)
//! and velocity (negative when the target approaches) mean the same in both.
//!
//! CARLA's radar gives no signal strength, so the amplitude is 0. Its velocity comes from the
//! hit actor's physics body: an actor whose pose is set each frame with physics off
//! (scensim's `npc_motion: kinematic`) always reads 0 (measured on CARLA 1.0).

/// `[range, azimuth, elevation, doppler_velocity, amplitude]`, m, rad, rad, m/s, dB.
pub fn radar_return(depth: f32, azimuth: f32, altitude: f32, velocity: f32) -> [f32; 5] {
    [depth, -azimuth, altitude, velocity, 0.0]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_target_on_carlas_right_is_at_a_negative_ros_azimuth() {
        assert_eq!(
            radar_return(10.0, 0.2, 0.1, -4.0),
            [10.0, -0.2, 0.1, -4.0, 0.0]
        );
    }
}
