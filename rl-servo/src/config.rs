//! Board wiring and linkage calibration must be supplied before enabling PWM.
use crate::servo::controller::AxisConfig;
pub const PEER_MAC: Option<[u8; 6]> = Some([0xb8, 0x1f, 0x3f, 0xd1, 0xd7, 0x20]);
pub const WIFI_CHANNEL: u8 = 6;
pub const PAN_GPIO: Option<u8> = Some(11);
pub const TILT_GPIO: Option<u8> = Some(12);
// Initial travel is limited to one tested 100 us step on either side of home.
// The angle scale is the observed approximate 15 degrees per step.
pub const PAN: Option<AxisConfig> = Some(AxisConfig {
    min_deg: -15.,
    zero_deg: 0.,
    max_deg: 15.,
    min_us: 1400,
    zero_us: 1500,
    max_us: 1600,
    max_speed: 20.,
    acceleration: 30.,
    inverted: true,
});
pub const TILT: Option<AxisConfig> = Some(AxisConfig {
    min_deg: -15.,
    zero_deg: 0.,
    max_deg: 15.,
    min_us: 1300,
    zero_us: 1400,
    max_us: 1500,
    max_speed: 20.,
    acceleration: 30.,
    inverted: false,
});
pub const POLICY_TIMEOUT_US: u64 = 400_000;
pub const TRACKING_TIMEOUT_US: u64 = 700_000;
pub const MAX_CAPTURE_TO_SEND_US: u32 = 500_000;
// Bound to be established by measurements on the actual link. Frames must have
// capture time minus this uncertainty strictly after action application.
pub const LINK_DELAY_BOUND_US: u64 = 50_000;
pub const ROLLOUT: usize = 128;
pub const MINIBATCH: usize = 32;
pub const EPOCHS: usize = 3;
pub const GAMMA: f32 = 0.99;
pub const LAMBDA: f32 = 0.95;
pub const CLIP: f32 = 0.2;
