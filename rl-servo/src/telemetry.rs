#[derive(Default, Clone, Copy)]
pub struct Telemetry {
    pub received: u32,
    pub invalid: u32,
    pub unauthorized: u32,
    pub missing: u32,
    pub out_of_order: u32,
    pub inference_us: u64,
    pub training_us: u64,
    pub max_servo_lateness_us: u64,
    pub packet_hz: f32,
}
