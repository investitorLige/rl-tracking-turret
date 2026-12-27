#[derive(Clone, Copy)]
pub struct Command {
    pub action: [f32; 2],
    pub issued_us: u64,
    pub enabled: bool,
    pub generation: u32,
}
impl Command {
    pub const IDLE: Self = Self {
        action: [0.; 2],
        issued_us: 0,
        enabled: false,
        generation: 0,
    };
    pub fn valid(&self, now: u64) -> bool {
        self.enabled
            && now.saturating_sub(self.issued_us) < crate::config::POLICY_TIMEOUT_US
            && self.action.iter().all(|x| x.is_finite() && x.abs() <= 1.)
    }
}
