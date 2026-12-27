//! All angles are commanded estimates, never measured shaft positions.
#[derive(Clone, Copy, Debug)]
pub struct AxisConfig {
    pub min_deg: f32,
    pub zero_deg: f32,
    pub max_deg: f32,
    pub min_us: u16,
    pub zero_us: u16,
    pub max_us: u16,
    pub max_speed: f32,
    pub acceleration: f32,
    pub inverted: bool,
}
impl AxisConfig {
    pub fn valid(&self) -> bool {
        [
            self.min_deg,
            self.zero_deg,
            self.max_deg,
            self.max_speed,
            self.acceleration,
        ]
        .iter()
        .all(|x| x.is_finite())
            && self.min_deg < self.zero_deg
            && self.zero_deg < self.max_deg
            && self.min_us < self.zero_us
            && self.zero_us < self.max_us
            && self.max_us < 20_000
            && self.max_speed > 0.
            && self.acceleration > 0.
    }
    pub fn pulse(&self, angle: f32) -> u16 {
        let a = angle.clamp(self.min_deg, self.max_deg);
        let (x0, x1, y0, y1) = if a <= self.zero_deg {
            (self.min_deg, self.zero_deg, self.min_us, self.zero_us)
        } else {
            (self.zero_deg, self.max_deg, self.zero_us, self.max_us)
        };
        (y0 as f32 + (a - x0) / (x1 - x0) * (y1 - y0) as f32) as u16
    }
}
pub struct ServoController {
    pub config: [AxisConfig; 2],
    pub angles: [f32; 2],
    pub velocity: [f32; 2],
}
impl ServoController {
    pub fn new(config: [AxisConfig; 2]) -> Option<Self> {
        if config.iter().all(AxisConfig::valid) {
            Some(Self {
                angles: [config[0].zero_deg, config[1].zero_deg],
                config,
                velocity: [0.; 2],
            })
        } else {
            None
        }
    }
    pub fn tick(&mut self, action: [f32; 2], dt: f32, valid: bool) {
        if !valid
            || !dt.is_finite()
            || dt <= 0.
            || dt > 0.1
            || action.iter().any(|a| !a.is_finite())
        {
            self.velocity = [0.; 2];
            return;
        }
        for (i, a) in action.iter().enumerate() {
            let c = self.config[i];
            let wanted = a.clamp(-1., 1.) * c.max_speed * if c.inverted { -1. } else { 1. };
            self.velocity[i] +=
                (wanted - self.velocity[i]).clamp(-c.acceleration * dt, c.acceleration * dt);
            let next = self.angles[i] + self.velocity[i] * dt;
            self.angles[i] = next.clamp(c.min_deg, c.max_deg);
            if next != self.angles[i] {
                self.velocity[i] = 0.;
            }
        }
    }
    pub fn pulses(&self) -> [u16; 2] {
        [
            self.config[0].pulse(self.angles[0]),
            self.config[1].pulse(self.angles[1]),
        ]
    }
}
