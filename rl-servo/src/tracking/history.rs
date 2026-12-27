use crate::communication::protocol::Packet;
#[derive(Clone, Copy)]
struct Sample {
    p: Packet,
}
pub struct History {
    samples: [Option<Sample>; 3],
    pub velocities: [[f32; 2]; 2],
    pub alpha: f32,
    pub max_velocity: f32,
}
impl Default for History {
    fn default() -> Self {
        Self::EMPTY
    }
}
impl History {
    pub(crate) const EMPTY: Self = {
        Self {
            samples: [None; 3],
            velocities: [[0.; 2]; 2],
            alpha: 0.6,
            max_velocity: 12.,
        }
    };
}
impl History {
    pub fn reset(&mut self) {
        self.samples = [None; 3];
        self.velocities = [[0.; 2]; 2];
    }
    pub fn push(&mut self, p: Packet) -> bool {
        if !p.visible || p.confidence < 0.4 {
            self.reset();
            return false;
        }
        if let Some(old) = self.samples[2] {
            if old.p.session != p.session
                || old.p.target != p.target
                || p.capture_us <= old.p.capture_us
                || p.capture_us - old.p.capture_us > 700_000
            {
                self.reset();
            }
        }
        if let Some(old) = self.samples[2] {
            let dt = (p.capture_us - old.p.capture_us) as f32 * 1e-6;
            let raw = [
                (p.error[0] - old.p.error[0]) / dt,
                (p.error[1] - old.p.error[1]) / dt,
            ];
            if dt < 0.005
                || raw
                    .iter()
                    .any(|v| !v.is_finite() || v.abs() > self.max_velocity)
            {
                self.reset();
                return false;
            }
            self.velocities[0] = self.velocities[1];
            for (i, v) in raw.iter().enumerate() {
                self.velocities[1][i] += self.alpha * (v - self.velocities[1][i]);
            }
        }
        self.samples.rotate_left(1);
        self.samples[2] = Some(Sample { p });
        true
    }
}
