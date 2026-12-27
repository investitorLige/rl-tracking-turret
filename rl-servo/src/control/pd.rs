use crate::tracking::observation::Observation;
pub struct Pd {
    pub kp: [f32; 2],
    pub kd: [f32; 2],
    pub setpoint: [f32; 2],
}
impl Default for Pd {
    fn default() -> Self {
        Self::EMPTY
    }
}
impl Pd {
    pub(crate) const EMPTY: Self = {
        Self {
            kp: [0.7; 2],
            kd: [0.08; 2],
            setpoint: [0.; 2],
        }
    };
}
impl Pd {
    pub fn action(&self, o: &Observation) -> [f32; 2] {
        core::array::from_fn(|i| {
            let error = o[i] - self.setpoint[i];
            (self.kp[i] * error + self.kd[i] * o[4 + i] * 4.).clamp(-1., 1.)
        })
    }
}
