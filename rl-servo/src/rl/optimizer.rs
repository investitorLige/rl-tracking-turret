use super::network::MAX_PARAMS;
#[derive(Clone)]
pub struct Adam<const N: usize = MAX_PARAMS> {
    pub m: [f32; N],
    pub v: [f32; N],
    pub step: u32,
}
impl<const N: usize> Default for Adam<N> {
    fn default() -> Self {
        Self::EMPTY
    }
}
impl<const N: usize> Adam<N> {
    pub(crate) const EMPTY: Self = {
        Self {
            m: [0.; N],
            v: [0.; N],
            step: 0,
        }
    };
}
impl<const N: usize> Adam<N> {
    pub fn update(&mut self, w: &mut [f32], g: &[f32], lr: f32, max_norm: f32) -> f32 {
        let norm = libm::sqrtf(g.iter().map(|v| v * v).sum());
        if !norm.is_finite() {
            return norm;
        }
        self.step = self.step.saturating_add(1);
        let scale = if norm > max_norm { max_norm / norm } else { 1. };
        let b1 = 1. - libm::powf(0.9, self.step as f32);
        let b2 = 1. - libm::powf(0.999, self.step as f32);
        for i in 0..w.len() {
            let d = g[i] * scale;
            self.m[i] = 0.9 * self.m[i] + 0.1 * d;
            self.v[i] = 0.999 * self.v[i] + 0.001 * d * d;
            w[i] -= lr * (self.m[i] / b1) / (libm::sqrtf(self.v[i] / b2) + 1e-8);
        }
        norm
    }
}
