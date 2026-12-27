use crate::tracking::observation::Observation;
#[derive(Clone, Copy)]
pub struct Transition {
    pub state: Observation,
    pub next: Observation,
    pub latent: [f32; 2],
    pub action: [f32; 2],
    pub old_log_prob: f32,
    pub reward: f32,
    pub value: f32,
    pub next_value: f32,
    pub terminal: bool,
    pub truncated: bool,
}
impl Transition {
    pub const ZERO: Self = Self {
        state: [0.; 12],
        next: [0.; 12],
        latent: [0.; 2],
        action: [0.; 2],
        old_log_prob: 0.,
        reward: 0.,
        value: 0.,
        next_value: 0.,
        terminal: false,
        truncated: false,
    };
}
#[repr(C)]
pub struct Buffer<const N: usize> {
    pub len: usize,
    pub advantages: [f32; N],
    pub returns: [f32; N],
    pub data: [Transition; N],
}
impl<const N: usize> Default for Buffer<N> {
    fn default() -> Self {
        Self::EMPTY
    }
}
impl<const N: usize> Buffer<N> {
    pub(crate) const EMPTY: Self = {
        Self {
            data: [Transition::ZERO; N],
            len: 0,
            advantages: [0.; N],
            returns: [0.; N],
        }
    };
}
impl<const N: usize> Buffer<N> {
    pub fn push(&mut self, t: Transition) -> bool {
        if self.len == N {
            return false;
        }
        self.data[self.len] = t;
        self.len += 1;
        true
    }
    pub fn clear(&mut self) {
        self.len = 0;
    }
}
