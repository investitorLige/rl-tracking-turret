use crate::tracking::observation::Observation;
pub const H: usize = 32;
pub const MAX_PARAMS: usize = 12 * H + H + H * H + H + H * 2 + 2;
pub const CRITIC_PARAMS: usize = 12 * H + H + H * H + H + H + 1;
pub const W1: usize = 0;
pub const B1: usize = 384;
pub const W2: usize = 416;
pub const B2: usize = 1440;
pub const W3: usize = 1472;
#[derive(Clone)]
pub struct Network {
    pub weights: [f32; MAX_PARAMS],
    pub outputs: usize,
}
pub struct Cache {
    pub x: Observation,
    pub h1: [f32; H],
    pub h2: [f32; H],
    pub y: [f32; 2],
}
#[derive(Clone, Copy)]
pub struct Rng(pub u32);
impl Rng {
    pub fn next_u32(&mut self) -> u32 {
        let mut x = self.0.max(1);
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }
    pub fn uniform(&mut self) -> f32 {
        ((self.next_u32() >> 8) as f32 + 0.5) / 16_777_216.
    }
    pub fn normal(&mut self) -> f32 {
        libm::sqrtf(-2. * libm::logf(self.uniform()))
            * libm::cosf(core::f32::consts::TAU * self.uniform())
    }
}
impl Network {
    pub fn new(outputs: usize, rng: &mut Rng) -> Self {
        assert!((1..=2).contains(&outputs));
        let mut n = Self {
            weights: [0.; MAX_PARAMS],
            outputs,
        };
        for i in 0..384 {
            n.weights[i] = rng.normal() * libm::sqrtf(2. / 12.);
        }
        for i in W2..B2 {
            n.weights[i] = rng.normal() * 0.25;
        }
        for i in W3..W3 + 32 * outputs {
            n.weights[i] = rng.normal() * 0.01;
        }
        n
    }
    pub fn len(&self) -> usize {
        W3 + 33 * self.outputs
    }
    pub fn forward(&self, x: &Observation) -> Cache {
        let mut c = Cache {
            x: *x,
            h1: [0.; 32],
            h2: [0.; 32],
            y: [0.; 2],
        };
        for j in 0..32 {
            let mut v = self.weights[B1 + j];
            for (i, x) in x.iter().enumerate() {
                v += self.weights[W1 + j * 12 + i] * x;
            }
            c.h1[j] = v.max(0.);
        }
        for j in 0..32 {
            let mut v = self.weights[B2 + j];
            for i in 0..32 {
                v += self.weights[W2 + j * 32 + i] * c.h1[i];
            }
            c.h2[j] = v.max(0.);
        }
        for j in 0..self.outputs {
            let mut v = self.weights[W3 + 32 * self.outputs + j];
            for i in 0..32 {
                v += self.weights[W3 + j * 32 + i] * c.h2[i];
            }
            c.y[j] = v;
        }
        c
    }
    /// Accumulates gradients of a scalar objective given dL/d(output).
    pub fn backward(&self, c: &Cache, dy: [f32; 2], g: &mut [f32; MAX_PARAMS]) {
        let mut dh2 = [0.; 32];
        let mut dh1 = [0.; 32];
        for (j, d) in dy.iter().enumerate().take(self.outputs) {
            g[W3 + 32 * self.outputs + j] += d;
            for (i, h) in dh2.iter_mut().enumerate() {
                g[W3 + j * 32 + i] += d * c.h2[i];
                *h += d * self.weights[W3 + j * 32 + i];
            }
        }
        for j in 0..32 {
            let d = if c.h2[j] > 0. { dh2[j] } else { 0. };
            g[B2 + j] += d;
            for (i, h) in dh1.iter_mut().enumerate() {
                g[W2 + j * 32 + i] += d * c.h1[i];
                *h += d * self.weights[W2 + j * 32 + i];
            }
        }
        for (j, h) in dh1.iter().enumerate() {
            let d = if c.h1[j] > 0. { *h } else { 0. };
            g[B1 + j] += d;
            for i in 0..12 {
                g[W1 + j * 12 + i] += d * c.x[i];
            }
        }
    }
}
