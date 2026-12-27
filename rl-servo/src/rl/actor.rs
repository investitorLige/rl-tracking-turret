use super::network::{Network, Rng};
use crate::tracking::observation::Observation;
#[derive(Clone)]
pub struct Actor {
    pub net: Network,
    pub log_std: [f32; 2],
}
#[derive(Clone, Copy, Debug)]
pub struct Action {
    pub bounded: [f32; 2],
    pub latent: [f32; 2],
    pub log_prob: f32,
}
impl Actor {
    pub fn new(rng: &mut Rng) -> Self {
        let mut net = Network::new(2, rng);
        for w in &mut net.weights[super::network::W3..] {
            *w = 0.;
        }
        Self {
            net,
            log_std: [-1.; 2],
        }
    }
    pub fn action(&self, o: &Observation, rng: &mut Rng, stochastic: bool) -> Action {
        let means = self.net.forward(o).y;
        let latent = core::array::from_fn(|i| {
            means[i]
                + if stochastic {
                    libm::expf(self.log_std[i]) * rng.normal()
                } else {
                    0.
                }
        });
        Action {
            bounded: latent.map(libm::tanhf),
            latent,
            log_prob: self.log_prob(means, latent),
        }
    }
    /// Stable log(1-tanh(z)^2) = 2*(log(2)-z-softplus(-2z)).
    pub fn log_prob(&self, means: [f32; 2], z: [f32; 2]) -> f32 {
        (0..2)
            .map(|i| {
                let d = z[i] - means[i];
                let a = -2. * z[i];
                let softplus = a.max(0.) + libm::log1pf(libm::expf(-a.abs()));
                -0.5 * d * d * libm::expf(-2. * self.log_std[i])
                    - self.log_std[i]
                    - 0.9189385
                    - 2. * (core::f32::consts::LN_2 - z[i] - softplus)
            })
            .sum()
    }
    pub fn score(&self, means: [f32; 2], z: [f32; 2]) -> ([f32; 2], [f32; 2]) {
        let mean = core::array::from_fn(|i| (z[i] - means[i]) * libm::expf(-2. * self.log_std[i]));
        let std = core::array::from_fn(|i| {
            ((z[i] - means[i]) * (z[i] - means[i])) * libm::expf(-2. * self.log_std[i]) - 1.
        });
        (mean, std)
    }
}
