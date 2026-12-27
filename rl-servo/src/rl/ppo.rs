use super::{
    actor::Actor,
    buffer::Buffer,
    critic::Critic,
    gae,
    network::{MAX_PARAMS, Network, Rng},
    optimizer::Adam,
};
#[derive(Clone, Copy, Default, Debug)]
pub struct Metrics {
    pub actor_loss: f32,
    pub critic_loss: f32,
    pub kl: f32,
    pub actor_norm: f32,
    pub critic_norm: f32,
    pub advantage_mean: f32,
    pub advantage_std: f32,
    pub batches: u32,
}
pub struct Ppo {
    pub actor: Actor,
    pub critic: Critic,
    pub actor_opt: Adam,
    pub critic_opt: Adam,
    pub std_opt: Adam<2>,
    pub rng: Rng,
    pub metrics: Metrics,
    pub actor_lr: f32,
    pub critic_lr: f32,
    pub clip: f32,
}
/// Returns clipped surrogate loss and its derivative with respect to NEW log p.
pub fn surrogate(new: f32, old: f32, adv: f32, clip: f32) -> (f32, f32) {
    let ratio = libm::expf(new - old);
    let clipped = (adv >= 0. && ratio > 1. + clip) || (adv < 0. && ratio < 1. - clip);
    (
        -adv * if clipped {
            ratio.clamp(1. - clip, 1. + clip)
        } else {
            ratio
        },
        if clipped { 0. } else { -adv * ratio },
    )
}
impl Ppo {
    pub(crate) const EMPTY: Self = Self {
        actor: Actor {
            net: Network {
                weights: [0.; MAX_PARAMS],
                outputs: 2,
            },
            log_std: [-1.; 2],
        },
        critic: Critic {
            net: Network {
                weights: [0.; MAX_PARAMS],
                outputs: 1,
            },
        },
        actor_opt: Adam::EMPTY,
        critic_opt: Adam::EMPTY,
        std_opt: Adam::EMPTY,
        rng: Rng(0),
        metrics: Metrics {
            actor_loss: 0.,
            critic_loss: 0.,
            kl: 0.,
            actor_norm: 0.,
            critic_norm: 0.,
            advantage_mean: 0.,
            advantage_std: 0.,
            batches: 0,
        },
        actor_lr: 0.0001,
        critic_lr: 0.0003,
        clip: 0.2,
    };
    pub fn new(seed: u32) -> Self {
        let mut ppo = Self::EMPTY;
        ppo.reset(seed);
        ppo
    }
    pub fn reset(&mut self, seed: u32) {
        self.rng = Rng(seed);
        self.actor.net = super::network::Network::new(2, &mut self.rng);
        self.actor.net.weights[super::network::W3..].fill(0.);
        self.actor.log_std = [-1.; 2];
        self.critic.net = super::network::Network::new(1, &mut self.rng);
        for o in [&mut self.actor_opt, &mut self.critic_opt] {
            o.m.fill(0.);
            o.v.fill(0.);
            o.step = 0;
        }
        self.std_opt = Adam::default();
        self.metrics = Metrics::default();
        self.actor_lr = 0.0001;
        self.critic_lr = 0.0003;
        self.clip = 0.2;
    }
    pub fn prepare<const N: usize>(&mut self, b: &mut Buffer<N>) -> [usize; N] {
        gae::estimate(b, crate::config::GAMMA, crate::config::LAMBDA);
        let (m, s) = gae::normalize(b);
        self.metrics = Metrics {
            advantage_mean: m,
            advantage_std: s,
            ..Metrics::default()
        };
        core::array::from_fn(|i| i)
    }
    pub fn shuffle(&mut self, indices: &mut [usize]) {
        for i in (1..indices.len()).rev() {
            let j = self.rng.next_u32() as usize % (i + 1);
            indices.swap(i, j);
        }
    }
    /// One minibatch is bounded. Firmware calls this on individual samples and
    /// accumulates gradients via Batch to yield between backpropagation passes.
    pub fn batch<const N: usize>(&mut self, b: &Buffer<N>, indices: &[usize]) {
        let mut batch = Batch::new();
        for &i in indices {
            batch.sample(self, b, i);
        }
        batch.apply(self);
    }
}
pub struct Batch {
    actor: [f32; MAX_PARAMS],
    critic: [f32; MAX_PARAMS],
    std: [f32; 2],
    count: usize,
    al: f32,
    cl: f32,
    kl: f32,
}
impl Default for Batch {
    fn default() -> Self {
        Self::new()
    }
}
impl Batch {
    pub const fn new() -> Self {
        Self {
            actor: [0.; MAX_PARAMS],
            critic: [0.; MAX_PARAMS],
            std: [0.; 2],
            count: 0,
            al: 0.,
            cl: 0.,
            kl: 0.,
        }
    }
    pub fn clear(&mut self) {
        self.actor.fill(0.);
        self.critic.fill(0.);
        self.std = [0.; 2];
        self.count = 0;
        self.al = 0.;
        self.cl = 0.;
        self.kl = 0.;
    }
    pub fn sample<const N: usize>(&mut self, p: &Ppo, b: &Buffer<N>, i: usize) {
        let t = &b.data[i];
        let a = p.actor.net.forward(&t.state);
        let new = p.actor.log_prob(a.y, t.latent);
        let (loss, d) = surrogate(new, t.old_log_prob, b.advantages[i], p.clip);
        let (dm, ds) = p.actor.score(a.y, t.latent);
        p.actor
            .net
            .backward(&a, [d * dm[0], d * dm[1]], &mut self.actor);
        for (j, s) in ds.iter().enumerate() {
            self.std[j] += d * s;
        }
        let c = p.critic.net.forward(&t.state);
        let error = c.y[0] - b.returns[i];
        p.critic.net.backward(&c, [error, 0.], &mut self.critic);
        self.al += loss;
        self.cl += 0.5 * error * error;
        let log_ratio = new - t.old_log_prob;
        self.kl += libm::expf(log_ratio) - 1. - log_ratio;
        self.count += 1;
    }
    pub fn apply(&mut self, p: &mut Ppo) {
        if self.count == 0 {
            return;
        }
        let n = self.count as f32;
        for g in &mut self.actor {
            *g /= n;
        }
        for g in &mut self.critic {
            *g /= n;
        }
        for g in &mut self.std {
            *g /= n;
        }
        // Clip the combined actor/log-std gradient before separate Adam states.
        let norm = libm::sqrtf(
            self.actor
                .iter()
                .chain(self.std.iter())
                .map(|g| g * g)
                .sum(),
        );
        if !norm.is_finite() || self.critic.iter().any(|g| !g.is_finite()) {
            return;
        }
        let scale = (0.5 / norm.max(0.5)).min(1.);
        for g in self.actor.iter_mut().chain(self.std.iter_mut()) {
            *g *= scale;
        }
        let len = p.actor.net.len();
        p.actor_opt.update(
            &mut p.actor.net.weights[..len],
            &self.actor[..len],
            p.actor_lr,
            f32::MAX,
        );
        p.std_opt
            .update(&mut p.actor.log_std, &self.std, p.actor_lr, f32::MAX);
        for s in &mut p.actor.log_std {
            *s = s.clamp(-3., 0.5);
        }
        let len = p.critic.net.len();
        p.metrics.critic_norm = p.critic_opt.update(
            &mut p.critic.net.weights[..len],
            &self.critic[..len],
            p.critic_lr,
            0.5,
        );
        p.metrics.actor_norm = norm;
        p.metrics.actor_loss += self.al / n;
        p.metrics.critic_loss += self.cl / n;
        p.metrics.kl += self.kl / n;
        p.metrics.batches += 1;
    }
}
