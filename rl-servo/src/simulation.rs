//! Seeded image-space environment; servo state is commanded, never sensor feedback.
use crate::{
    communication::protocol::{Packet, Received},
    rl::{
        buffer::{Buffer, Transition},
        network::Rng,
        ppo::Ppo,
        reward::Reward,
    },
    servo::controller::{AxisConfig, ServoController},
    tracking::{
        history::History,
        observation::{Observation, ObservationBuilder},
    },
};
pub fn axis() -> AxisConfig {
    AxisConfig {
        min_deg: -60.,
        zero_deg: 0.,
        max_deg: 60.,
        min_us: 1000,
        zero_us: 1500,
        max_us: 2000,
        max_speed: 60.,
        acceleration: 240.,
        inverted: false,
    }
}
pub struct Environment {
    servo: ServoController,
    target: [f32; 2],
    velocity: [f32; 2],
    history: History,
    rng: Rng,
    now: u64,
    step: u32,
    previous: [f32; 2],
    state: Observation,
    pub delay: usize,
    commands: [[f32; 2]; 3],
}
impl Environment {
    pub fn new(seed: u32) -> Self {
        let mut e = Self {
            servo: ServoController::new([axis(); 2]).unwrap(),
            target: [0.; 2],
            velocity: [0.; 2],
            history: History::default(),
            rng: Rng(seed),
            now: 0,
            step: 0,
            previous: [0.; 2],
            state: [0.; 12],
            delay: 1,
            commands: [[0.; 2]; 3],
        };
        e.reset();
        e
    }
    pub fn reset(&mut self) -> Observation {
        self.servo = ServoController::new([axis(); 2]).unwrap();
        self.target = core::array::from_fn(|_| (self.rng.uniform() * 2. - 1.) * 25.);
        self.velocity = core::array::from_fn(|_| (self.rng.uniform() * 2. - 1.) * 3.);
        self.previous = [0.; 2];
        self.commands = [[0.; 2]; 3];
        self.step = 0;
        self.history.reset();
        self.state = self.observe();
        self.state
    }
    fn observe(&mut self) -> Observation {
        let error = core::array::from_fn(|i| {
            ((self.target[i] - self.servo.angles[i]) / 30.).clamp(-1., 1.)
        });
        let packet = Packet {
            session: 1,
            sequence: self.step,
            target: 1,
            capture_us: self.now,
            capture_to_send_us: 0,
            error,
            confidence: 1.,
            visible: true,
        };
        self.history.push(packet);
        ObservationBuilder::build(
            Received {
                packet,
                arrival_us: self.now,
            },
            &self.history,
            self.now,
            self.servo.angles,
            [[-60., 60.]; 2],
            self.previous,
        )
    }
    pub fn state(&self) -> Observation {
        self.state
    }
    pub fn step(&mut self, action: [f32; 2]) -> (Observation, f32, bool) {
        let previous_error = [self.state[0], self.state[1]];
        let old_action = self.previous;
        self.commands.rotate_left(1);
        self.commands[2] = action;
        let applied = self.commands[2 - self.delay.min(2)];
        let ticks = 8 + self.rng.next_u32() % 5;
        for _ in 0..ticks {
            for i in 0..2 {
                self.target[i] += self.velocity[i] * 0.02;
                if self.target[i].abs() > 35. {
                    self.velocity[i] = -self.velocity[i];
                }
            }
            self.servo.tick(applied, 0.02, true);
            self.now += 20_000;
        }
        self.step += 1;
        self.previous = action;
        self.state = self.observe();
        let reward = Reward::default().calculate(
            previous_error,
            [self.state[0], self.state[1]],
            action,
            old_action,
            true,
        );
        (self.state, reward, self.step >= 100)
    }
}
#[derive(Debug, Default, Clone, Copy)]
pub struct Evaluation {
    pub mean_reward: f32,
    pub mean_error_squared: f32,
    pub mean_action_squared: f32,
}
pub fn evaluate(p: &Ppo, seed: u32, episodes: usize) -> f32 {
    evaluate_metrics(p, seed, episodes, false).mean_reward
}
pub fn evaluate_metrics(p: &Ppo, seed: u32, episodes: usize, pd: bool) -> Evaluation {
    let mut env = Environment::new(seed);
    let mut rng = Rng(555);
    let mut result = Evaluation::default();
    let baseline = crate::control::pd::Pd::default();
    for _ in 0..episodes {
        let mut state = env.reset();
        loop {
            let action = if pd {
                baseline.action(&state)
            } else {
                p.actor.action(&state, &mut rng, false).bounded
            };
            let (next, r, done) = env.step(action);
            result.mean_reward += r;
            result.mean_error_squared += next[0] * next[0] + next[1] * next[1];
            result.mean_action_squared += action[0] * action[0] + action[1] * action[1];
            state = next;
            if done {
                break;
            }
        }
    }
    let count = (episodes * 100).max(1) as f32;
    result.mean_reward /= count;
    result.mean_error_squared /= count;
    result.mean_action_squared /= count;
    result
}
pub fn rollout<const N: usize>(p: &mut Ppo, env: &mut Environment, b: &mut Buffer<N>) {
    b.clear();
    for _ in 0..N {
        let state = env.state();
        let a = p.actor.action(&state, &mut p.rng, true);
        let value = p.critic.value(&state);
        let (next, reward, truncated) = env.step(a.bounded);
        b.push(Transition {
            state,
            next,
            latent: a.latent,
            action: a.bounded,
            old_log_prob: a.log_prob,
            reward,
            value,
            next_value: p.critic.value(&next),
            terminal: false,
            truncated,
        });
        if truncated {
            env.reset();
        }
    }
}
