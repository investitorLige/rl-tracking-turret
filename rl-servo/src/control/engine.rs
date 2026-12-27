//! Policy and rollout owner. Servo task acknowledges actual command application.
use crate::{
    communication::protocol::Received,
    config,
    control::{modes::Mode, pd::Pd},
    rl::{
        actor::Action,
        buffer::{Buffer, Transition},
        ppo::Ppo,
        reward::Reward,
    },
    servo::safety::Command,
    tracking::{
        history::History,
        observation::{Observation, ObservationBuilder},
    },
};
#[derive(Clone, Copy)]
struct Pending {
    state: Observation,
    action: Action,
    value: f32,
    previous: [f32; 2],
    generation: u32,
    identity: (u32, u32),
}
pub struct Engine {
    pub ppo: Ppo,
    pub buffer: Buffer<{ config::ROLLOUT }>,
    pub mode: Mode,
    pub history: History,
    pub previous: [f32; 2],
    pub command: Command,
    pending: Option<Pending>,
    pub episode_return: f32,
    pub episodes: u32,
    pub pd: Pd,
    pub evaluation_deadband: [f32; 2],
    pub evaluation_gain: [f32; 2],
    pub reward: Reward,
    pub last_received: Option<Received>,
    pub transitions: u32,
    pub discarded: u32,
    pub last_reward: f32,
    pub last_value: f32,
    pub completed_return: f32,
}
impl Engine {
    /// Initial storage for firmware. Call `ppo.reset(seed)` before running it.
    pub const UNSEEDED: Self = Self {
        ppo: Ppo::EMPTY,
        buffer: Buffer::EMPTY,
        mode: Mode::Idle,
        history: History::EMPTY,
        previous: [0.; 2],
        command: Command::IDLE,
        pending: None,
        episode_return: 0.,
        episodes: 0,
        pd: Pd::EMPTY,
        evaluation_deadband: [0.; 2],
        evaluation_gain: [1.; 2],
        reward: Reward::EMPTY,
        last_received: None,
        transitions: 0,
        discarded: 0,
        last_reward: 0.,
        last_value: 0.,
        completed_return: 0.,
    };
    pub fn new(seed: u32) -> Self {
        let mut engine = Self::UNSEEDED;
        engine.ppo.reset(seed);
        engine
    }
    fn boundary(&mut self) {
        if self.buffer.len > 0 {
            self.buffer.data[self.buffer.len - 1].truncated = true;
        }
        self.pending = None;
        self.previous = [0.; 2];
        self.history.reset();
        self.episodes += 1;
        self.completed_return = self.episode_return;
        self.episode_return = 0.;
        self.command = Command {
            generation: self.command.generation.wrapping_add(1),
            ..Command::IDLE
        };
    }
    pub fn set_mode(&mut self, m: Mode) {
        self.boundary();
        self.buffer.clear();
        self.mode = m;
    }
    pub fn pause_rollout(&mut self) {
        self.boundary();
    }
    pub fn timeout(&mut self, now: u64) {
        if self
            .last_received
            .is_some_and(|r| r.age_us(now) > config::TRACKING_TIMEOUT_US)
            && self.command.enabled
        {
            self.boundary();
        }
    }
    pub fn receive(
        &mut self,
        r: Received,
        now: u64,
        angles: [f32; 2],
        limits: [[f32; 2]; 2],
        applied_generation: u32,
        applied_us: u64,
    ) -> Option<Observation> {
        if self
            .last_received
            .is_some_and(|old| old.age_us(now) > config::TRACKING_TIMEOUT_US)
        {
            self.boundary();
        }
        self.last_received = Some(r);
        if r.age_us(now) > config::TRACKING_TIMEOUT_US {
            self.boundary();
            return None;
        }
        let identity = (r.packet.session, r.packet.target);
        if self.pending.is_some_and(|p| {
            p.identity.0 != identity.0 || (r.packet.visible && p.identity.1 != identity.1)
        }) {
            self.boundary();
        }
        // Do not interpret pre-action frames as action outcomes or advance history.
        if let Some(p) = self.pending {
            if applied_generation != p.generation || r.capture_lower_bound() <= applied_us {
                self.discarded += 1;
                return None;
            }
        }
        let visible = self.history.push(r.packet);
        if !visible && r.packet.visible && r.packet.confidence >= 0.4 {
            self.discarded += 1;
            self.boundary();
            return None;
        }
        let mut state =
            ObservationBuilder::build(r, &self.history, now, angles, limits, self.previous);
        if !visible {
            state[10] = 0.;
        }
        if let Some(p) = self.pending.take() {
            let reward = self.reward.calculate(
                [p.state[0], p.state[1]],
                [state[0], state[1]],
                p.action.bounded,
                p.previous,
                visible,
            );
            self.last_reward = reward;
            self.episode_return += reward;
            if self.mode == Mode::Training {
                self.buffer.push(Transition {
                    state: p.state,
                    next: state,
                    latent: p.action.latent,
                    action: p.action.bounded,
                    old_log_prob: p.action.log_prob,
                    reward,
                    value: p.value,
                    next_value: if visible {
                        self.ppo.critic.value(&state)
                    } else {
                        0.
                    },
                    terminal: !visible,
                    truncated: false,
                });
                self.transitions += 1;
            }
        }
        if !visible {
            self.boundary();
            return Some(state);
        }
        self.last_value = self.ppo.critic.value(&state);
        let stochastic = self.mode == Mode::Training;
        let mut action = match self.mode {
            Mode::Training | Mode::Evaluation => {
                self.ppo.actor.action(&state, &mut self.ppo.rng, stochastic)
            }
            Mode::Pd => Action {
                bounded: self.pd.action(&state),
                latent: [0.; 2],
                log_prob: 0.,
            },
            _ => {
                return Some(state);
            }
        };
        if action.bounded.iter().any(|x| !x.is_finite())
            || (matches!(self.mode, Mode::Training | Mode::Evaluation)
                && (!self.last_value.is_finite() || !action.log_prob.is_finite()))
        {
            self.mode = Mode::Idle;
            self.boundary();
            return None;
        }
        if self.mode == Mode::Evaluation {
            for (i, output) in action.bounded.iter_mut().enumerate() {
                if state[i].abs() < self.evaluation_deadband[i] {
                    *output = 0.;
                } else {
                    *output *= self.evaluation_gain[i];
                }
            }
        }
        if self.buffer.len == config::ROLLOUT {
            self.command = Command::IDLE;
            return Some(state);
        }
        let generation = self.command.generation.wrapping_add(1);
        if matches!(self.mode, Mode::Training | Mode::Evaluation) {
            self.pending = Some(Pending {
                state,
                action,
                value: self.ppo.critic.value(&state),
                previous: self.previous,
                generation,
                identity,
            });
        }
        self.previous = action.bounded;
        self.command = Command {
            action: action.bounded,
            issued_us: now,
            enabled: true,
            generation,
        };
        Some(state)
    }
}
