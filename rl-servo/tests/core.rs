use rl_servo::{
    communication::protocol::*,
    control::{engine::Engine, modes::Mode},
    rl::{
        actor::Actor,
        buffer::{Buffer, Transition},
        critic::Critic,
        gae,
        network::{MAX_PARAMS, Network, Rng},
        optimizer::Adam,
        persistence::{self, Error, Storage},
        ppo::{Ppo, surrogate},
        reward::Reward,
    },
    servo::controller::ServoController,
    simulation,
    tracking::{history::History, observation::ObservationBuilder},
};
fn packet(seq: u32, time: u64, x: f32) -> Packet {
    Packet {
        session: 1,
        sequence: seq,
        target: 1,
        capture_us: time,
        capture_to_send_us: 0,
        error: [x, 0.],
        confidence: 1.,
        visible: true,
    }
}
fn near(a: f32, b: f32, t: f32) {
    assert!((a - b).abs() < t, "{a} != {b}");
}
#[test]
fn variable_frame_velocity() {
    let mut h = History::default();
    h.alpha = 1.;
    h.push(packet(1, 100_000, 0.));
    h.push(packet(2, 300_000, 0.2));
    h.push(packet(3, 700_000, 0.4));
    near(h.velocities[0][0], 1., 1e-5);
    near(h.velocities[1][0], 0.5, 1e-5);
}
#[test]
fn reacquisition_and_target_change_reset_history() {
    let mut h = History::default();
    h.push(packet(1, 100_000, 0.));
    h.push(packet(2, 300_000, 0.2));
    let mut p = packet(3, 500_000, 0.9);
    p.target = 2;
    h.push(p);
    assert_eq!(h.velocities, [[0.; 2]; 2]);
    p.visible = false;
    h.push(p);
    h.push(packet(4, 1_500_000, -0.7));
    assert_eq!(h.velocities, [[0.; 2]; 2]);
}
#[test]
fn reject_velocity_outlier() {
    let mut h = History::default();
    h.push(packet(1, 100_000, -1.));
    assert!(!h.push(packet(2, 101_000, 1.)));
    assert_eq!(h.velocities, [[0.; 2]; 2]);
}
#[test]
fn observation_normalization() {
    let r = Received {
        packet: packet(1, 100_000, 0.7),
        arrival_us: 200_000,
    };
    let h = History::default();
    let o = ObservationBuilder::build(r, &h, 300_000, [60., -60.], [[-60., 60.]; 2], [0.5, -0.5]);
    assert_eq!(&o[6..11], &[1., -1., 0.5, -0.5, 1.]);
    near(o[11], 150_000. / 700_000., 1e-6);
}
#[test]
fn wire_roundtrip_and_malformed() {
    let p = packet(u32::MAX, 500_000, 0.3);
    let b = p.encode();
    assert_eq!(Packet::decode(&b), Ok(p));
    assert_eq!(Packet::decode(&b[..47]), Err(PacketError::Length));
    let mut bad = b;
    bad[30] ^= 1;
    assert_eq!(Packet::decode(&bad), Err(PacketError::Checksum));
    for x in [f32::NAN, f32::INFINITY, 1.1] {
        let mut bad = p;
        bad.error[0] = x;
        assert_eq!(Packet::decode(&bad.encode()), Err(PacketError::Numeric));
    }
    let mut bad = p;
    bad.confidence = -1.;
    assert_eq!(Packet::decode(&bad.encode()), Err(PacketError::Numeric));
    let mut bad = b;
    bad[2] = 2;
    assert_eq!(Packet::decode(&bad), Err(PacketError::Header));
}
#[test]
fn sequence_wrap_and_reboot() {
    let mut v = Validator::default();
    let p = packet(u32::MAX, 100, 0.);
    v.accept(p).unwrap();
    assert!(v.accept(p).is_err());
    v.accept(packet(0, 200, 0.)).unwrap();
    v.accept(packet(2, 400, 0.)).unwrap();
    assert_eq!(v.missing, 1);
    assert!(v.accept(packet(1, 300, 0.)).is_err());
    let mut p = packet(0, 1, 0.);
    p.session = 2;
    v.accept(p).unwrap();
    assert!(v.accept(packet(3, 500, 0.)).is_err());
}
#[test]
fn age_is_conservative() {
    let mut p = packet(1, 9_999_999, 0.);
    p.capture_to_send_us = 100_000;
    let r = Received {
        packet: p,
        arrival_us: 1_000_000,
    };
    assert_eq!(r.capture_lower_bound(), 850_000);
    assert_eq!(r.age_us(1_200_000), 350_000);
}
#[test]
fn servo_integration_acceleration_limits_and_timeout() {
    let a = simulation::axis();
    let mut s = ServoController::new([a; 2]).unwrap();
    s.tick([1., -1.], 0.02, true);
    near(s.velocity[0], 4.8, 1e-4);
    for _ in 0..1000 {
        s.tick([1., -1.], 0.02, true);
    }
    assert_eq!(s.angles, [60., -60.]);
    s.tick([f32::NAN, 0.], 0.02, true);
    assert_eq!(s.velocity, [0.; 2]);
    let old = s.angles;
    s.tick([1., 1.], 0.02, false);
    assert_eq!(s.angles, old);
    s.tick([1., 1.], 1., true);
    assert_eq!(s.angles, old);
}
#[test]
fn independent_calibration_and_inversion() {
    let mut a = simulation::axis();
    a.inverted = true;
    a.zero_us = 1400;
    let mut s = ServoController::new([a, simulation::axis()]).unwrap();
    assert_eq!(s.pulses(), [1400, 1500]);
    s.tick([1., 1.], 0.02, true);
    assert!(s.angles[0] < 0. && s.angles[1] > 0.);
    let mut invalid = a;
    invalid.zero_deg = invalid.min_deg;
    assert!(ServoController::new([invalid, a]).is_none());
}
#[test]
fn reward_uses_outcome() {
    let r = Reward::default();
    let improvement = r.calculate([0.8, 0.], [0.2, 0.], [0.3, 0.], [0.3, 0.], true);
    let worsening = r.calculate([0.2, 0.], [0.8, 0.], [0.3, 0.], [0.3, 0.], true);
    assert!(improvement > worsening);
    near(
        r.calculate([0.; 2], [0.; 2], [0.; 2], [0.; 2], false),
        -1.,
        1e-5,
    );
}
#[test]
fn default_actor_is_zero_and_stochastic_is_bounded() {
    let mut rng = Rng(3);
    let a = Actor::new(&mut rng);
    let state = [0.4; 12];
    assert_eq!(a.action(&state, &mut rng, false).bounded, [0.; 2]);
    for _ in 0..1000 {
        let x = a.action(&state, &mut rng, true);
        assert!(x.bounded.iter().all(|v| v.abs() <= 1.));
        assert!(x.log_prob.is_finite());
    }
}
#[test]
fn gaussian_and_squashing_log_probability() {
    let mut rng = Rng(1);
    let mut a = Actor::new(&mut rng);
    a.log_std = [0.; 2];
    near(a.log_prob([0.; 2], [0.; 2]), -1.837877, 1e-5);
    let z = [0.7, -0.4];
    let expected = z
        .iter()
        .map(|x| -0.5 * x * x - 0.9189385 - libm::logf(1. - libm::tanhf(*x) * libm::tanhf(*x)))
        .sum();
    near(a.log_prob([0.; 2], z), expected, 1e-5);
    assert!(a.log_prob([0.; 2], [30., -30.]).is_finite());
}
#[test]
fn actor_score_finite_differences() {
    let mut a = Actor::new(&mut Rng(7));
    let means = [0.2, -0.3];
    let z = [0.4, -0.8];
    let (dm, ds) = a.score(means, z);
    let eps = 0.001;
    for i in 0..2 {
        let mut hi = means;
        let mut lo = means;
        hi[i] += eps;
        lo[i] -= eps;
        near(
            dm[i],
            (a.log_prob(hi, z) - a.log_prob(lo, z)) / (2. * eps),
            0.001,
        );
        let old = a.log_std[i];
        a.log_std[i] = old + eps;
        let high = a.log_prob(means, z);
        a.log_std[i] = old - eps;
        let low = a.log_prob(means, z);
        a.log_std[i] = old;
        near(ds[i], (high - low) / (2. * eps), 0.001);
    }
}
#[test]
fn all_network_gradients_finite_differences() {
    for outputs in [1, 2] {
        let mut n = Network::new(outputs, &mut Rng(12));
        let x = core::array::from_fn(|i| 0.1 + i as f32 * 0.03);
        let dy = [0.7, -0.4];
        let c = n.forward(&x);
        let mut grad = [0.; MAX_PARAMS];
        n.backward(&c, dy, &mut grad);
        let eps = 0.002;
        for (i, g) in grad.iter().enumerate().take(n.len()) {
            let old = n.weights[i];
            n.weights[i] = old + eps;
            let hi = n.forward(&x).y;
            n.weights[i] = old - eps;
            let lo = n.forward(&x).y;
            n.weights[i] = old;
            let numerical = (0..outputs)
                .map(|j| dy[j] * (hi[j] - lo[j]) / (2. * eps))
                .sum::<f32>();
            assert!(
                (g - numerical).abs() < 0.002 + 0.02 * g.abs(),
                "output={outputs} param={i} analytic={g} numeric={numerical}"
            );
        }
    }
}
#[test]
fn critic_can_regress_value() {
    let mut c = Critic::new(&mut Rng(19));
    let mut opt: Adam = Adam::default();
    let x = [0.2; 12];
    let before = (c.value(&x) - 2.).abs();
    for _ in 0..200 {
        let cache = c.net.forward(&x);
        let mut g = [0.; MAX_PARAMS];
        c.net.backward(&cache, [cache.y[0] - 2., 0.], &mut g);
        let len = c.net.len();
        opt.update(&mut c.net.weights[..len], &g[..len], 0.001, 0.5);
    }
    assert!((c.value(&x) - 2.).abs() < before * 0.1);
}
#[test]
fn gae_bootstrap_terminal_truncation() {
    let mut b = Buffer::<3>::default();
    b.push(Transition {
        reward: 1.,
        value: 0.5,
        next_value: 2.,
        truncated: true,
        ..Transition::ZERO
    });
    b.push(Transition {
        reward: 3.,
        value: 2.,
        next_value: 900.,
        terminal: true,
        ..Transition::ZERO
    });
    b.push(Transition {
        reward: 4.,
        value: 1.,
        next_value: 5.,
        ..Transition::ZERO
    });
    gae::estimate(&mut b, 0.9, 0.95);
    near(b.returns[0], 2.8, 1e-5);
    near(b.returns[1], 3., 1e-5);
    near(b.returns[2], 8.5, 1e-5);
}
#[test]
fn gae_recursion() {
    let mut b = Buffer::<2>::default();
    b.push(Transition {
        reward: 1.,
        ..Transition::ZERO
    });
    b.push(Transition {
        reward: 2.,
        terminal: true,
        ..Transition::ZERO
    });
    gae::estimate(&mut b, 0.9, 1.);
    near(b.returns[0], 2.8, 1e-5);
}
#[test]
fn ppo_clipping_gradient_direction() {
    let (_, positive) = surrogate(0., 0., 1., 0.2);
    assert!(positive < 0.);
    let (_, negative) = surrogate(0., 0., -1., 0.2);
    assert!(negative > 0.);
    assert_eq!(surrogate(libm::logf(1.3), 0., 1., 0.2).1, 0.);
    assert_eq!(surrogate(libm::logf(0.7), 0., -1., 0.2).1, 0.);
    assert!(surrogate(libm::logf(0.7), 0., 1., 0.2).1 < 0.);
    assert!(surrogate(libm::logf(1.3), 0., -1., 0.2).1 > 0.);
}
#[test]
fn ppo_actual_update_increases_good_action_probability() {
    let mut p = Ppo::new(4);
    let x = [0.2; 12];
    let a = p.actor.action(&x, &mut p.rng, true);
    let old = a.log_prob;
    let mut b = Buffer::<1>::default();
    b.push(Transition {
        state: x,
        latent: a.latent,
        action: a.bounded,
        old_log_prob: old,
        ..Transition::ZERO
    });
    b.advantages[0] = 1.;
    p.batch(&b, &[0]);
    assert!(p.actor.log_prob(p.actor.net.forward(&x).y, a.latent) > old);
}
#[test]
fn checkpoint_roundtrip_and_corruption() {
    let mut p = Ppo::new(5);
    p.actor_opt.step = 9;
    p.actor_opt.m[10] = 0.7;
    p.actor.net.weights[10] = 0.8;
    let mut bytes = vec![0; persistence::BYTES];
    persistence::encode(&p, &mut bytes).unwrap();
    let mut q = Ppo::new(6);
    persistence::decode(&bytes, &mut q).unwrap();
    assert_eq!(p.actor.net.weights, q.actor.net.weights);
    assert_eq!(p.actor_opt.m, q.actor_opt.m);
    assert_eq!(q.actor_opt.step, 9);
    assert_eq!(q.rng.0, p.rng.0);
    bytes[100] ^= 1;
    assert_eq!(persistence::decode(&bytes, &mut q), Err(Error::Integrity));
}
struct Ram {
    slots: [Vec<u8>; 2],
    fail: bool,
}
impl Storage for Ram {
    fn read(&mut self, s: usize, out: &mut [u8]) -> Result<(), Error> {
        out.copy_from_slice(&self.slots[s]);
        Ok(())
    }
    fn erase(&mut self, s: usize) -> Result<(), Error> {
        self.slots[s].fill(255);
        Ok(())
    }
    fn write(&mut self, s: usize, o: usize, b: &[u8]) -> Result<(), Error> {
        if self.fail && o == 0 {
            return Err(Error::Storage);
        }
        self.slots[s][o..o + b.len()].copy_from_slice(b);
        Ok(())
    }
}
#[test]
fn interrupted_checkpoint_restores_other_slot() {
    let mut ram = Ram {
        slots: [vec![255; persistence::BYTES], vec![255; persistence::BYTES]],
        fail: false,
    };
    let p = Ppo::new(8);
    let mut scratch = vec![0; persistence::BYTES];
    persistence::save(&mut ram, 0, &p, &mut scratch).unwrap();
    ram.fail = true;
    assert_eq!(
        persistence::save(&mut ram, 1, &p, &mut scratch),
        Err(Error::Storage)
    );
    let mut q = Ppo::new(9);
    assert_eq!(
        persistence::restore(&mut ram, 1, &mut q, &mut scratch),
        Ok(0)
    );
    assert_eq!(p.actor.net.weights, q.actor.net.weights);
}
#[test]
fn transition_requires_servo_ack_and_post_action_capture() {
    let mut e = Engine::new(2);
    e.set_mode(Mode::Training);
    let r = Received {
        packet: packet(1, 100_000, 0.5),
        arrival_us: 100_000,
    };
    let limits = [[-60., 60.]; 2];
    e.receive(r, 100_000, [0.; 2], limits, 0, 0);
    let generation = e.command.generation;
    let r = Received {
        packet: packet(2, 110_000, 0.4),
        arrival_us: 140_000,
    };
    e.receive(r, 140_000, [0.; 2], limits, generation, 120_000);
    assert_eq!(e.buffer.len, 0);
    let r = Received {
        packet: packet(3, 350_000, 0.3),
        arrival_us: 350_000,
    };
    e.receive(r, 350_000, [0.; 2], limits, generation, 120_000);
    assert_eq!(e.buffer.len, 1);
    assert_eq!(e.buffer.data[0].state[0], 0.5);
    assert_eq!(e.buffer.data[0].next[0], 0.3);
}
#[test]
fn timeout_does_not_fabricate_reward() {
    let mut e = Engine::new(2);
    e.set_mode(Mode::Training);
    e.receive(
        Received {
            packet: packet(1, 100_000, 0.5),
            arrival_us: 100_000,
        },
        100_000,
        [0.; 2],
        [[-60., 60.]; 2],
        0,
        0,
    );
    e.timeout(1_000_000);
    assert_eq!(e.buffer.len, 0);
    assert!(!e.command.enabled);
}
#[test]
fn simulation_learning_improves_on_held_out_targets() {
    let mut p = Ppo::new(7);
    let mut env = simulation::Environment::new(107);
    let before = simulation::evaluate(&p, 9911, 10);
    let mut b = Buffer::<128>::default();
    for _ in 0..180 {
        simulation::rollout(&mut p, &mut env, &mut b);
        let mut indices = p.prepare(&mut b);
        for _ in 0..3 {
            p.shuffle(&mut indices);
            for ids in indices.chunks(32) {
                p.batch(&b, ids);
            }
        }
    }
    let after = simulation::evaluate(&p, 9911, 10);
    assert!(after > before + 0.15, "before={before} after={after}");
}

#[test]
fn gap_before_reacquisition_does_not_create_transition() {
    let mut e = Engine::new(1);
    e.set_mode(Mode::Training);
    let limits = [[-60., 60.]; 2];
    e.receive(
        Received {
            packet: packet(1, 100_000, 0.8),
            arrival_us: 100_000,
        },
        100_000,
        [0.; 2],
        limits,
        0,
        0,
    );
    let g = e.command.generation;
    e.receive(
        Received {
            packet: packet(2, 1_000_000, -0.7),
            arrival_us: 1_000_000,
        },
        1_000_000,
        [0.; 2],
        limits,
        g,
        120_000,
    );
    assert_eq!(e.buffer.len, 0);
}
#[test]
fn loss_with_zero_target_id_is_terminal() {
    let mut e = Engine::new(1);
    e.set_mode(Mode::Training);
    let limits = [[-60., 60.]; 2];
    e.receive(
        Received {
            packet: packet(1, 100_000, 0.5),
            arrival_us: 100_000,
        },
        100_000,
        [0.; 2],
        limits,
        0,
        0,
    );
    let g = e.command.generation;
    let mut p = packet(2, 350_000, 0.);
    p.visible = false;
    p.target = 0;
    e.receive(
        Received {
            packet: p,
            arrival_us: 350_000,
        },
        350_000,
        [0.; 2],
        limits,
        g,
        120_000,
    );
    assert_eq!(e.buffer.len, 1);
    assert!(e.buffer.data[0].terminal);
    assert!(!e.command.enabled);
}
#[test]
fn reset_reproduces_initial_model_without_replacing_storage() {
    let mut p = Ppo::new(4);
    p.actor.net.weights[0] = 100.;
    p.reset(4);
    let q = Ppo::new(4);
    assert_eq!(p.actor.net.weights, q.actor.net.weights);
    assert_eq!(p.critic.net.weights, q.critic.net.weights);
    assert_eq!(p.rng.0, q.rng.0);
}

#[test]
fn checked_in_policy_is_valid_and_tracks_held_out_targets() {
    let mut p = Ppo::new(99);
    persistence::decode(include_bytes!("../models/simulation-seed7.bin"), &mut p).unwrap();
    let result = simulation::evaluate_metrics(&p, 9911, 20, false);
    assert!(result.mean_reward > 0.07);
    assert!(result.mean_error_squared < 0.02);
}

#[test]
fn optimizer_clips_gradient_norm() {
    let mut opt: Adam<2> = Adam::default();
    let mut weights = [0.; 2];
    let norm = opt.update(&mut weights, &[3., 4.], 0.001, 0.5);
    near(norm, 5., 1e-6);
    near(libm::sqrtf(opt.m.iter().map(|v| v * v).sum()), 0.05, 1e-6);
}

#[test]
fn fixed_rollout_rejects_overflow() {
    let mut b = Buffer::<1>::default();
    assert!(b.push(Transition::ZERO));
    assert!(!b.push(Transition::ZERO));
    assert_eq!(b.len, 1);
}

#[test]
fn pd_baseline_does_not_depend_on_learned_value_function() {
    let mut e = Engine::new(1);
    e.set_mode(Mode::Pd);
    e.ppo.critic.net.weights.fill(f32::NAN);
    e.receive(
        Received {
            packet: packet(1, 100_000, 0.5),
            arrival_us: 100_000,
        },
        100_000,
        [0.; 2],
        [[-60., 60.]; 2],
        0,
        0,
    );
    assert!(e.command.enabled);
    assert!(e.command.action[0] > 0.);
    assert_eq!(e.mode, Mode::Pd);
}

#[test]
fn pd_vertical_setpoint_aims_camera_lower() {
    let mut pd = rl_servo::control::pd::Pd::default();
    pd.setpoint[1] = -0.2;
    let mut observation = [0.; 12];
    assert!(pd.action(&observation)[1] > 0.);
    observation[1] = -0.2;
    assert_eq!(pd.action(&observation), [0.; 2]);
    observation[1] = -0.4;
    assert!(pd.action(&observation)[1] < 0.);
}
