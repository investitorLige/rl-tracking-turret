use rl_servo::{
    rl::{buffer::Buffer, persistence, ppo::Ppo},
    simulation::{self, Environment},
};
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let updates = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(400);
    let seed = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(7);
    let mut p = Ppo::new(seed);
    let mut env = Environment::new(seed + 100);
    let mut b = Buffer::<128>::default();
    let before = simulation::evaluate(&p, 2026, 20);
    println!("seed={seed} before_mean_reward={before:.5}");
    for update in 0..updates {
        simulation::rollout(&mut p, &mut env, &mut b);
        let mut indices = p.prepare(&mut b);
        for _ in 0..3 {
            p.shuffle(&mut indices);
            for batch in indices.chunks(32) {
                p.batch(&b, batch);
            }
        }
        if update % 50 == 49 {
            println!(
                "update={} mean_reward={:.5} kl={:.5}",
                update + 1,
                simulation::evaluate(&p, 2026, 20),
                p.metrics.kl / p.metrics.batches.max(1) as f32
            );
        }
    }
    let after = simulation::evaluate(&p, 2026, 20);
    let held_before = simulation::evaluate(&Ppo::new(seed), 9911, 20);
    let held_after = simulation::evaluate(&p, 9911, 20);
    println!("after={after:.5} held_out_before={held_before:.5} held_out_after={held_after:.5}");
    let initial = simulation::evaluate_metrics(&Ppo::new(seed), 9911, 20, false);
    let learned = simulation::evaluate_metrics(&p, 9911, 20, false);
    let baseline = simulation::evaluate_metrics(&p, 9911, 20, true);
    println!(
        "held_out_initial={initial:?}\nheld_out_learned={learned:?}\nheld_out_pd={baseline:?}"
    );
    assert!(
        learned.mean_error_squared < initial.mean_error_squared * 0.5,
        "tracking error did not improve sufficiently"
    );
    if let Some(path) = args.get(3) {
        let mut bytes = vec![0; persistence::BYTES];
        persistence::encode(&p, &mut bytes).unwrap();
        std::fs::write(path, bytes).unwrap();
    }
    assert!(
        after > before + 0.05 && held_after > held_before + 0.05,
        "policy failed to improve tracking reward"
    );
}
