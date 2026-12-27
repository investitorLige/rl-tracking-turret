use super::buffer::Buffer;
pub fn estimate<const N: usize>(b: &mut Buffer<N>, gamma: f32, lambda: f32) {
    let mut carry = 0.;
    for i in (0..b.len).rev() {
        let t = &b.data[i];
        let bootstrap = if t.terminal { 0. } else { t.next_value };
        let delta = t.reward + gamma * bootstrap - t.value;
        carry = delta
            + if t.terminal || t.truncated {
                0.
            } else {
                gamma * lambda * carry
            };
        b.advantages[i] = carry;
        b.returns[i] = carry + t.value;
    }
}
pub fn normalize<const N: usize>(b: &mut Buffer<N>) -> (f32, f32) {
    if b.len == 0 {
        return (0., 0.);
    }
    let mean = b.advantages[..b.len].iter().sum::<f32>() / b.len as f32;
    let var = b.advantages[..b.len]
        .iter()
        .map(|v| (v - mean) * (v - mean))
        .sum::<f32>()
        / b.len as f32;
    let std = libm::sqrtf(var + 1e-8);
    for a in &mut b.advantages[..b.len] {
        *a = (*a - mean) / std;
    }
    (mean, std)
}
