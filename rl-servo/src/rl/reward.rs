#[derive(Clone, Copy)]
pub struct Reward {
    pub error: f32,
    pub progress: f32,
    pub action: f32,
    pub smooth: f32,
    pub lost: f32,
    pub centered: f32,
}
impl Default for Reward {
    fn default() -> Self {
        Self::EMPTY
    }
}
impl Reward {
    pub(crate) const EMPTY: Self = {
        Self {
            error: 1.,
            progress: 0.3,
            action: 0.01,
            smooth: 0.02,
            lost: 1.,
            centered: 0.1,
        }
    };
}
impl Reward {
    pub fn calculate(
        &self,
        previous: [f32; 2],
        next: [f32; 2],
        action: [f32; 2],
        previous_action: [f32; 2],
        visible: bool,
    ) -> f32 {
        let sq = |a: [f32; 2]| a[0] * a[0] + a[1] * a[1];
        let d = sq(next);
        -self.error * d + self.progress * (libm::sqrtf(sq(previous)) - libm::sqrtf(d))
            - self.action * sq(action)
            - self.smooth
                * sq([
                    action[0] - previous_action[0],
                    action[1] - previous_action[1],
                ])
            + if !visible {
                -self.lost
            } else if d < 0.01 {
                self.centered
            } else {
                0.
            }
    }
}
