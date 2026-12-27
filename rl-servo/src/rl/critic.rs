use super::network::{Network, Rng};
use crate::tracking::observation::Observation;
#[derive(Clone)]
pub struct Critic {
    pub net: Network,
}
impl Critic {
    pub fn new(rng: &mut Rng) -> Self {
        Self {
            net: Network::new(1, rng),
        }
    }
    pub fn value(&self, o: &Observation) -> f32 {
        self.net.forward(o).y[0]
    }
}
