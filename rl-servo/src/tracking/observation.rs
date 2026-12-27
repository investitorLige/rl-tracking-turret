//! Velocity scale: +/-4 image half-widths/s; age: 0..700ms, angles: configured limits.
use crate::{communication::protocol::Received, tracking::history::History};
pub type Observation = [f32; 12];
pub struct ObservationBuilder;
impl ObservationBuilder {
    pub fn build(
        r: Received,
        h: &History,
        now: u64,
        angles: [f32; 2],
        limits: [[f32; 2]; 2],
        previous: [f32; 2],
    ) -> Observation {
        let mut o = [0.; 12];
        o[..2].copy_from_slice(&r.packet.error);
        for j in 0..2 {
            for i in 0..2 {
                o[2 + 2 * j + i] = (h.velocities[j][i] / 4.).clamp(-1., 1.);
            }
        }
        for i in 0..2 {
            let [lo, hi] = limits[i];
            o[6 + i] = if hi > lo {
                (2. * (angles[i] - lo) / (hi - lo) - 1.).clamp(-1., 1.)
            } else {
                0.
            };
            o[8 + i] = previous[i].clamp(-1., 1.);
        }
        o[10] = if r.packet.visible && r.packet.confidence >= 0.4 {
            1.
        } else {
            0.
        };
        o[11] = (r.age_us(now) as f32 / 700_000.).clamp(0., 1.);
        o
    }
}
