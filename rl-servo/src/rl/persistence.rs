//! Transactional, two-slot storage. Header is committed only after payload.
//! Backend implementations must reserve storage outside the firmware image.
use super::{network::MAX_PARAMS, ppo::Ppo};
use crate::communication::protocol::crc32;
pub const FLOATS: usize = MAX_PARAMS * 6 + 8; // six full arrays plus two log-std moments, log-std and learning rates
pub const BYTES: usize = 32 + FLOATS * 4;
#[derive(Debug, PartialEq)]
pub enum Error {
    Length,
    Header,
    Integrity,
    Numeric,
    Storage,
}
pub fn encode(p: &Ppo, out: &mut [u8]) -> Result<(), Error> {
    if out.len() != BYTES {
        return Err(Error::Length);
    }
    out.fill(0);
    out[..8].copy_from_slice(b"RLPPO002");
    out[8..12].copy_from_slice(&[12, 32, 32, 2]);
    out[12..16].copy_from_slice(&p.actor_opt.step.to_le_bytes());
    out[16..20].copy_from_slice(&p.critic_opt.step.to_le_bytes());
    out[20..24].copy_from_slice(&p.std_opt.step.to_le_bytes());
    out[24..28].copy_from_slice(&p.rng.0.to_le_bytes());
    let mut at = 32;
    for a in [
        &p.actor.net.weights[..],
        &p.critic.net.weights[..],
        &p.actor_opt.m[..],
        &p.actor_opt.v[..],
        &p.critic_opt.m[..],
        &p.critic_opt.v[..],
        &p.std_opt.m[..],
        &p.std_opt.v[..],
        &p.actor.log_std[..],
        &[p.actor_lr, p.critic_lr][..],
    ] {
        for &v in a {
            if !v.is_finite() {
                return Err(Error::Numeric);
            }
            out[at..at + 4].copy_from_slice(&v.to_le_bytes());
            at += 4;
        }
    }
    let c = crc32(&out[32..]) ^ crc32(&out[..28]);
    out[28..32].copy_from_slice(&c.to_le_bytes());
    Ok(())
}
pub fn decode(data: &[u8], p: &mut Ppo) -> Result<(), Error> {
    if data.len() != BYTES {
        return Err(Error::Length);
    }
    if &data[..8] != b"RLPPO002" || data[8..12] != [12, 32, 32, 2] {
        return Err(Error::Header);
    }
    let word = |at| u32::from_le_bytes(data[at..at + 4].try_into().unwrap());
    if crc32(&data[32..]) ^ crc32(&data[..28]) != word(28) {
        return Err(Error::Integrity);
    }
    for chunk in data[32..].chunks_exact(4) {
        if !f32::from_le_bytes(chunk.try_into().unwrap()).is_finite() {
            return Err(Error::Numeric);
        }
    }
    // Validate all semantic constraints before mutating the live policy.
    let get = |i| f32::from_bits(word(32 + i * 4));
    for base in [3 * MAX_PARAMS, 5 * MAX_PARAMS] {
        for i in 0..MAX_PARAMS {
            if get(base + i) < 0. {
                return Err(Error::Numeric);
            }
        }
    }
    for i in 0..2 {
        if get(6 * MAX_PARAMS + 2 + i) < 0. {
            return Err(Error::Numeric);
        }
    }
    for i in 0..2 {
        if !(-3. ..=0.5).contains(&get(6 * MAX_PARAMS + 4 + i)) {
            return Err(Error::Numeric);
        }
    }
    for i in 2..4 {
        if !(0. ..=0.01).contains(&get(6 * MAX_PARAMS + 4 + i)) {
            return Err(Error::Numeric);
        }
    }
    let mut at = 32;
    let mut lr = [0.; 2];
    for a in [
        &mut p.actor.net.weights[..],
        &mut p.critic.net.weights[..],
        &mut p.actor_opt.m[..],
        &mut p.actor_opt.v[..],
        &mut p.critic_opt.m[..],
        &mut p.critic_opt.v[..],
        &mut p.std_opt.m[..],
        &mut p.std_opt.v[..],
        &mut p.actor.log_std[..],
        &mut lr[..],
    ] {
        for v in a {
            *v = f32::from_bits(word(at));
            at += 4;
        }
    }
    p.actor_opt.step = word(12);
    p.critic_opt.step = word(16);
    p.std_opt.step = word(20);
    p.rng.0 = word(24);
    p.actor_lr = lr[0];
    p.critic_lr = lr[1];
    Ok(())
}
pub trait Storage {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Result<(), Error>;
    fn erase(&mut self, slot: usize) -> Result<(), Error>;
    fn write(&mut self, slot: usize, offset: usize, data: &[u8]) -> Result<(), Error>;
}
pub fn save(
    storage: &mut impl Storage,
    slot: usize,
    p: &Ppo,
    scratch: &mut [u8],
) -> Result<(), Error> {
    encode(p, scratch)?;
    storage.erase(slot)?;
    storage.write(slot, 32, &scratch[32..])?;
    storage.write(slot, 0, &scratch[..32])
}
pub fn restore(
    storage: &mut impl Storage,
    preferred: usize,
    p: &mut Ppo,
    scratch: &mut [u8],
) -> Result<usize, Error> {
    for slot in [preferred, 1 - preferred] {
        if storage.read(slot, scratch).is_ok() && decode(scratch, p).is_ok() {
            return Ok(slot);
        }
    }
    Err(Error::Integrity)
}
