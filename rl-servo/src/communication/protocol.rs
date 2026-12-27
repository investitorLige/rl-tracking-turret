//! Fixed 48-byte little-endian wire format. No casts of packed structures.
use crate::config::MAX_CAPTURE_TO_SEND_US;
pub const LENGTH: usize = 48;
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Packet {
    pub session: u32,
    pub sequence: u32,
    pub target: u32,
    pub capture_us: u64,
    pub capture_to_send_us: u32,
    pub error: [f32; 2],
    pub confidence: f32,
    pub visible: bool,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PacketError {
    Length,
    Header,
    Checksum,
    Numeric,
    Age,
    Order,
}
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb88320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}
impl Packet {
    pub fn encode(&self) -> [u8; LENGTH] {
        let mut b = [0u8; LENGTH];
        b[..4].copy_from_slice(&[b'R', b'S', 1, self.visible as u8]);
        b[4..8].copy_from_slice(&self.session.to_le_bytes());
        b[8..12].copy_from_slice(&self.sequence.to_le_bytes());
        b[12..16].copy_from_slice(&self.target.to_le_bytes());
        b[16..24].copy_from_slice(&self.capture_us.to_le_bytes());
        b[24..28].copy_from_slice(&self.capture_to_send_us.to_le_bytes());
        b[28..32].copy_from_slice(&self.error[0].to_le_bytes());
        b[32..36].copy_from_slice(&self.error[1].to_le_bytes());
        b[36..40].copy_from_slice(&self.confidence.to_le_bytes());
        let crc = crc32(&b[..44]);
        b[44..].copy_from_slice(&crc.to_le_bytes());
        b
    }
    pub fn decode(b: &[u8]) -> Result<Self, PacketError> {
        if b.len() != LENGTH {
            return Err(PacketError::Length);
        }
        if b[..3] != [b'R', b'S', 1] || b[3] > 1 || b[40..44] != [0; 4] {
            return Err(PacketError::Header);
        }
        let u32at = |i| u32::from_le_bytes(b[i..i + 4].try_into().unwrap());
        if crc32(&b[..44]) != u32at(44) {
            return Err(PacketError::Checksum);
        }
        let p = Self {
            session: u32at(4),
            sequence: u32at(8),
            target: u32at(12),
            capture_us: u64::from_le_bytes(b[16..24].try_into().unwrap()),
            capture_to_send_us: u32at(24),
            error: [f32::from_bits(u32at(28)), f32::from_bits(u32at(32))],
            confidence: f32::from_bits(u32at(36)),
            visible: b[3] != 0,
        };
        if p.error.iter().any(|v| !v.is_finite() || v.abs() > 1.)
            || !p.confidence.is_finite()
            || !(0. ..=1.).contains(&p.confidence)
        {
            return Err(PacketError::Numeric);
        }
        if p.capture_to_send_us > MAX_CAPTURE_TO_SEND_US {
            return Err(PacketError::Age);
        }
        Ok(p)
    }
}
#[derive(Default)]
pub struct Validator {
    last: Option<Packet>,
    retired: [Option<u32>; 4],
    cursor: usize,
    pub missing: u32,
    pub rejected: u32,
}
impl Validator {
    pub fn accept(&mut self, p: Packet) -> Result<(), PacketError> {
        let invalid = self.retired.contains(&Some(p.session))
            || self.last.is_some_and(|old| {
                old.session == p.session
                    && ((p.sequence.wrapping_sub(old.sequence) as i32) <= 0
                        || p.capture_us <= old.capture_us)
            });
        if invalid {
            self.rejected += 1;
            return Err(PacketError::Order);
        }
        if let Some(old) = self.last {
            if old.session == p.session {
                self.missing = self
                    .missing
                    .saturating_add(p.sequence.wrapping_sub(old.sequence) - 1);
            } else {
                self.retired[self.cursor] = Some(old.session);
                self.cursor = (self.cursor + 1) % 4;
            }
        }
        self.last = Some(p);
        Ok(())
    }
}
#[derive(Clone, Copy)]
pub struct Received {
    pub packet: Packet,
    pub arrival_us: u64,
}
impl Received {
    /// Conservative local lower bound; not a synchronized sender clock.
    pub fn capture_lower_bound(&self) -> u64 {
        self.arrival_us.saturating_sub(
            self.packet.capture_to_send_us as u64 + crate::config::LINK_DELAY_BOUND_US,
        )
    }
    pub fn age_us(&self, now: u64) -> u64 {
        now.saturating_sub(self.capture_lower_bound())
    }
}
