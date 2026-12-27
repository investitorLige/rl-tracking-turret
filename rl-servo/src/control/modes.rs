#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Idle,
    Manual,
    Pd,
    Training,
    Evaluation,
}
impl Mode {
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "idle" => Some(Self::Idle),
            "manual" => Some(Self::Manual),
            "pd" => Some(Self::Pd),
            "train" => Some(Self::Training),
            "eval" => Some(Self::Evaluation),
            _ => None,
        }
    }
}
