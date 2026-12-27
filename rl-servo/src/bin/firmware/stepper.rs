use super::{COMMAND, FEEDBACK, Feedback, METRICS};
use embassy_time::{Instant, Timer};
use esp_hal::{
    delay::Delay,
    gpio::{Level, Output, OutputConfig, OutputPin},
};

// Operator-selected boot travel in either direction, in STEP pulses.
pub(super) static TRAVEL: super::Mutex<super::CriticalSectionRawMutex, super::RefCell<[i16; 2]>> =
    super::Mutex::new(super::RefCell::new([64; 2]));
pub(super) static MANUAL_TARGET: super::Mutex<
    super::CriticalSectionRawMutex,
    super::RefCell<Option<[i32; 2]>>,
> = super::Mutex::new(super::RefCell::new(None));
const PERIOD_US: u64 = 5_000;
const EDGE_DELAY_US: u32 = 5;
const MAX_SPEED: f32 = 200.;
const ACCELERATION: f32 = 400.;

struct Axis<'d> {
    step: Output<'d>,
    dir: Output<'d>,
    positive_dir: Level,
    position: i32,
    velocity: f32,
    fraction: f32,
}

impl<'d> Axis<'d> {
    fn new(step: impl OutputPin + 'd, dir: impl OutputPin + 'd, positive_dir: Level) -> Self {
        Self {
            step: Output::new(step, Level::Low, OutputConfig::default()),
            dir: Output::new(dir, Level::Low, OutputConfig::default()),
            positive_dir,
            position: 0,
            velocity: 0.,
            fraction: 0.,
        }
    }

    fn tick(
        &mut self,
        action: f32,
        dt: f32,
        valid: bool,
        travel: i16,
        target: Option<i32>,
        delay: &Delay,
    ) {
        if !valid {
            self.velocity = 0.;
            self.fraction = 0.;
            return;
        }

        let step = if let Some(target) = target {
            self.velocity = 0.;
            self.fraction = 0.;
            (target - self.position).signum()
        } else {
            let speed_change = ACCELERATION * dt;
            self.velocity +=
                (action * MAX_SPEED - self.velocity).clamp(-speed_change, speed_change);
            self.fraction += self.velocity * dt;
            let step = self.fraction as i32;
            self.fraction -= step as f32;
            step
        };
        if step == 0 {
            return;
        }
        let next = self.position + step;
        let limit = i32::from(travel);
        if !(-limit..=limit).contains(&next) {
            self.velocity = 0.;
            self.fraction = 0.;
            return;
        }

        let level = if step > 0 {
            self.positive_dir
        } else {
            !self.positive_dir
        };
        self.dir.set_level(level);
        delay.delay_micros(EDGE_DELAY_US);
        self.step.set_high();
        delay.delay_micros(EDGE_DELAY_US);
        self.step.set_low();
        self.position = next;
    }
}

pub(super) async fn run(
    pan_step: impl OutputPin,
    pan_dir: impl OutputPin,
    tilt_step: impl OutputPin,
    tilt_dir: impl OutputPin,
) -> ! {
    // On this mount, DIR low corrects a target right of center.
    let mut pan = Axis::new(pan_step, pan_dir, Level::Low);
    let mut tilt = Axis::new(tilt_step, tilt_dir, Level::High);
    let delay = Delay::new();
    let mut last = Instant::now().as_micros();
    let mut generation = 0;
    let mut applied_us = 0;
    FEEDBACK.lock(|f| f.borrow_mut().ready = true);

    loop {
        // No catch-up bursts after delays. Each rising edge is at least a
        // tested jog period apart, and each axis emits at most one per tick.
        Timer::after_micros(PERIOD_US).await;
        let now = Instant::now().as_micros();
        let elapsed = now - last;
        last = now;
        METRICS.lock(|m| {
            let mut m = m.borrow_mut();
            m.max_servo_lateness_us = m
                .max_servo_lateness_us
                .max(elapsed.saturating_sub(PERIOD_US));
        });

        let command = COMMAND.lock(|c| *c.borrow());
        let valid = command.valid(now) && elapsed <= 100_000;
        let dt = elapsed.min(PERIOD_US) as f32 * 1e-6;
        let travel = TRAVEL.lock(|limits| *limits.borrow());
        let target = MANUAL_TARGET.lock(|target| *target.borrow());
        pan.tick(
            command.action[0],
            dt,
            valid,
            travel[0],
            target.map(|p| p[0]),
            &delay,
        );
        tilt.tick(
            command.action[1],
            dt,
            valid,
            travel[1],
            target.map(|p| p[1]),
            &delay,
        );
        if generation != command.generation {
            generation = command.generation;
            applied_us = Instant::now().as_micros();
        }
        FEEDBACK.lock(|f| {
            *f.borrow_mut() = Feedback {
                angles: [pan.position as f32, tilt.position as f32],
                generation,
                applied_us,
                ready: true,
            }
        });
    }
}
