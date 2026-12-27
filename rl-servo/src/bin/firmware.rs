#![no_std]
#![no_main]
use core::cell::RefCell;
use embassy_executor::Spawner;
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    channel::Channel,
};
#[cfg(any(not(feature = "stepper-tracking"), feature = "pd-one-shot"))]
use embassy_time::{Duration, Ticker};
use embassy_time::{Instant, Timer};
use esp_hal::{clock::CpuClock, timer::timg::TimerGroup, usb::usb_serial_jtag::UsbSerialJtag};
#[cfg(not(feature = "stepper-tracking"))]
use esp_hal::{
    gpio::{AnyPin, DriveMode},
    ledc::{
        LSGlobalClkSource, Ledc, LowSpeed,
        channel::{self, ChannelHW, ChannelIFace},
        timer::{self, TimerIFace},
    },
    time::Rate,
};
#[cfg(not(feature = "stepper-tracking"))]
use rl_servo::servo::controller::ServoController;
use rl_servo::{
    communication::esp_now::{self, LATEST, METRICS},
    config,
    control::{engine::Engine, modes::Mode},
    rl::{persistence, ppo::Batch},
    servo::safety::Command,
};
#[cfg(feature = "stepper-tracking")]
#[path = "firmware/camera_debug.rs"]
mod camera_debug;
#[cfg(feature = "stepper-tracking")]
#[path = "firmware/stepper.rs"]
mod stepper;
use static_cell::ConstStaticCell;
esp_bootloader_esp_idf::esp_app_desc!();
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    esp_println::println!("PANIC {}", info);
    esp_hal::system::software_reset();
}
static COMMAND: Mutex<CriticalSectionRawMutex, RefCell<Command>> =
    Mutex::new(RefCell::new(Command::IDLE));
#[derive(Clone, Copy)]
struct Feedback {
    angles: [f32; 2],
    generation: u32,
    applied_us: u64,
    ready: bool,
}
static FEEDBACK: Mutex<CriticalSectionRawMutex, RefCell<Feedback>> =
    Mutex::new(RefCell::new(Feedback {
        angles: [0.; 2],
        generation: 0,
        applied_us: 0,
        ready: false,
    }));
#[derive(Clone, Copy)]
enum Request {
    Mode(Mode),
    Position([f32; 2]),
    #[cfg(feature = "stepper-tracking")]
    Travel([i16; 2]),
    #[cfg(feature = "stepper-tracking")]
    Jog([f32; 2]),
    Pause,
    Save,
    Reset,
    Load,
    Chunk(usize, [u8; 32], usize),
    Verbosity(u8),
}
static REQUESTS: Channel<CriticalSectionRawMutex, Request, 8> = Channel::new();
// Large values must be initialized in static storage before the executor starts.
static ENGINE: ConstStaticCell<Engine> = ConstStaticCell::new(Engine::UNSEEDED);
static CHECKPOINT: ConstStaticCell<[u8; persistence::BYTES]> =
    ConstStaticCell::new([0; persistence::BYTES]);
static UPLOADED: ConstStaticCell<[u8; persistence::BYTES]> =
    ConstStaticCell::new([0; persistence::BYTES]);
static BATCH: ConstStaticCell<Batch> = ConstStaticCell::new(Batch::new());
#[cfg(feature = "pd-one-shot")]
#[repr(u8)]
enum PdStatus {
    Armed,
    Active,
    Finished,
    Expired,
    Cancelled,
}
#[cfg(feature = "pd-one-shot")]
static PD_STATUS: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(PdStatus::Armed as u8);

#[cfg(feature = "pd-one-shot")]
fn set_pd_status(status: PdStatus) {
    PD_STATUS.store(status as u8, core::sync::atomic::Ordering::Relaxed);
}

#[cfg(feature = "pd-one-shot")]
#[embassy_executor::task]
async fn report_pd_status(mut sender: esp_radio::esp_now::EspNowSender, peer: [u8; 6]) {
    let mut ticker = Ticker::every(Duration::from_millis(500));
    loop {
        ticker.next().await;
        // PD01, state, outputs configured, pan/tilt centidegrees, and accepted RX count.
        let feedback = FEEDBACK.lock(|f| *f.borrow());
        let rx = METRICS.lock(|m| m.borrow().received);
        let mut packet = [0; 14];
        packet[..4].copy_from_slice(b"PD01");
        packet[4] = PD_STATUS.load(core::sync::atomic::Ordering::Relaxed);
        packet[5] = u8::from(feedback.ready);
        packet[6..8].copy_from_slice(&((feedback.angles[0] * 100.) as i16).to_le_bytes());
        packet[8..10].copy_from_slice(&((feedback.angles[1] * 100.) as i16).to_le_bytes());
        packet[10..14].copy_from_slice(&rx.to_le_bytes());
        let _ = sender.send_async(&peer, &packet).await;
    }
}

#[esp_hal::main]
async fn main(spawner: Spawner) -> ! {
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::_240MHz));
    esp_alloc::heap_allocator!(size:96*1024);
    esp_rtos::start(TimerGroup::new(p.TIMG0).timer0, p.FROM_CPU_INTR0);
    // The controller initializes and starts its default station configuration.
    // ESP-NOW's handles keep the radio alive independently of this controller.
    let wifi = esp_radio::wifi::WifiController::new(p.WIFI, Default::default()).unwrap();
    let (manager, _sender, receiver) = wifi.esp_now().split();
    manager.set_channel(config::WIFI_CHANNEL).unwrap();
    #[cfg(any(feature = "pd-one-shot", feature = "stepper-tracking"))]
    if let Some(peer_address) = config::PEER_MAC {
        use esp_radio::esp_now::{EspNowWifiInterface, PeerInfo};
        let peer = PeerInfo {
            interface: EspNowWifiInterface::Station,
            peer_address,
            lmk: None,
            channel: Some(config::WIFI_CHANNEL),
            encrypt: false,
        };
        match manager.add_peer(peer) {
            Ok(()) => {
                #[cfg(feature = "stepper-tracking")]
                spawner.spawn(camera_debug::run(_sender, peer_address).unwrap());
                #[cfg(all(feature = "pd-one-shot", not(feature = "stepper-tracking")))]
                spawner.spawn(report_pd_status(_sender, peer_address).unwrap());
            }
            Err(error) => esp_println::println!("Camera peer registration error: {:?}", error),
        }
    }
    spawner.spawn(esp_now::receive(receiver).unwrap());
    let usb = UsbSerialJtag::new(p.USB_DEVICE);
    spawner.spawn(serial(usb).unwrap());
    let engine = ENGINE.take();
    engine.ppo.reset(0x81234);
    #[cfg(feature = "stepper-tracking")]
    {
        // Frame lower by keeping the person 10% of image height above its center.
        engine.pd.setpoint[1] = -0.2;
        engine.evaluation_deadband = [0.025, 0.08];
        engine.evaluation_gain[1] = 0.35;
    }
    spawner.spawn(policy(engine, CHECKPOINT.take(), UPLOADED.take(), BATCH.take()).unwrap());
    #[cfg(feature = "stepper-tracking")]
    stepper::run(p.GPIO4, p.GPIO5, p.GPIO6, p.GPIO7).await;
    #[cfg(not(feature = "stepper-tracking"))]
    run_pwm(p.LEDC).await
}

#[cfg(not(feature = "stepper-tracking"))]
async fn run_pwm(peripheral: esp_hal::peripherals::LEDC<'static>) -> ! {
    let mut ledc = Ledc::new(peripheral);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let wiring = match (
        config::PAN_GPIO,
        config::TILT_GPIO,
        config::PAN,
        config::TILT,
    ) {
        (Some(pan), Some(tilt), Some(a), Some(b))
            if pan != tilt && allowed_gpio(pan) && allowed_gpio(tilt) =>
        {
            ServoController::new([a, b]).map(|s| (pan, tilt, s))
        }
        _ => None,
    };
    let Some((pan_pin, tilt_pin, mut servo)) = wiring else {
        esp_println::println!("PWM DISABLED: configure GPIOs and per-axis calibration");
        loop {
            Timer::after_secs(60).await;
        }
    };
    let mut pwm_timer = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    pwm_timer
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty14Bit,
            frequency: Rate::from_hz(50),
            clock_source: timer::LSClockSource::APBClk,
        })
        .unwrap();
    // Only these pins are claimed; no other task accesses GPIO peripherals.
    let mut pan = ledc.channel(channel::Number::Channel0, unsafe { AnyPin::steal(pan_pin) });
    let mut tilt = ledc.channel(channel::Number::Channel1, unsafe {
        AnyPin::steal(tilt_pin)
    });
    for channel in [&mut pan, &mut tilt] {
        channel
            .configure(channel::config::Config {
                timer: &pwm_timer,
                duty_pct: 0,
                drive_mode: DriveMode::PushPull,
            })
            .unwrap();
    }
    FEEDBACK.lock(|f| {
        *f.borrow_mut() = Feedback {
            angles: servo.angles,
            generation: 0,
            applied_us: 0,
            ready: true,
        }
    });
    let mut ticker = Ticker::every(Duration::from_millis(20));
    let mut last = Instant::now().as_micros();
    let mut generation = 0;
    let mut last_pulses = None;
    loop {
        ticker.next().await;
        let now = Instant::now().as_micros();
        let dt = (now - last) as f32 * 1e-6;
        let late = now.saturating_sub(last + 20_000);
        last = now;
        METRICS.lock(|m| {
            let mut m = m.borrow_mut();
            m.max_servo_lateness_us = m.max_servo_lateness_us.max(late);
        });
        let command = COMMAND.lock(|c| *c.borrow());
        let valid = command.valid(now);
        servo.tick(command.action, dt, valid);
        let applied_us = if generation != command.generation {
            generation = command.generation;
            now
        } else {
            FEEDBACK.lock(|f| f.borrow().applied_us)
        };
        // Idle holds the last commanded position after first explicit activation.
        if valid || last_pulses.is_some() {
            let pulses = servo.pulses();
            if last_pulses.is_none_or(|last: [u16; 2]| last[0] != pulses[0]) {
                pan.set_duty_hw(pulses[0] as u32 * 16384 / 20_000);
            }
            if last_pulses.is_none_or(|last| last[1] != pulses[1]) {
                tilt.set_duty_hw(pulses[1] as u32 * 16384 / 20_000);
            }
            last_pulses = Some(pulses);
        }
        FEEDBACK.lock(|f| {
            *f.borrow_mut() = Feedback {
                angles: servo.angles,
                generation,
                applied_us,
                ready: true,
            }
        });
    }
}
// Excludes flash/PSRAM, USB, strapping and input-only pins on the assumed N16R8.
#[cfg(not(feature = "stepper-tracking"))]
fn allowed_gpio(pin: u8) -> bool {
    matches!(pin,1|2|4..=18|21|38..=42|47|48)
}
#[embassy_executor::task]
async fn serial(mut usb: UsbSerialJtag<'static, esp_hal::Blocking>) {
    let mut line = [0u8; 160];
    let mut n = 0;
    let mut overflow = false;
    loop {
        for _ in 0..32 {
            let Ok(byte) = usb.read_byte() else {
                break;
            };
            if byte == b'\n' || byte == b'\r' {
                if n > 0 && !overflow {
                    if let Ok(s) = core::str::from_utf8(&line[..n]) {
                        #[cfg(feature = "stepper-tracking")]
                        if s.trim() == "cam status" {
                            camera_debug::request();
                            n = 0;
                            continue;
                        }
                        if let Some(r) = parse(s) {
                            if REQUESTS.try_send(r).is_err() {
                                esp_println::println!("ERR command queue full");
                            }
                        } else {
                            esp_println::println!("ERR command");
                        }
                    }
                }
                n = 0;
                overflow = false;
            } else if n < line.len() {
                line[n] = byte;
                n += 1;
            } else {
                overflow = true;
            }
        }
        Timer::after_millis(5).await;
    }
}
fn parse(s: &str) -> Option<Request> {
    if let Some(mode) = Mode::parse(s) {
        return Some(Request::Mode(mode));
    }
    #[cfg(feature = "stepper-tracking")]
    if let Some(jog) = match s.as_bytes() {
        [b'a' | b'A'] => Some([-16., 0.]),
        [b'd' | b'D'] => Some([16., 0.]),
        [b'w' | b'W'] => Some([0., -16.]),
        [b's' | b'S'] => Some([0., 16.]),
        _ => None,
    } {
        return Some(Request::Jog(jog));
    }
    match s {
        "pause" => Some(Request::Pause),
        "save" => Some(Request::Save),
        "reset" => Some(Request::Reset),
        "load" => Some(Request::Load),
        _ => {
            let mut words = s.split_ascii_whitespace();
            match words.next()? {
                #[cfg(feature = "stepper-tracking")]
                "travel" => {
                    let pan = words.next()?.parse().ok()?;
                    let tilt = words.next()?.parse().ok()?;
                    if pan > 0 && tilt > 0 && words.next().is_none() {
                        Some(Request::Travel([pan, tilt]))
                    } else {
                        None
                    }
                }
                "position" => {
                    let a = words.next()?.parse::<f32>().ok()?;
                    let b = words.next()?.parse::<f32>().ok()?;
                    if a.is_finite() && b.is_finite() {
                        Some(Request::Position([a, b]))
                    } else {
                        None
                    }
                }
                "verbosity" => Some(Request::Verbosity(words.next()?.parse().ok()?)),
                "chunk" => {
                    let offset = words.next()?.parse::<usize>().ok()?;
                    let hex = words.next()?;
                    if hex.len() > 64 || hex.len() % 2 != 0 {
                        return None;
                    }
                    let mut bytes = [0u8; 32];
                    for (i, pair) in hex.as_bytes().chunks_exact(2).enumerate() {
                        let h = (pair[0] as char).to_digit(16)?;
                        let l = (pair[1] as char).to_digit(16)?;
                        bytes[i] = (h * 16 + l) as u8;
                    }
                    Some(Request::Chunk(offset, bytes, hex.len() / 2))
                }
                _ => None,
            }
        }
    }
}
#[cfg(feature = "stepper-tracking")]
fn stepper_limits() -> [[f32; 2]; 2] {
    stepper::TRAVEL.lock(|limits| {
        limits
            .borrow()
            .map(|limit| [-f32::from(limit), f32::from(limit)])
    })
}
#[embassy_executor::task]
async fn policy(
    e: &'static mut Engine,
    scratch: &'static mut [u8; persistence::BYTES],
    uploaded: &'static mut [u8; persistence::BYTES],
    batch: &'static mut Batch,
) {
    // Optional checkpoint embedded by build.rs. CRC and architecture checked before use.
    let boot: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/boot-policy.bin"));
    if !boot.is_empty() {
        esp_println::println!(
            "boot checkpoint {:?}",
            persistence::decode(boot, &mut e.ppo)
        );
    }
    let mut upload_offset = 0usize;
    let mut seen = None;
    let mut last_log = 0;
    let mut last_received = 0;
    let mut verbosity = 1;
    let mut manual_target = None;
    #[cfg(not(feature = "stepper-tracking"))]
    let limits = match (config::PAN, config::TILT) {
        (Some(a), Some(b)) => [[a.min_deg, a.max_deg], [b.min_deg, b.max_deg]],
        _ => [[-1., 1.]; 2],
    };
    #[cfg(feature = "stepper-tracking")]
    esp_println::println!(
        "STEP/DIR tracking idle. Position units: pulses from boot pose. Manual jogs: W/A/S/D + Enter. Commands: cam status, travel PAN TILT (idle only; default 64 each)."
    );
    esp_println::println!(
        "Tracking idle; commands: idle manual position PAN TILT pd train eval pause save reset chunk OFFSET HEX load verbosity N"
    );
    #[cfg(feature = "pd-one-shot")]
    let mut arm_until = Some(Instant::now().as_micros() + 60_000_000);
    #[cfg(feature = "pd-one-shot")]
    let mut pd_until = None;
    loop {
        let now = Instant::now().as_micros();
        #[cfg(feature = "pd-one-shot")]
        if arm_until.is_some_and(|deadline| now >= deadline) {
            arm_until = None;
            set_pd_status(PdStatus::Expired);
        }
        #[cfg(feature = "pd-one-shot")]
        if pd_until.is_some_and(|deadline| now >= deadline) {
            pd_until = None;
            e.set_mode(Mode::Idle);
            set_pd_status(PdStatus::Finished);
            esp_println::println!("One-shot PD test finished. Holding position.");
        }
        while let Ok(r) = REQUESTS.try_receive() {
            #[cfg(feature = "pd-one-shot")]
            if arm_until.is_some() || pd_until.is_some() {
                arm_until = None;
                pd_until = None;
                e.set_mode(Mode::Idle);
                set_pd_status(PdStatus::Cancelled);
            }
            match r {
                Request::Mode(m) => {
                    e.set_mode(m);
                    manual_target = None;
                    esp_println::println!("mode {:?}", m);
                }
                #[cfg(feature = "stepper-tracking")]
                Request::Travel(travel) => {
                    let feedback = FEEDBACK.lock(|f| *f.borrow());
                    if e.mode == Mode::Idle
                        && feedback.ready
                        && feedback
                            .angles
                            .iter()
                            .zip(travel)
                            .all(|(p, limit)| p.abs() <= f32::from(limit))
                    {
                        stepper::TRAVEL.lock(|limits| *limits.borrow_mut() = travel);
                        esp_println::println!(
                            "Travel limits pan=+/-{} tilt=+/-{} pulses from boot pose",
                            travel[0],
                            travel[1]
                        );
                    } else {
                        esp_println::println!(
                            "ERR travel requires idle and limits that include the current position"
                        );
                    }
                }
                #[cfg(feature = "stepper-tracking")]
                Request::Jog(delta) => {
                    let feedback = FEEDBACK.lock(|f| *f.borrow());
                    if e.mode == Mode::Manual && feedback.ready {
                        let start = manual_target.unwrap_or(feedback.angles);
                        let limits = stepper_limits();
                        let target = core::array::from_fn(|i| {
                            (start[i] + delta[i]).clamp(limits[i][0], limits[i][1])
                        });
                        manual_target = Some(target);
                        esp_println::println!("Jog target pulses {:?}", target);
                    } else {
                        esp_println::println!("ERR WASD requires manual mode");
                    }
                }
                Request::Position(target) => {
                    #[cfg(feature = "stepper-tracking")]
                    let limits = stepper_limits();
                    if e.mode == Mode::Manual
                        && target
                            .iter()
                            .enumerate()
                            .all(|(i, a)| *a >= limits[i][0] && *a <= limits[i][1])
                    {
                        manual_target = Some(target);
                    } else {
                        esp_println::println!(
                            "ERR position requires manual mode and calibrated limits"
                        );
                    }
                }
                Request::Pause => {
                    e.set_mode(Mode::Evaluation);
                    manual_target = None;
                }
                Request::Reset => {
                    e.set_mode(Mode::Idle);
                    e.ppo.reset(0x81234);
                }
                Request::Verbosity(v) => verbosity = v.min(2),
                Request::Save => {
                    e.set_mode(Mode::Idle);
                    COMMAND.lock(|c| *c.borrow_mut() = Command::IDLE);
                    if persistence::encode(&e.ppo, scratch).is_ok() {
                        esp_println::println!("CHECKPOINT_BEGIN {}", scratch.len());
                        for (offset, data) in scratch.chunks(32).enumerate() {
                            let mut hex = [0u8; 64];
                            for (i, b) in data.iter().enumerate() {
                                hex[2 * i] = b"0123456789abcdef"[(b >> 4) as usize];
                                hex[2 * i + 1] = b"0123456789abcdef"[(b & 15) as usize];
                            }
                            esp_println::println!(
                                "CHECKPOINT {} {}",
                                offset * 32,
                                core::str::from_utf8(&hex[..data.len() * 2]).unwrap()
                            );
                            Timer::after_millis(1).await;
                        }
                        esp_println::println!("CHECKPOINT_END");
                    }
                }
                Request::Chunk(offset, bytes, n) => {
                    if offset == 0 {
                        upload_offset = 0;
                    }
                    if offset == upload_offset && offset + n <= uploaded.len() {
                        uploaded[offset..offset + n].copy_from_slice(&bytes[..n]);
                        upload_offset += n;
                        esp_println::println!("ACK {}", upload_offset);
                    } else {
                        esp_println::println!("ERR chunk expected {}", upload_offset);
                    }
                }
                Request::Load => {
                    e.set_mode(Mode::Idle);
                    if upload_offset == uploaded.len() {
                        esp_println::println!(
                            "load {:?}",
                            persistence::decode(uploaded, &mut e.ppo)
                        );
                    } else {
                        esp_println::println!("ERR incomplete checkpoint");
                    }
                }
            }
        }
        let feedback = FEEDBACK.lock(|f| *f.borrow());
        if e.mode == Mode::Manual {
            if let Some(target) = manual_target {
                let action = core::array::from_fn(|i| {
                    let correction = ((target[i] - feedback.angles[i]) * 0.1).clamp(-1., 1.);
                    // Manual targets use the same position coordinates as feedback.
                    #[cfg(feature = "stepper-tracking")]
                    let inverted = false;
                    #[cfg(not(feature = "stepper-tracking"))]
                    let inverted = [config::PAN, config::TILT][i].is_some_and(|axis| axis.inverted);
                    if inverted { -correction } else { correction }
                });
                e.command = Command {
                    action,
                    issued_us: now,
                    enabled: feedback.ready,
                    generation: e.command.generation.wrapping_add(1),
                };
            }
        }
        if let Some(r) = LATEST.lock(|x| *x.borrow()) {
            let key = (r.packet.session, r.packet.sequence);
            if seen != Some(key) {
                seen = Some(key);
                #[cfg(feature = "pd-one-shot")]
                if arm_until.is_some_and(|deadline| now < deadline)
                    && feedback.ready
                    && r.packet.visible
                    && r.packet.confidence >= 0.4
                    && r.age_us(now) <= config::TRACKING_TIMEOUT_US
                {
                    arm_until = None;
                    pd_until = Some(now + 12_000_000);
                    e.set_mode(Mode::Pd);
                    set_pd_status(PdStatus::Active);
                    esp_println::println!("One-shot PD test started.");
                }
                let start = Instant::now();
                if (feedback.ready || e.mode == Mode::Idle) && e.mode != Mode::Manual {
                    #[cfg(feature = "stepper-tracking")]
                    let limits = stepper_limits();
                    e.receive(
                        r,
                        now,
                        feedback.angles,
                        limits,
                        feedback.generation,
                        feedback.applied_us,
                    );
                }
                METRICS.lock(|m| m.borrow_mut().inference_us = start.elapsed().as_micros());
            }
        }
        if e.mode != Mode::Manual {
            e.timeout(now);
        }
        #[cfg(feature = "stepper-tracking")]
        stepper::MANUAL_TARGET.lock(|target| {
            *target.borrow_mut() = manual_target
                .filter(|_| e.mode == Mode::Manual)
                .map(|position| position.map(|p| libm::roundf(p) as i32));
        });
        COMMAND.lock(|c| *c.borrow_mut() = e.command);
        if e.mode == Mode::Training && e.buffer.len == config::ROLLOUT {
            e.pause_rollout();
            COMMAND.lock(|c| *c.borrow_mut() = Command::IDLE);
            let start = Instant::now();
            let mut indices = e.ppo.prepare(&mut e.buffer);
            let mut aborted = false;
            'epochs: for _ in 0..config::EPOCHS {
                e.ppo.shuffle(&mut indices);
                for ids in indices.chunks(config::MINIBATCH) {
                    batch.clear();
                    for &i in ids {
                        if !REQUESTS.is_empty() {
                            aborted = true;
                            break 'epochs;
                        }
                        batch.sample(&e.ppo, &e.buffer, i);
                        Timer::after_micros(1).await;
                    }
                    batch.apply(&mut e.ppo);
                    Timer::after_micros(1).await;
                }
            }
            METRICS.lock(|m| m.borrow_mut().training_us = start.elapsed().as_micros());
            e.buffer.clear();
            if aborted {
                e.set_mode(Mode::Idle);
            } // Process pending serial request next iteration.
            seen = LATEST.lock(|x| x.borrow().map(|r| (r.packet.session, r.packet.sequence)));
            esp_println::println!(
                "PPO {:?} train_us={} aborted={}",
                e.ppo.metrics,
                start.elapsed().as_micros(),
                aborted
            );
        }
        if verbosity > 0 && now - last_log >= 1_000_000 {
            let mut m = METRICS.lock(|m| *m.borrow());
            m.packet_hz = (m.received - last_received) as f32 * 1e6 / (now - last_log) as f32;
            last_received = m.received;
            last_log = now;
            let tracking = e.last_received.map(|r| r.packet.error).unwrap_or([0.; 2]);
            #[cfg(feature = "stepper-tracking")]
            let position_label = "commanded_pulses";
            #[cfg(not(feature = "stepper-tracking"))]
            let position_label = "commanded_deg";
            esp_println::println!(
                "mode={:?} rx={} hz={:.1} invalid={} missing={} order={} unauthorized={} error={:?} velocity={:?} action={:?} {}={:?} reward={} return={} completed_return={} value={} steps={} infer_us={} train_us={} servo_late_us={} heap_free={}",
                e.mode,
                m.received,
                m.packet_hz,
                m.invalid,
                m.missing,
                m.out_of_order,
                m.unauthorized,
                tracking,
                e.history.velocities,
                e.command.action,
                position_label,
                feedback.angles,
                e.last_reward,
                e.episode_return,
                e.completed_return,
                e.last_value,
                e.transitions,
                m.inference_us,
                m.training_us,
                m.max_servo_lateness_us,
                esp_alloc::HEAP.free()
            );
        }
        Timer::after_millis(5).await;
    }
}
