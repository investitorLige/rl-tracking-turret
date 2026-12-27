#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    gpio::DriveMode,
    ledc::{
        LSGlobalClkSource, Ledc, LowSpeed,
        channel::{self, ChannelHW, ChannelIFace},
        timer::{self, TimerIFace},
    },
    time::Rate,
    timer::timg::TimerGroup,
    usb::usb_serial_jtag::UsbSerialJtag,
};

esp_bootloader_esp_idf::esp_app_desc!();

const PAN_HOME_US: u32 = 1500;
const TILT_HOME_US: u32 = 1400;
const STEP_US: u32 = 100;
const MIN_US: u32 = 1000;
const MAX_US: u32 = 2000;

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    esp_println::println!("PANIC {}", info);
    esp_hal::system::software_reset();
}

#[esp_hal::main]
async fn main(_spawner: Spawner) -> ! {
    let p = esp_hal::init(esp_hal::Config::default());
    esp_rtos::start(TimerGroup::new(p.TIMG0).timer0, p.FROM_CPU_INTR0);
    let mut usb = UsbSerialJtag::new(p.USB_DEVICE);
    let mut ledc = Ledc::new(p.LEDC);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let mut timer = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    timer
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty14Bit,
            frequency: Rate::from_hz(50),
            clock_source: timer::LSClockSource::APBClk,
        })
        .unwrap();
    let mut axes = [
        ledc.channel(channel::Number::Channel0, p.GPIO11),
        ledc.channel(channel::Number::Channel1, p.GPIO12),
    ];
    for axis in &mut axes {
        axis.configure(channel::config::Config {
            timer: &timer,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })
        .unwrap();
    }

    esp_println::println!("Servo bench test idle. c: pan GPIO11, t: tilt GPIO12.");
    esp_println::println!("WASD: a/d pan left/right, w/s tilt up/down, 100 us per step.");
    let mut active: Option<(usize, Instant)> = None;
    let mut pan_pulse_us = PAN_HOME_US;
    let mut tilt_pulse_us = TILT_HOME_US;
    loop {
        if let Some((axis, deadline)) = active {
            if Instant::now() >= deadline {
                axes[axis].set_duty_hw(0);
                active = None;
                esp_println::println!("PWM off");
            }
        }
        for _ in 0..32 {
            let Ok(byte) = usb.read_byte() else { break };
            if active.is_some() {
                continue;
            }
            let (axis, name, pulse_us) = match byte {
                b'a' | b'c' | b'd' => {
                    pan_pulse_us = match byte {
                        b'a' => (pan_pulse_us + STEP_US).min(MAX_US),
                        b'c' => PAN_HOME_US,
                        _ => (pan_pulse_us - STEP_US).max(MIN_US),
                    };
                    (0, "Pan GPIO11", pan_pulse_us)
                }
                b'w' | b't' | b's' | b'+' | b'-' => {
                    tilt_pulse_us = match byte {
                        b'w' | b'-' => (tilt_pulse_us - STEP_US).max(MIN_US),
                        b't' => TILT_HOME_US,
                        _ => (tilt_pulse_us + STEP_US).min(MAX_US),
                    };
                    (1, "Tilt GPIO12", tilt_pulse_us)
                }
                _ => continue,
            };
            axes[axis].set_duty_hw(pulse_us * 16384 / 20_000);
            active = Some((axis, Instant::now() + Duration::from_secs(1)));
            esp_println::println!("{}: {} us", name, pulse_us);
        }
        Timer::after_millis(5).await;
    }
}
