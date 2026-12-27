#![no_std]
#![no_main]

use esp_hal::{
    delay::Delay,
    gpio::{Flex, InputConfig, Level, Output, OutputConfig, Pull},
    time::{Duration, Instant},
    usb::usb_serial_jtag::UsbSerialJtag,
};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

const PULSES_PER_JOG: u32 = 16;
const PULSE_HIGH_US: u32 = 5;
const PULSE_LOW_US: u32 = 4_995;
// One-wire UART at approximately 9600 baud, 8N1.
const UART_BIT_US: u32 = 104;
const IOIN: u8 = 0x06;
const MSCNT: u8 = 0x6a;
const DRV_STATUS: u8 = 0x6f;

fn tmc_crc(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        for bit in 0..8 {
            let feedback = ((crc >> 7) ^ (byte >> bit)) & 1;
            crc <<= 1;
            if feedback != 0 {
                crc ^= 0x07;
            }
        }
    }
    crc
}

fn read_register(pin: &mut Flex<'_>, delay: &Delay, reg: u8) -> Result<u32, &'static str> {
    let mut request = [0x05, 0x00, reg, 0];
    request[3] = tmc_crc(&request[..3]);

    pin.set_high();
    pin.set_output_enable(true);
    delay.delay_micros(UART_BIT_US);
    for byte in request {
        pin.set_low();
        delay.delay_micros(UART_BIT_US);
        for bit in 0..8 {
            pin.set_level(Level::from(byte & (1 << bit) != 0));
            delay.delay_micros(UART_BIT_US);
        }
        pin.set_high();
        delay.delay_micros(UART_BIT_US);
    }
    pin.set_output_enable(false);

    let mut reply = [0u8; 8];
    let deadline = Instant::now() + Duration::from_millis(20);
    for byte in &mut reply {
        // Wait for idle high, then the next falling start edge.
        while pin.is_low() {
            if Instant::now() >= deadline {
                return Err("UART line stayed low");
            }
        }
        while pin.is_high() {
            if Instant::now() >= deadline {
                return Err("UART reply timeout");
            }
        }
        delay.delay_micros(UART_BIT_US * 3 / 2);
        for bit in 0..8 {
            *byte |= u8::from(pin.is_high()) << bit;
            delay.delay_micros(UART_BIT_US);
        }
        if pin.is_low() {
            return Err("UART framing error");
        }
    }

    // The TMC2208 releases the line four bit times after its last stop bit.
    delay.delay_micros(UART_BIT_US * 5);
    if reply[..3] != [0x05, 0xff, reg] || tmc_crc(&reply[..7]) != reply[7] {
        return Err("UART reply header or CRC mismatch");
    }
    Ok(u32::from_be_bytes([reply[3], reply[4], reply[5], reply[6]]))
}

fn report_driver(pin: &mut Flex<'_>, delay: &Delay) {
    match read_register(pin, delay, IOIN) {
        Ok(value) => println!(
            "Pan IOIN=0x{:08X} VERSION=0x{:02X} ENN={} DIR={}",
            value,
            value >> 24,
            value & 1,
            (value >> 9) & 1
        ),
        Err(error) => {
            println!("Pan UART GPIO17: {}", error);
            return;
        }
    }
    for (name, reg) in [("DRV_STATUS", DRV_STATUS), ("MSCNT", MSCNT)] {
        match read_register(pin, delay, reg) {
            Ok(value) => println!("Pan {}=0x{:08X}", name, value),
            Err(error) => println!("Pan {}: {}", name, error),
        }
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    println!("PANIC {}", info);
    esp_hal::system::software_reset();
}

#[esp_hal::main]
fn main() -> ! {
    let p = esp_hal::init(esp_hal::Config::default());
    let mut usb = UsbSerialJtag::new(p.USB_DEVICE);
    let delay = Delay::new();
    let mut pan_step = Output::new(p.GPIO4, Level::Low, OutputConfig::default());
    let mut pan_dir = Output::new(p.GPIO5, Level::Low, OutputConfig::default());
    let mut tilt_step = Output::new(p.GPIO6, Level::Low, OutputConfig::default());
    let mut tilt_dir = Output::new(p.GPIO7, Level::Low, OutputConfig::default());
    let mut driver_uart = Flex::new(p.GPIO17);
    driver_uart.apply_output_config(&OutputConfig::default());
    driver_uart.apply_input_config(&InputConfig::default().with_pull(Pull::Up));
    driver_uart.set_input_enable(true);

    println!("A/D jog pan, W/S jog tilt, U reads pan UART, M tests tilt STEP");
    let mut next_status = Instant::now();
    let mut received = 0u32;
    let mut jogs = 0u32;
    loop {
        if Instant::now() >= next_status {
            println!("Stepper debug alive | RX={} jogs={}", received, jogs);
            next_status = Instant::now() + Duration::from_secs(2);
        }
        let Ok(key) = usb.read_byte() else {
            delay.delay_millis(1);
            continue;
        };
        received = received.wrapping_add(1);
        println!("RX #{}: 0x{:02X}", received, key);
        if key.eq_ignore_ascii_case(&b'u') {
            report_driver(&mut driver_uart, &delay);
            continue;
        }
        if key.eq_ignore_ascii_case(&b'm') {
            println!("Meter test: tilt STEP GPIO6 high for 3 seconds");
            tilt_step.set_high();
            delay.delay_millis(3_000);
            tilt_step.set_low();
            println!("Meter test: tilt STEP GPIO6 low");
            continue;
        }
        let (step, dir, level, axis) = match key.to_ascii_lowercase() {
            b'a' => (&mut pan_step, &mut pan_dir, Level::Low, "Pan STEP=4 DIR=5"),
            b'd' => (&mut pan_step, &mut pan_dir, Level::High, "Pan STEP=4 DIR=5"),
            b'w' => (
                &mut tilt_step,
                &mut tilt_dir,
                Level::High,
                "Tilt STEP=6 DIR=7",
            ),
            b's' => (
                &mut tilt_step,
                &mut tilt_dir,
                Level::Low,
                "Tilt STEP=6 DIR=7",
            ),
            _ => {
                println!("A/D jog pan, W/S jog tilt, U reads pan UART, M tests tilt STEP");
                continue;
            }
        };

        println!("Jog {} {:?}, {} pulses", axis, level, PULSES_PER_JOG);
        dir.set_level(level);
        delay.delay_micros(PULSE_HIGH_US);
        for _ in 0..PULSES_PER_JOG {
            step.set_high();
            delay.delay_micros(PULSE_HIGH_US);
            step.set_low();
            delay.delay_micros(PULSE_LOW_US);
        }
        jogs = jogs.wrapping_add(1);
        println!("Jog #{} done, STEP idle low", jogs);
    }
}
