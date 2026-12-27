use crate::{
    communication::protocol::{Packet, Received, Validator},
    config,
    telemetry::Telemetry,
};
use core::cell::RefCell;
use embassy_sync::{blocking_mutex::Mutex, blocking_mutex::raw::CriticalSectionRawMutex};
#[cfg(feature = "stepper-tracking")]
pub static CAMERA_REPLY: embassy_sync::signal::Signal<CriticalSectionRawMutex, [u8; 32]> =
    embassy_sync::signal::Signal::new();
pub static LATEST: Mutex<CriticalSectionRawMutex, RefCell<Option<Received>>> =
    Mutex::new(RefCell::new(None));
pub static METRICS: Mutex<CriticalSectionRawMutex, RefCell<Telemetry>> =
    Mutex::new(RefCell::new(Telemetry {
        received: 0,
        invalid: 0,
        unauthorized: 0,
        missing: 0,
        out_of_order: 0,
        inference_us: 0,
        training_us: 0,
        max_servo_lateness_us: 0,
        packet_hz: 0.,
    }));
#[embassy_executor::task]
pub async fn receive(mut receiver: esp_radio::esp_now::EspNowReceiver) {
    let mut validator = Validator::default();
    loop {
        let first = receiver.receive_async().await;
        let mut current = Some(first);
        // Drain a bounded driver burst before yielding; latest valid sample wins.
        for i in 0..10 {
            let Some(data) = current.take() else {
                break;
            };
            let arrival_us = embassy_time::Instant::now().as_micros();
            if Some(data.info.src_address) != config::PEER_MAC {
                METRICS.lock(|m| m.borrow_mut().unauthorized += 1);
            } else {
                match Packet::decode(data.data()) {
                    #[cfg(feature = "stepper-tracking")]
                    Err(_) if data.data().len() == 32 && data.data().starts_with(b"CR01") => {
                        CAMERA_REPLY.signal(data.data().try_into().unwrap());
                    }
                    Ok(packet) if validator.accept(packet).is_ok() => {
                        LATEST.lock(|x| *x.borrow_mut() = Some(Received { packet, arrival_us }));
                        METRICS.lock(|m| {
                            let mut m = m.borrow_mut();
                            m.received += 1;
                            m.missing = validator.missing;
                        });
                    }
                    Ok(_) => METRICS.lock(|m| m.borrow_mut().out_of_order += 1),
                    Err(_) => METRICS.lock(|m| m.borrow_mut().invalid += 1),
                }
            }
            if i < 9 {
                current = receiver.receive();
            }
        }
        embassy_time::Timer::after_micros(1).await;
    }
}
