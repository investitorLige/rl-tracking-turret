use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Instant, with_timeout};
use esp_println::println;
use esp_radio::esp_now::EspNowSender;
use rl_servo::communication::esp_now::CAMERA_REPLY;

static REQUEST: Channel<CriticalSectionRawMutex, (), 1> = Channel::new();

pub(super) fn request() {
    if REQUEST.try_send(()).is_err() {
        println!("Camera query already queued");
    }
}

#[embassy_executor::task]
pub(super) async fn run(mut sender: EspNowSender, peer: [u8; 6]) {
    loop {
        REQUEST.receive().await;
        let started = Instant::now();
        let token = (started.as_micros() as u32).to_le_bytes();
        let mut request = *b"CQ01\0\0\0\0";
        request[4..].copy_from_slice(&token);
        CAMERA_REPLY.reset();
        println!("Querying camera...");
        if let Err(error) = sender.send_async(&peer, &request).await {
            println!("Camera query send failed: {:?}", error);
            continue;
        }
        let reply = with_timeout(Duration::from_secs(2), async {
            loop {
                let reply = CAMERA_REPLY.wait().await;
                if reply[4..8] == token {
                    break reply;
                }
            }
        })
        .await;
        match reply {
            Ok(reply) => {
                let word = |i: usize| u32::from_le_bytes(reply[i..i + 4].try_into().unwrap());
                println!(
                    "Camera reply rtt_ms={} uptime_ms={} sequence={} attempts={} acked={} failed={} visible={}",
                    started.elapsed().as_millis(),
                    word(8),
                    word(12),
                    word(16),
                    word(20),
                    word(24),
                    word(28),
                );
            }
            Err(_) => println!("Camera query timed out waiting for a reply"),
        }
    }
}
