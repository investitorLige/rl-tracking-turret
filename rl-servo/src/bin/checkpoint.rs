//! Linux USB checkpoint utility. Firmware has no dependency on this program.
use rl_servo::rl::{
    persistence::{self, BYTES},
    ppo::Ppo,
};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, BufRead, BufReader, Write},
    path::Path,
    process::Command,
    time::{Duration, Instant},
};
fn validate(data: &[u8]) -> io::Result<()> {
    persistence::decode(data, &mut Ppo::new(1))
        .map_err(|e| io::Error::other(format!("checkpoint: {e:?}")))
}
fn read_valid(path: &str) -> io::Result<Vec<u8>> {
    for p in [path.to_string(), format!("{path}.bak")] {
        if let Ok(bytes) = fs::read(&p) {
            if validate(&bytes).is_ok() {
                return Ok(bytes);
            }
        }
    }
    Err(io::Error::other("no valid checkpoint or backup"))
}
fn durable_save(path: &str, data: &[u8]) -> io::Result<()> {
    validate(data)?;
    let temp = format!("{path}.tmp");
    let mut f = File::create(&temp)?;
    f.write_all(data)?;
    f.sync_all()?;
    if fs::read(path).is_ok_and(|b| validate(&b).is_ok()) {
        fs::copy(path, format!("{path}.bak"))?;
    }
    fs::rename(temp, path)?;
    let parent = Path::new(path)
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    File::open(parent)?.sync_all()?;
    Ok(())
}
fn wait_line(reader: &mut BufReader<File>, deadline: Instant) -> io::Result<String> {
    loop {
        if Instant::now() > deadline {
            return Err(io::Error::new(io::ErrorKind::TimedOut, "serial timeout"));
        }
        let mut line = String::new();
        match reader.read_line(&mut line) {
            Ok(0) => continue,
            Ok(_) => return Ok(line.trim().to_owned()),
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
}
fn main() -> io::Result<()> {
    let args: Vec<_> = std::env::args().collect();
    if args.len() != 4 {
        return Err(io::Error::other(
            "usage: checkpoint save|upload /dev/ttyACM0 policy.bin",
        ));
    }
    let mode = &args[1];
    let device = &args[2];
    let path = &args[3];
    if !matches!(mode.as_str(), "save" | "upload") {
        return Err(io::Error::other("unknown operation"));
    }
    if !Command::new("stty")
        .args([
            "-F", device, "115200", "raw", "-echo", "min", "0", "time", "1",
        ])
        .status()?
        .success()
    {
        return Err(io::Error::other("stty failed"));
    }
    let mut serial = OpenOptions::new().read(true).write(true).open(device)?;
    let mut reader = BufReader::new(serial.try_clone()?);
    writeln!(serial, "idle")?;
    serial.flush()?;
    if mode == "upload" {
        let bytes = read_valid(path)?;
        for (offset, data) in bytes.chunks(32).enumerate() {
            let hex = data.iter().map(|b| format!("{b:02x}")).collect::<String>();
            writeln!(serial, "chunk {} {}", offset * 32, hex)?;
            serial.flush()?;
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                let line = wait_line(&mut reader, deadline)?;
                if line == format!("ACK {}", offset * 32 + data.len()) {
                    break;
                }
                if line.starts_with("ERR") {
                    return Err(io::Error::other(line));
                }
            }
        }
        writeln!(serial, "load")?;
        serial.flush()?;
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let line = wait_line(&mut reader, deadline)?;
            if line == "load Ok(())" {
                break;
            }
            if line.starts_with("load Err") || line.starts_with("ERR") {
                return Err(io::Error::other(line));
            }
        }
        println!("uploaded and validated; board remains idle");
    } else {
        writeln!(serial, "save")?;
        serial.flush()?;
        let deadline = Instant::now() + Duration::from_secs(30);
        let mut bytes = vec![0; BYTES];
        let mut at = 0;
        let mut started = false;
        loop {
            let line = wait_line(&mut reader, deadline)?;
            let words: Vec<_> = line.split_ascii_whitespace().collect();
            if words.first() == Some(&"CHECKPOINT_BEGIN") {
                if words.get(1).and_then(|s| s.parse::<usize>().ok()) != Some(BYTES) {
                    return Err(io::Error::other("wrong checkpoint size"));
                }
                started = true;
                at = 0;
            } else if started && words.first() == Some(&"CHECKPOINT") {
                if words.len() != 3
                    || words[1].parse::<usize>().ok() != Some(at)
                    || words[2].len() % 2 != 0
                {
                    return Err(io::Error::other("invalid checkpoint chunk"));
                }
                for pair in words[2].as_bytes().chunks_exact(2) {
                    if at >= BYTES {
                        return Err(io::Error::other("oversized checkpoint"));
                    }
                    bytes[at] = u8::from_str_radix(
                        std::str::from_utf8(pair).map_err(io::Error::other)?,
                        16,
                    )
                    .map_err(io::Error::other)?;
                    at += 1;
                }
            } else if started && line == "CHECKPOINT_END" {
                if at != BYTES {
                    return Err(io::Error::other("incomplete checkpoint"));
                }
                break;
            }
        }
        durable_save(path, &bytes)?;
        println!("saved validated checkpoint to {path}");
    }
    Ok(())
}
