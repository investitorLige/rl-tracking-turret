fn main() {
    println!("cargo:rerun-if-env-changed=RL_SERVO_BOOT_POLICY");
    let bytes = if let Ok(path) = std::env::var("RL_SERVO_BOOT_POLICY") {
        println!("cargo:rerun-if-changed={path}");
        std::fs::read(path).expect("read boot checkpoint")
    } else {
        Vec::new()
    };
    std::fs::write(
        std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap()).join("boot-policy.bin"),
        bytes,
    )
    .unwrap();
}
