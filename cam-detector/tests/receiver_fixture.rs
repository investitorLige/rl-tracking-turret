mod config { pub const MAX_CAPTURE_TO_SEND_US:u32=500000; pub const LINK_DELAY_BOUND_US:u64=50000; }
#[path="../../rl-servo/src/communication/protocol.rs"]
mod protocol;
#[test]
fn camera_fixture_decodes() {
    let b=include_bytes!("packet_v1.bin");
    let p=protocol::Packet::decode(b).unwrap();
    assert_eq!(p.session,0x12345678); assert_eq!(p.sequence,0x90abcdef);
    assert_eq!(p.target,0x10203040); assert_eq!(p.capture_us,0x0102030405060708);
    assert_eq!(p.capture_to_send_us,123456); assert_eq!(p.error,[0.5,-0.25]);
    assert_eq!(p.confidence,0.75); assert!(p.visible); assert_eq!(p.encode(),*b);
}
