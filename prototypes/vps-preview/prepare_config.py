"""Generate ignored local firmware settings without printing credentials."""
import json
import os
from pathlib import Path
import ssl


def main():
    root = Path(os.environ["JARVIS_PREVIEW_ROOT"])
    output = root / "prototypes/vps-preview/generated"
    ssid = os.environ.get("JARVIS_WIFI_SSID", "")
    password = os.environ.get("JARVIS_WIFI_PASSWORD", "")
    host = os.environ.get("JARVIS_SERVER_IP", "")
    if not ssid or len(ssid.encode()) > 32 or len(password.encode()) > 64 or not host:
        raise SystemExit("Check Wi-Fi SSID/password and server host in your local environment file")
    try:
        key_text = os.environ.get("JARVIS_STREAM_API_KEY", "")
        key = bytes.fromhex(key_text)
        port = int(os.environ.get("JARVIS_PREVIEW_PORT") or os.environ.get("JARVIS_SERVER_PORT", "9000"))
        if len(key_text) != 64 or len(key) != 32 or not 1 <= port <= 65535:
            raise ValueError()
    except ValueError:
        raise SystemExit("Invalid local API key or server port") from None
    ca_path = Path(os.environ.get("JARVIS_TLS_CA_CERT", "tls/ca.der"))
    if not ca_path.is_absolute():
        ca_path = root / "legacy" / ca_path
    raw = ca_path.read_bytes()
    ca = raw.decode() if raw.startswith(b"-----BEGIN") else ssl.DER_cert_to_PEM_cert(raw)
    # Validate the trust anchor without displaying it or any private key.
    ssl.create_default_context(cadata=ca)
    settings = dict(ssid=ssid, password=password, host=host,
                    server_name=os.environ.get("JARVIS_TLS_SERVER_NAME") or host,
                    ntp=os.environ.get("JARVIS_NTP_SERVER_IP") or "pool.ntp.org", ca=ca)
    text = "#pragma once\nnamespace settings {\n"
    for name, value in settings.items():
        text += f"inline constexpr char {name}[] = {json.dumps(value)};\n"
    text += f"inline constexpr int port = {port};\n"
    text += "inline constexpr unsigned char key[] = {" + ",".join(map(str, key)) + "};\n}\n"
    output.mkdir(mode=0o700, parents=True, exist_ok=True)
    target = output / "config.hpp"
    # Explicit mode also protects a previously generated file.
    fd = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    os.fchmod(fd, 0o600)
    with os.fdopen(fd, "w") as stream:
        stream.write(text)
    print("Generated ignored prototype settings; credentials omitted from output")


if __name__ == "__main__":
    main()
