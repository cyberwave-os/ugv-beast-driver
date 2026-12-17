import json
import socket
import subprocess
import time


IMAGE = "eclipse-mosquitto:2"


def prepare_broker_config(directory, username, password, *, tls=False):
    result = subprocess.run([
        "docker", "run", "--rm", "--entrypoint", "sh", IMAGE, "-ec",
        'mosquitto_passwd -b -c /tmp/passwd "$1" "$2" >/dev/null\ncat /tmp/passwd',
        "passwd", username, password,
    ], check=True, capture_output=True)
    (directory/"passwd").write_bytes(result.stdout)
    tls_config = ""
    if tls:
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
            "-keyout", str(directory/"key.pem"), "-out", str(directory/"cert.pem"), "-subj", "/CN=localhost",
            "-addext", "subjectAltName=IP:127.0.0.1,DNS:localhost"], check=True, capture_output=True)
        tls_config = "certfile /mosquitto/config/cert.pem\nkeyfile /mosquitto/config/key.pem\n"
    (directory/"mosquitto.conf").write_text(
        "listener 1883\nallow_anonymous false\npassword_file /mosquitto/config/passwd\n"
        "persistence false\nmax_packet_size 32768\n"+tls_config)
    # Synthetic credentials only; Mosquitto must read the mount after dropping privileges.
    directory.chmod(0o755)
    for filename in ("passwd", "mosquitto.conf", *(("key.pem", "cert.pem") if tls else ())):
        (directory/filename).chmod(0o644)


def _startup_error(name, message):
    logs = subprocess.run(["docker", "logs", name], text=True, capture_output=True)
    return RuntimeError(f"MQTT broker {name}: {message}\n{logs.stdout}{logs.stderr}")


def wait_for_broker(name, port, *, timeout=10):
    deadline = time.monotonic()+timeout
    last_error = None
    while time.monotonic() < deadline:
        result = subprocess.run(["docker", "inspect", "--format", "{{json .State}}", name],
            text=True, capture_output=True, check=True)
        state = json.loads(result.stdout)
        if state["Status"] in ("exited", "dead"):
            raise _startup_error(name, f"exited before listening (exit {state.get('ExitCode')})")
        if state["Running"]:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=.2):
                    return
            except OSError as exc:
                last_error = exc
        time.sleep(.05)
    raise _startup_error(name, f"did not listen on 127.0.0.1:{port} within {timeout}s: {last_error}")
