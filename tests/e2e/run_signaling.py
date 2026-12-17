#!/usr/bin/env python3
"""Test bridge MQTT/WebRTC signaling on an isolated network."""
import argparse
from pathlib import Path
import subprocess
import tempfile
import uuid

from run_container import docker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image')
    parser.add_argument('--transport', choices=('sdk',), default='sdk')
    parser.add_argument('--output', type=Path, default=Path('ugv-signaling-results'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).resolve().parent
    run_id = 'ugv-signaling-' + uuid.uuid4().hex[:10]
    created = []
    failed = []
    with tempfile.TemporaryDirectory(prefix=run_id) as tmp:
        config = Path(tmp) / 'mosquitto.conf'
        config.write_text('listener 1883\nallow_anonymous true\npersistence false\n')
        try:
            docker('network', 'create', '--internal', run_id, stdout=subprocess.DEVNULL)
            created.append(('network', run_id))
            broker = run_id + '-broker'
            docker('run', '-d', '--name', broker, '--network', run_id, '--network-alias', 'broker',
                   '-v', f'{config}:/mosquitto/config/mosquitto.conf:ro', 'eclipse-mosquitto:2', stdout=subprocess.DEVNULL)
            created.append(('container', broker))
            for transport in (args.transport,):
                name = run_id + '-' + transport
                created.append(('container', name))
                result = docker('run', '--name', name, '--network', run_id, '--entrypoint', '/bin/bash',
                    '-v', f'{source}:/e2e:ro', '-v', f'{args.output.resolve()}:/results',
                    '-e', 'ROS_DOMAIN_ID=73', '-e', 'CYBERWAVE_MQTT_HOST=broker',
                    '-e', 'CYBERWAVE_MQTT_PORT=1883', '-e', 'CYBERWAVE_MQTT_USE_TLS=false',
                    '-e', 'CYBERWAVE_API_KEY=local-e2e-only', '-e', 'CYBERWAVE_BASE_URL=http://127.0.0.1:9',
                    '-e', 'CYBERWAVE_WEBRTC_STUN_URL=stun:127.0.0.1:9', args.image, '-lc',
                    'source /opt/ros/humble/setup.bash && source /home/ws/ugv_ws/install/setup.bash && python3 /e2e/signaling_probe.py ' + transport,
                    check=False, timeout=240)
                if result.returncode:
                    failed.append(transport)
        finally:
            for kind, name in reversed(created):
                subprocess.run(['docker', kind, 'rm', *(['-f'] if kind == 'container' else []), name],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    raise SystemExit(bool(failed))


if __name__ == '__main__':
    main()
