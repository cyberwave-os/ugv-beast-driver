#!/usr/bin/env python3
"""Verify changing platform camera frames without motion."""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import time

from cyberwave import Cyberwave
from PIL import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--api', required=True)
    parser.add_argument('--twin', required=True)
    parser.add_argument('--sensor', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=90)
    args = parser.parse_args()
    client = Cyberwave(api_key=os.environ['CYBERWAVE_API_KEY'], base_url=args.api)
    args.output.mkdir(parents=True, exist_ok=True)
    result = {'twin': args.twin, 'sensor': args.sensor, 'frames': [], 'passed': False}
    try:
        twin = client.twin(twin_id=args.twin)
        sensors = twin.capabilities.get('sensors', [])
        if not any(s.get('id') == args.sensor for s in sensors):
            raise ValueError('Requested camera is absent from capabilities.sensors')
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            try:
                payload = client.twins.get_latest_frame(args.twin, sensor_id=args.sensor,
                                                       source_type='tele', mock=False)
                with Image.open(io.BytesIO(payload)) as image:
                    image.load()
                    width, height = image.size
                    pixel_digest = hashlib.sha256(image.convert('RGB').tobytes()).hexdigest()
                if width <= 1 or height <= 1:
                    raise ValueError('Invalid frame dimensions')
                digest = hashlib.sha256(payload).hexdigest()
                result['frames'].append({'received_at': time.time(), 'sha256': digest,
                                         'pixel_sha256': pixel_digest,
                                         'width': width, 'height': height, 'bytes': len(payload)})
                (args.output / 'latest-frame.jpg').write_bytes(payload)
                if len(result['frames']) >= 5 and len({f['pixel_sha256'] for f in result['frames']}) >= 3:
                    result['passed'] = True
                    break
            except Exception as exc:
                result['last_error_type'] = type(exc).__name__
            time.sleep(2)
    finally:
        client.mqtt.disconnect()
        (args.output / 'live-video.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2))
    if not result['passed']:
        raise SystemExit('No sustained changing live frames received before the deadline')


if __name__ == '__main__':
    main()
