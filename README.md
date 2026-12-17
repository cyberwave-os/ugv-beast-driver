<p align="center">
  <a href="https://cyberwave.com">
    <img src="https://cyberwave.com/cyberwave-logo-black.svg" alt="Cyberwave logo" width="240" />
  </a>
</p>

# Welcome to the Cyberwave UGV Beast Driver!

This module is part of **Cyberwave: Making the physical world programmable**.

[![License](https://img.shields.io/badge/License-Apache%202.0-orange.svg)](https://opensource.org/licenses/Apache-2.0)
[![Documentation](https://img.shields.io/badge/Documentation-docs.cyberwave.com-orange)](https://docs.cyberwave.com)
[![Discord](https://badgen.net/badge/icon/discord?icon=discord&label&color=orange)](https://discord.gg/dfGhNrawyF)
[![Docker Build](https://github.com/cyberwave-os/cyberwave-edge-ros-ugv/actions/workflows/push-to-docker-hub.yml/badge.svg)](https://github.com/cyberwave-os/cyberwave-edge-ros-ugv/actions/workflows/push-to-docker-hub.yml)

We are happy to present the official Cyberwave integration for the **Waveshare UGV Beast** — a tracked rover built on a Raspberry Pi + ESP32, with a pan-tilt camera, headlights, LiDAR and IMU.

This repo bridges the rover's **ROS 2** stack to the Cyberwave cloud over **MQTT** (with **WebRTC** for video), so a physical UGV Beast and its Cyberwave digital twin stay in sync in real time. Teleoperate it, stream its camera, watch its odometry, and drive it from the web app, the Python SDK, or a controller — from anywhere.

We build on the excellent open-source [Waveshare `ugv_ws`](https://github.com/waveshareteam/ugv_ws) ROS 2 stack and the [UGV Beast PI ROS2 wiki](https://www.waveshare.com/wiki/UGV_Beast_PI_ROS2). Cyberwave adds the cloud bridge, digital twin, teleop, and fleet management on top.

> [!IMPORTANT]
> **New here? Start with the [UGV Beast first-config guide](https://cyberwave.com/waveshare/ugv-beast) on cyberwave.com.** It walks you through flashing, networking and pairing the rover end-to-end. This README is the driver reference that sits underneath it.

## Project RoadMap:

1. Bidirectional ROS 2 ↔ MQTT bridge :white_check_mark:
2. Digital twin joint-state sync (wheels + pan-tilt) :white_check_mark:
3. Odometry / pose sync (internal dead-reckoning) :white_check_mark:
4. Real-time teleoperation (analog velocity + keyboard) :white_check_mark:
5. Camera streaming over WebRTC :white_check_mark:
6. Headlight (LED) control :white_check_mark:
7. Pan-tilt camera control :white_check_mark:
8. Photo capture; OLED requires a verified ROS consumer
9. Emergency stop + movement watchdog :white_check_mark:
10. Multi-robot / fleet namespacing :white_check_mark:
11. One-command managed install via the Cyberwave CLI :white_check_mark:
12. IMU telemetry + battery reporting :white_check_mark:
13. Recording & Replay of camera streams :white_check_mark:
14. Nav2 autonomous navigation (goto / follow-path) :white_check_mark:
15. SLAM map creation & storage :construction:

## Your feedback and support mean the world to us.

If you're as enthusiastic about programmable robotics as we are, please consider giving this repo a :star: star!!!

Your encouragement fuels our passion and helps us push the RoadMap further. We welcome any help or suggestions you can offer — come say hi on [Discord](https://discord.gg/dfGhNrawyF).

Together, let's make the physical world programmable!

## Exciting Features:

:sparkles: **Zero-to-driving in minutes** — pair the rover with one CLI command and drive it from the browser.

:satellite: **Bidirectional cloud bridge** — ROS 2 telemetry flows up, teleop commands flow down, over a single MQTT connection.

:video_camera: **Live WebRTC video** — the front camera streams to your twin, with optional cloud recording for the Replay tab.

:joystick: **Real-time teleop** — analog velocity or discrete keyboard commands, with a safety watchdog that auto-stops on command silence.

:robot: **SDK driver lifecycle** — `BaseROS2Driver` owns cloud sessions, a declarative interface and ROS lifecycle; local adapters implement the Beast hardware.

:handshake: **Fleet-ready** — each rover runs under a per-twin ROS 2 namespace so many UGV Beasts can share one graph without colliding.

## What's in the box

This driver connects the following UGV Beast hardware to your Cyberwave twin:

| Capability | Hardware | Direction |
| --- | --- | --- |
| Drive / steer | 4 tracked wheels (ESP32 motor control) | command |
| Look around | Pan-tilt servo camera | command |
| See | Front camera (WebRTC stream + photos) | telemetry |
| Light up | Chassis + camera headlights (0–255 PWM) | command |
| Display | OLED when a hardware ROS consumer is installed | optional command |
| Sense | IMU, wheel encoders (odometry), battery voltage | telemetry |
| Map & navigate | LiDAR + Nav2 (optional) | both |

## System requirements

The driver runs **on the rover** (a Raspberry Pi, native `arm64`). It talks to the Cyberwave cloud; you interact with it from your laptop via the web app, SDK or CLI.

| Component | Requirement |
| --- | --- |
| Robot | Waveshare UGV Beast (Raspberry Pi 4/5 + ESP32 sub-controller) |
| OS / ROS | Ubuntu 22.04 + ROS 2 Humble (the Docker image ships this for you) |
| Transport | MQTT (`mqtt.cyberwave.com:1883`) + WebRTC for video |
| Account | A Cyberwave account and an **API key** from your [profile](https://cyberwave.com) |
| Host tools | The [Cyberwave CLI](https://docs.cyberwave.com/feature-reference/edge/overview#use-cyberwave-edge-with-the-cli) and/or [Python SDK](https://docs.cyberwave.com/overview/tools/python-sdk#python-sdk) |

## Before you start

The driver package, Docker image and CI use **Cyberwave Python SDK 0.7.4**, with
the `camera` extra supplying the supported media dependencies. The driver also
requires **`cyberwave-contracts>=0.1.2,<0.2.0`** for the generated
`TwinBatteryV1` battery contract. The SDK's broader contracts dependency permits
0.1.0, which lacks this model; installing the driver upgrades that version.

You need a **digital twin** for your rover in Cyberwave. Create it once in the web
app (add the UGV Beast asset to an environment), then copy its **twin UUID** — the
driver uses it to route every command and telemetry message. The
[first-config guide](https://cyberwave.com/waveshare/ugv-beast) walks through this;
you'll set it as `CYBERWAVE_TWIN_UUID` in your `.env` below.

## Installation

There are two ways to run the driver. **Most people should use Path A.**

### Path A — Managed install with the Cyberwave CLI (recommended)

The Cyberwave Edge CLI installs the edge core as a service, pulls the UGV driver container, and keeps it running. Full reference: **[Use Cyberwave Edge with the CLI](https://docs.cyberwave.com/feature-reference/edge/overview#use-cyberwave-edge-with-the-cli)**.

First complete the hardware / network / pairing steps in the **[UGV Beast first-config guide](https://cyberwave.com/waveshare/ugv-beast)**. Then, **on the rover**:

```shell
# 1. Install the edge core + pair this device to your Cyberwave account
curl -fsSL https://cyberwave.com/install.sh | bash
sudo cyberwave pair

# 2. Bring the edge node up (drivers are managed for you)
sudo cyberwave edge start

# 3. Check it's alive
cyberwave edge status
cyberwave edge logs
```

Useful edge commands:

| Command | Purpose |
| --- | --- |
| `cyberwave pair` | Install core + register this device (alias of `cyberwave edge install`) |
| `cyberwave edge start` / `stop` / `restart` | Control the edge node |
| `cyberwave edge status` | Is the edge node running? |
| `cyberwave edge logs` | Tail edge logs |
| `cyberwave edge driver` | Manage driver containers |

Once paired, open your UGV Beast twin in the Cyberwave web app and drive it.

### Path B — Run the driver container directly (advanced / offline)

If you're not using the managed edge core, pull and run the driver image on the rover. Complete the Waveshare prep first (through [1.2 Disable the main program from running automatically](https://www.waveshare.com/wiki/UGV_Beast_PI_ROS2_1._Preparation)), then:

```shell
docker pull cyberwaveos/ugv-driver:staging

docker run -dit --name cyb_ugv_beast \
  --privileged --network host --pid host --init \
  -v /dev:/dev -v /sys:/sys -v /run/udev:/run/udev:ro \
  -e CYBERWAVE_API_KEY="cw_your_api_key" \
  -e CYBERWAVE_TWIN_UUID="your-twin-uuid" \
  cyberwaveos/ugv-driver:staging
```

Inside the container, the whole stack starts with one launch file:

```shell
ros2 launch ugv_bringup master_beast.launch.py robot_id:=robot_ugv_beast_v1
```

`master_beast.launch.py` starts the hardware bringup, IMU filter, robot-state publisher, odometry (`base_node`), the MQTT bridge, and the camera — everything needed to appear in Cyberwave.

## Configuration

The driver is configured through environment variables (injected by edge-core in Path A, or set on the container in Path B) and a YAML mapping file.

### Credentials & speed limits (`.env`)

```shell
# --- Cyberwave credentials / MQTT ---
CYBERWAVE_API_KEY=cw_your_api_key_here     # also the MQTT password (user: mqttcyb)
CYBERWAVE_TWIN_UUID=your-twin-uuid-here
CYBERWAVE_MQTT_BROKER=mqtt.cyberwave.com
CYBERWAVE_MQTT_PORT=1883

# Upstream rate limiting (1 Hz = 1 second between publishes)
MQTT_PUBLISH_RATE_LIMIT=1.0

# --- UGV velocity limits (the ONLY software speed cap) ---
# MAX_*    : hard ceiling — every teleop command is clamped to this.
# DEFAULT_*: cruise speed for discrete keyboard commands (move_forward, ...).
# The rover's mechanical top speed is ~1.2 m/s.
CYBERWAVE_UGV_MAX_LINEAR_SPEED=0.8
CYBERWAVE_UGV_MAX_ANGULAR_SPEED=1.0
CYBERWAVE_UGV_DEFAULT_LINEAR_SPEED=0.5
CYBERWAVE_UGV_DEFAULT_ANGULAR_SPEED=1.0
```

> **MQTT broker resolution:** the driver picks its broker as
> `CYBERWAVE_MQTT_HOST` → `broker.host` in `params.yaml` → the Cyberwave default
> `mqtt.cyberwave.com` (and `CYBERWAVE_MQTT_PORT` → `broker.port` → `8883`, with
> TLS auto-enabled on `8883`). You don't need to set the host: with none provided
> the driver connects to `mqtt.cyberwave.com` on its own, so it comes up as long
> as `CYBERWAVE_API_KEY` and `CYBERWAVE_TWIN_UUID` are present. Set
> `CYBERWAVE_MQTT_HOST` only to point at a different broker (self-hosted or local).

### Twin mapping (`config/mappings/robot_ugv_beast_v1.yaml`)

The mapping describes the **shape of the robot** — its joints, camera, odometry
and which telemetry to publish. Your twin UUID is **not** set here; it comes from
`CYBERWAVE_TWIN_UUID` (injected by edge-core in Path A, or set on the container in
Path B). The ready-to-use file already has sensible defaults — the key sections:

```yaml
version: 1
robot_id: "robot_ugv_beast_v1"

# Which upstream telemetry the twin receives
capabilities:
  upstream_mode: "both"          # publish both pose and joint updates
  upstream_topics: [pose, joint]

# Peripheral commands (lights, pan-tilt, e-stop, ...) live in a pluggable registry
command_registry: "mqtt_bridge.plugins.ugv_beast_command_handler.CommandRegistry"

# The Beast has no wheel odometry sensor — we dead-reckon from wheel joints
internal_odometry:
  enabled: true
  track_width: 0.23      # metres
  wheel_radius: 0.04     # metres
  left_wheel_joints:  ["left_up_wheel_link_joint", "left_down_wheel_link_joint"]
  right_wheel_joints: ["right_up_wheel_link_joint", "right_down_wheel_link_joint"]

# Front camera → WebRTC. HARDWARE CAPTURE ONLY (MJPG 1280x720@30, adapts down
# under CPU load). Sensor IDENTITY is NOT here — the camera sensor id and TF
# frame_id come from the twin JSON (see "Configuration sources" below).
camera:
  image_topic: "/image_raw"
  # pixel_format, resolution and the adaptation ladder are configured in the file
```

The official driver defaults to `robot_ugv_beast_v1`; `default.yaml` is a historical empty mapping.

### Configuration sources — twin JSON vs mapping YAML

The driver reads two kinds of config, and it matters which owns what:

| Concern | Source of truth | Notes |
|---------|-----------------|-------|
| Camera **sensor id** (WebRTC `sensor`) | **Twin JSON** `capabilities.sensors[].id` | e.g. `front_camera`; feeds recording/routing |
| Camera **TF `frame_id`** | **Twin JSON** `sensors[].parent_link` | e.g. `camera_link`; usb_cam stamps `camera_info` here |
| **Video device** | env + JSON | `CYBERWAVE_METADATA_VIDEO_DEVICE` > `sensors_devices` > `edge.json`/`cameras.json` |
| Twin/env identity | JSON + env | `edge_fingerprint`, `registry_id`, `environment_uuid`, `edge_configs` |
| Camera **capture** (topic, pixel_format, resolution, fps, adaptation, supported_formats) | **Mapping YAML** | ROS/usb_cam hardware config |
| Joints, odometry, robot_constants, command_registry | **Mapping YAML** | ROS/mechanical config |

All twin/sensor reading is centralized in [`mqtt_bridge/edge_driver_env.py`](mqtt_bridge/edge_driver_env.py)
(`build_twin_config` / `load_twin_config`), which reads the edge-core JSON files
(`{twin_uuid}.json`, `edge.json`, `environment.json`, `cameras.json`,
`fingerprint.json`, `credentials.json`) once at startup. `camera_name` and
`frame_id` were **removed** from the mapping YAML — do not reintroduce them.

**TF note:** the twin's `parent_link` is `camera_link`, but the vendored ROS URDF
(`ugv_description`) names the RGB link `pt_camera_link`. The node publishes a static
transform `pt_camera_link → camera_link` so `camera_info` stays reachable in TF.
See `docs/CONFIG_SOURCES.md` for the full matrix.

## SDK 0.7.4 and driver lifecycle

The bridge uses one Cyberwave SDK client for REST, MQTT v5 and WebRTC. The SDK
resolves MQTT authentication from the API key; it derives the token username
(`cwh_…`). Set `CYBERWAVE_WORKSPACE_ID` for multi-workspace tokens. Explicit
broker/TLS/username settings retain their documented precedence. Direct-paho
mode is retired: `broker.use_paho_direct=true` fails with a migration message.

ROS lifecycle starts automatically. The SDK controller assignment selects the
operation mode. With no controller, the driver stays `NO_OP`: assign a controller
on the platform or explicitly select remote operation before physical commands.
`stop` is an immediate motion halt; keyboard key-up keeps video and teleoperation
available. ROS `deactivate`, controller removal and shutdown stop hardware before
releasing resources. `estop(activate=true)` latches a software motion guard until
an explicit `estop(activate=false)`.

```python
import os
from cyberwave import Cyberwave

cw = Cyberwave(mode="live")
twin_id = os.environ["CYBERWAVE_TWIN_UUID"]
rover = cw.twins.get(twin_id)  # bind the existing paired twin

# Direct MQTT v5 requests return a correlated twin.command_response.v1 outcome.
# For twins governed by the platform command gateway, use rover.commands.send(...).
print(cw.mqtt.request_command(twin_id, "remoteoperate", source_type="tele"))
print(cw.mqtt.request_command(twin_id, "lights", {"pwm": 128}, source_type="tele"))
print(cw.mqtt.request_command(twin_id, "camera_servo", {"pan": .2, "tilt": .1}, source_type="tele"))
rover.move_forward(.2, duration=.3)
rover.stop()
print(cw.mqtt.request_command(twin_id, "battery_check", source_type="tele"))
# Photos require a fresh image from the declared RGB sensor.
print(cw.mqtt.request_command(twin_id, "take_photo", {"sensor_id": "front_camera"}, source_type="tele"))
cw.disconnect()
```

Motion is bounded by the existing velocity limits, timed hold and 500 ms keyboard
watchdog. Source `tele` is required for physical twin/joint commands. Invalid,
unsupported and inactive requests receive `rejected`/`denied`; legacy status
notifications remain on dedicated status topics. Acceptance describes the device
request, rather than confirming backend persistence of a photo or telemetry.

## Manifest and configuration

Export the same declarative catalog used at runtime without ROS or hardware:

```bash
python -m mqtt_bridge.manifest_cli --output cw-driver.yml
# Explicit setup only, using a revision reviewed with twin.driver.get_revision():
python -m mqtt_bridge.manifest_cli --output cw-driver.yml \
  --apply-to-twin "$CYBERWAVE_TWIN_UUID" --expected-revision "$REVIEWED_REVISION"
```

Startup never writes the catalog or creates a twin. The catalog advertises
locomotion, camera pan/tilt, lights, photos/video, battery/status and software stop.
Gripper, arbitrary trajectories, sit/stand and obstacle avoidance are rejected.
OLED remains an unadvertised compatibility command and requires a real ROS
subscriber. See [configuration sources](docs/CONFIG_SOURCES.md) and
[the test guide](tests/e2e/README.md).

The old generic `bridge.mqtt2ros/ros2mqtt` YAML wiring has been replaced by the
SDK registry. Mapping YAML still owns mechanical calibration and camera capture;
edge-core snapshots own twin/sensor identity and hardware binding. Mapping,
camera identity and navigation anchor changes take effect at a controlled
inactive→active transition. Invalid refreshes preserve the last valid snapshot.

## Navigation and sensor telemetry

Use `rover.navigation.goto(...)` / `path(...)` through the platform. The backend
expands these REST commands to MQTT `goto/path/stop/pause/resume` envelopes with
an `action_id`, `position`/`waypoints`, explicit frame and **wxyz** quaternion.
The driver consumes those envelopes and executes Nav2 actions without issuing
another navigation REST call. It accepts `edge` and `tele` live sources; stop
retains the SDK cross-runtime exception. Cancellation completion waits for Nav2.

One pose publisher chooses navigation localization, odometry, then an explicit
wheel fallback. Valid environment anchors use the shared Cyberwave geometry
core. Odom in another frame requires TF to `map`; stale anchors or missing TF
are never relabelled as environment poses. Without an anchor, the legacy aligned
frame convention remains. Joint telemetry is one calibrated SDK batch per sample;
servo values are labelled commanded estimates because the MCU has no servo feedback.

| Topic | Source / cadence |
| --- | --- |
| `cyberwave/joint/{uuid}/update` | Selected ROS joint feedback, up to 5 Hz |
| `cyberwave/twin/{uuid}/position`, `/rotation` | Selected pose authority, up to 5 Hz |
| `cyberwave/pose/{uuid}/update` | Atomic compatibility payload, same pose/frame |
| `cyberwave/twin/{uuid}/battery/status` | Valid 0–100 percent; cached queries expire after 15 s |
| `cyberwave/twin/{uuid}/edge_health` | One SDK heartbeat with measured capture/ICE state |
| `cyberwave/twin/{uuid}/imu` | Opt-in, 10 Hz; gyro rad/s, acceleration m/s² |
| `cyberwave/twin/{uuid}/pointcloud` | Opt-in LaserScan→SDK float32 XYZ, 2 Hz / 720 points |

Enable the IMU with `sensors.imu.enabled`. The LiDAR and the depth camera are
declared on the asset, so simulation always has them, but the physical rover keeps
them off unless the twin asks:

| Twin metadata | Driver param (outranks it) | Default | Effect when `true` |
|---|---|---|---|
| `enable_lidar` | `CYBERWAVE_METADATA_ENABLE_LIDAR` | off | `master_beast.launch.py` starts the `ldlidar` driver and the bridge forwards `/scan` as `pointcloud` |
| `enable_depth` | `CYBERWAVE_METADATA_ENABLE_DEPTH` | off | Reserved: no depth pipeline yet, so the bridge only logs that the camera stays off |

Both are read when the driver starts (`edge_driver_env.edge_sensor_enabled`), the
same precedence as the microphone's `enable_audio`; after editing the metadata,
restart the driver (Edge Core raises `driver_restart_needed`). With no metadata
key, `sensors.lidar.enabled` (default `false`) still applies, for local launches.
Each stream needs its declared sensor in `capabilities.sensors`. Public consumers are
`rover.imu["imu"].on_update(...)` and `rover.lidar["lidar"].on_pointcloud(...)`.

### Speaker (operator talk-down)

The rover's stereo speaker shares the microphone's USB sound card (SSS1629A5, APA2068
amplifier). It plays what an operator sends from the frontend speaker widget, through
the SDK's `SpeakerAudioStreamer` on the twin's own WebRTC room (`mqtt_bridge/speaker.py`).
It starts only on `start_speaker`, never on activation.

| Command | Payload | Effect |
|---|---|---|
| `start_speaker` | `data.sensor` (optional) | Open the output and start the WebRTC consumer; `start_speaker/status` |
| `stop_speaker` | `data.sensor` (optional) | Stop the consumer and release the output; `stop_speaker/status` |
| `set_volume` | `data.volume` 0–1 | Playback volume; `set_volume/status` echoes it, out of range is rejected |

`start_audio` / `stop_audio` stay the microphone's. Twin metadata, each outranked by
its `CYBERWAVE_METADATA_*` driver param: `enable_speaker` (default on),
`speaker_audio_device` (`default`, an index or a name; `audio_device` is the
microphone's) and `audio_volume` (default `0.8`). An invalid value disables the
speaker with a warning and leaves the driver running.
Zenoh additionally needs the image built with `--build-arg CYBERWAVE_ZENOH=true`,
`sensors.zenoh.enabled=true` and an SDK data backend (`ZENOH_CONNECT`,
`ZENOH_MODE=client`, `CYBERWAVE_DATA_BACKEND=zenoh`). `CYBERWAVE_PUBLISH_MODE`
selects `dual`, `mqtt_only` or `zenoh_only` for these optional sensor streams.
Twin commands remain on MQTT. A Zenoh failure leaves the MQTT path running.

CameraInfo is reported asynchronously via `cw.twins.report_camera_info` only
for calibrated K, matching capture dimensions/frame and stable values. Reports
use the schema sensor **name**, which may differ from the routing sensor ID.
The measurement describes capture resolution; H264 adaptation is separate.

## Multi robot support

So several UGV Beasts can share one ROS 2 graph, the whole driver runs under a per-robot namespace derived from the twin UUID:

```shell
ugv_beast_<first 6 hex chars of the twin uuid>      # e.g.  ugv_beast_27dca7
```

MQTT topics are unaffected (they stay keyed by the full twin UUID). Set `CYBERWAVE_TWIN_UUID` and the namespace is applied to both the hardware nodes and the bridge automatically; override with `CYBERWAVE_ROS_NAMESPACE` if you need a specific name. With the variable unset, topics are global (`/cmd_vel`, …) for single-robot development.

## Development

Working on the driver on the rover itself? A few helper scripts live under
`scripts/` (and `scripts/ugv_beast/`):

```shell
# Bring up the full stack in a managed tmux session (attach logs)
./scripts/ugv_beast/start_ugv.sh --logs

# Clean-rebuild just the MQTT bridge and run it
./scripts/clean_build_mqtt.sh --logs

# Install the driver as a boot-time systemd service
sudo ./scripts/ugv_services_install.sh
```

Build-from-source, SSH access and the launch-file internals are covered in
[docs/edge-ros-ugv-beast-setup/UGV-Beast-conf.md](docs/edge-ros-ugv-beast-setup/UGV-Beast-conf.md).

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| Commands ignored | Ensure the payload has `"source_type": "tele"`. |
| Twin not updating | Confirm `CYBERWAVE_TWIN_UUID` matches your twin, and the twin's asset has the matching capabilities enabled. |
| Rover stops on its own | Expected — `duration_ms` / the 0.5 s watchdog. Resend commands while driving. |
| Garbled JSON / `KeyError: 'gx'` / "device busy" | **Serial contention** — two processes on `/dev/ttyAMA0`. Run only `master_beast.launch.py`, never the manual driver *and* a launch file at once. |
| Camera not streaming | Check WebRTC config; the WebRTC `sensor` is the twin's `capabilities.sensors[].id` (from the twin JSON) — confirm the twin declares an rgb sensor. Log line: `camera sensor=<id> … frame_id=…`. |
| Bridge won't connect | Verify `CYBERWAVE_API_KEY`; check logs with `cyberwave edge logs` (Path A) or `docker logs -f cyb_ugv_beast` (Path B). |

Enable debug logging:

```shell
ros2 launch mqtt_bridge mqtt_bridge.launch.py log_level:=debug
```

## Documentation & References

**Cyberwave**
- 🚀 **[UGV Beast first-config guide](https://cyberwave.com/waveshare/ugv-beast)** — start here (flash, network, pair).
- 🖥️ **[Cyberwave Edge with the CLI](https://docs.cyberwave.com/feature-reference/edge/overview#use-cyberwave-edge-with-the-cli)** — managed install & operation.
- 🐍 **[Cyberwave Python SDK](https://docs.cyberwave.com/overview/tools/python-sdk#python-sdk)** — control twins from code.
- 📚 [docs.cyberwave.com](https://docs.cyberwave.com) — full platform docs.

**This driver (in-repo deep reference)**
- [docs/edge-ros-ugv-beast-setup/edge-ros-ugv-beast.md](docs/edge-ros-ugv-beast-setup/edge-ros-ugv-beast.md) — complete MQTT command & telemetry reference.
- [docs/edge-ros-ugv-beast-setup/UGV-Beast-conf.md](docs/edge-ros-ugv-beast-setup/UGV-Beast-conf.md) — from-source build, SSH, and launch setup.
- [docs/ADAPTIVE_CAMERA.md](docs/ADAPTIVE_CAMERA.md) — adaptive camera / WebRTC streaming notes.

**Waveshare (upstream hardware)**
- [UGV Beast PI ROS2 wiki](https://www.waveshare.com/wiki/UGV_Beast_PI_ROS2) — official robot setup.
- [`waveshareteam/ugv_ws`](https://github.com/waveshareteam/ugv_ws) — upstream ROS 2 stack we build on.

## CI images

PR images are tagged from the loaded ARM64 image after unit tests, secret
scanning, smoke tests and E2E checks pass. Publication does not rebuild it.

Release tags are pushed in order: channel/version-scoped SHA tag, version tag,
then the moving channel tag. The scoped tags use 12 SHA characters and replace
the previous bare seven-character SHA tags for new builds. Existing bare tags
are retained. Unknown release modes fail before publication.

PR tag cleanup scans only the monorepo image repositories listed in
`.github/scripts/pr-image-repositories.txt`. Branch and build-cache tags are
excluded, and manual cleanup defaults to a dry run.

## Contributing

Contributions are welcome! Please open an issue for bugs or feature requests, and
submit a pull request with improvements. When reporting a problem, include your
driver version, the `cyberwave edge logs` output, and the command payload you sent.

## Support

- 📚 Documentation: [docs.cyberwave.com](https://docs.cyberwave.com)
- 💬 Community: [Discord](https://discord.gg/dfGhNrawyF)
- 🐛 Issues: [github.com/cyberwave-os/cyberwave-edge-ros-ugv/issues](https://github.com/cyberwave-os/cyberwave-edge-ros-ugv/issues)

## License

This project is licensed under the Apache 2.0 License — see the [LICENSE](https://opensource.org/licenses/Apache-2.0) file for details.
## Onboard microphone

The Waveshare UGV Audio Driver Board is declared as sensor `audio` in the asset
schema and exposed through `capabilities.sensors`. The driver uses the sensor's
name for WebRTC routing and its id for health. Stereo capture runs at 48 kHz,
16-bit PCM; the Cyberwave SDK encodes and signals Opus over WebRTC.

Audio is enabled by default when the microphone is declared:

```bash
CYBERWAVE_METADATA_ENABLE_AUDIO=true
CYBERWAVE_METADATA_AUDIO_DEVICE=default
```

Set `CYBERWAVE_METADATA_ENABLE_AUDIO=false` to prevent microphone capture,
audio offers and automatic reconnect. The environment overrides twin metadata,
then the sensor parameters. No microphone is opened for a twin without a
declared audio sensor. To select a particular input, set
`CYBERWAVE_METADATA_AUDIO_DEVICE` to its PortAudio index or an unambiguous name.
The driver rejects an unavailable selection instead of switching to another input.

`start_audio` and `stop_audio` use the standard twin command topic and SDK command
responses, including in NO_OP mode. Stop releases the input device and prevents
automatic restart until an explicit start or lifecycle reactivation. Disabling
audio also rejects subsequent start requests. Deactivation and shutdown close
capture and WebRTC. A missing device is retried every 15 seconds without
interrupting rover control. Streaming does not automatically record audio.

On Linux, the container needs `/dev/snd` access and host audio permissions; map
the devices and audio group using the deployment's existing device permissions.
The image installs the SDK microphone extra and `libportaudio2`.

Catalog reconciliation applies this sensor to saved assets on backend startup.
Existing twins need a reviewed schema resync to receive the new sensor; startup
reconciliation only updates assets. The UGV driver consumes the resulting
`capabilities.sensors` snapshot.

Verified hardware specifications are retained in the sensor's
`extensions.cyberwave.hardware` and survive capability normalization:

| Item | Specification |
| --- | --- |
| Board / manufacturer | UGV Audio Driver Board / Waveshare |
| USB audio controller | Solid State System (3S) SSS1629A5 |
| Input described by Waveshare | Dual-track microphone |
| ADC / transport | 16-bit, two channels; USB 2.0 full-speed, USB Audio Class 1.1 |
| Controller sampling rates | 8, 11.025, 12, 16, 22.05, 24, 32, 44.1, 48 kHz |
| ADC gain | −7.5 to +39 dB, 1.5 dB steps |
| ADC performance at 0 dB gain | 83 dB typical dynamic range, 82 dB typical SNR, −77 dB typical THD+N |
| Capsule model, MEMS/electret type, sensitivity, polar pattern | Not published; 360° omnidirectional coverage is unverified |

ADC performance is not a measurement of the microphone capsule. Its schema pose
uses the chassis reference; the capsule position has not been measured.

Sources: [Waveshare UGV Beast](https://www.waveshare.com/product/ugv-beast.htm),
[3S SSS1629A5 datasheet, pp. 3 and 5](https://files.waveshare.com/upload/2/29/SSS1629A5.PDF).
See also the [Cyberwave microphone contract](../../docs-mintlify/feature-reference/edge/drivers/native-microphone-driver.mdx).

Verification includes unit tests for configuration, lifecycle races and stereo
frames; authenticated MQTT TCP/TLS integration tests; and an audio flow that
decodes real WebRTC packets from synthetic PortAudio input:

```bash
pytest mqtt_bridge/tests/test_audio.py tests/integration/test_audio_streaming.py -q
# Against an isolated local broker:
python tests/e2e/audio_sdk_probe.py --port 1883 --output /tmp/ugv-audio.json
```
