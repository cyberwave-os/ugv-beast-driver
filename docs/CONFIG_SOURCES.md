# Configuration sources — twin JSON vs mapping YAML (internal)

This driver reads config from two places. Getting the split right is what keeps the
digital twin authoritative for identity while ROS/hardware config stays local.

**Golden rule:** twin / asset / environment / sensor data → the edge-core **JSON
files** (or the Cyberwave SDK). ROS 2 / mechanical / hardware-capture config → the
**mapping YAML** (`config/mappings/robot_ugv_beast_v1.yaml`).

## The one reader

All JSON + `CYBERWAVE_*` env reading is centralized in
[`mqtt_bridge/edge_driver_env.py`](../mqtt_bridge/edge_driver_env.py):

- `build_twin_config(environ, config_dir=...)` — pure, testable; reads all six files once.
- `load_twin_config()` — process entrypoint, memoized on the twin file's mtime.
- `log_twin_config(logger, cfg)` — surfaces every read value (anti-discard guard).

Files (edge-core materializes these in `CONFIG_DIR`, bind-mounted at `/app/.cyberwave`):
`{twin_uuid}.json` (via `CYBERWAVE_TWIN_JSON_FILE`), `edge.json`, `environment.json`,
`cameras.json`, `fingerprint.json`, `credentials.json`.

## Source-of-truth matrix

| Setting | Source | Path / precedence |
|---------|--------|-------------------|
| Camera sensor id (WebRTC `sensor`) | Twin JSON | `capabilities.sensors[].id` (first `rgb`); fallback: `asset.capabilities.sensors` only; metadata and raw universal-schema sensor declarations are ignored |
| Sensor type | Twin JSON | normalized (`camera`/`rgb_camera`/`rgbd`→`rgb`, `depth_camera`→`depth`) |
| Camera TF `frame_id` | Twin JSON | `sensors[].parent_link` (e.g. `camera_link`) |
| Video device | env + JSON | `CYBERWAVE_METADATA_VIDEO_DEVICE` > `metadata.sensors_devices[id]` > `edge.json.metadata.cameras` > `cameras.json` (`twin_to_device`→`devices[index].primary_path`); YAML `video_device: "auto"` last resort |
| `edge_configs` | Twin JSON | `metadata.edge_configs` (`{}` when absent) |
| `edge_fingerprint` | Twin JSON | `metadata.edge_fingerprint` (cross-checked vs `fingerprint.json`) |
| `registry_id` | Twin JSON | `asset.registry_id` |
| `environment_uuid` | environment.json | `uuid` > `CYBERWAVE_ENVIRONMENT_UUID` env |
| MQTT host/port/TLS, base_url, environment, log levels | env | `CYBERWAVE_*`; `credentials.json.envs` best-effort fallback |
| Camera capture: `image_topic`, `pixel_format`, `image_width/height`, `capture_fps`, `stream_fps`, `supported_formats`, `adaptation.*`, `io_method`, `managed_by_bridge`, `camera_info_url`, `format`, `auto_*` | Mapping YAML | ROS/usb_cam hardware |
| `joints`, `internal_odometry`, `robot_constants`, `command_registry`, `capabilities.upstream_*` | Mapping YAML | ROS/mechanical |

## TF frame bridge (two-URDF nuance)

The twin's `parent_link` is `camera_link`. The **deployed ROS URDF** (`ugv_description/
urdf/ugv_beast.urdf`, cloned from `github.com/DUDULRX/ugv_ws`, loaded by
`robot_state_publisher`) names the RGB link **`pt_camera_link`** and has no
`camera_link`. usb_cam stamps `camera_info` in the twin `frame_id` (`camera_link`), so
the node publishes a static transform `pt_camera_link → camera_link`
(`_start_camera_frame_bridge`, using `URDF_RGB_CAMERA_LINK` +
`static_tf_command` in `plugins/camera_device_manager.py`) to keep TF valid. WebRTC
itself does not use `frame_id`. Follow-up: align the twin's `parent_link` with the
URDF (`pt_camera_link`) on the backend and drop the shim.

## Capture and recovery

The driver keeps the camera selected by the twin, edge configuration or explicit
environment override pinned during watchdog recovery. If that device disappears,
it waits for the same device instead of selecting another host camera. Use a
stable `/dev/v4l/by-id/` path when the camera supports one. Device bindings in
`metadata.sensors_devices` remain valid; they are distinct from sensor declarations.

The manager resolves that stable path when it starts `usb_cam`, passing the
current canonical device such as `/dev/video0`. The Humble camera binary on the
UGV misinterprets relative by-id links as `/dev/../../video0` and exits despite
the camera being present. Resolution happens again on each restart, so a USB
replug can change the video number without losing the selected camera identity.

Startup requires a real ROS image within 10 seconds. A capture timeout identifies
the camera device and ROS image topic as diagnostic targets, separately from a
WebRTC signaling timeout; retry/backoff belongs to the SDK video runner. Once running, video and
snapshots require a frame younger than 10 seconds. A capture stall pauses video
without placeholders and makes snapshots fail until capture resumes. The wait is
cancellable, logs once per episode, and logs recovery. Closing the track raises
`MediaStreamError`, including when a cached frame exists. This freshness policy
assumes a continuously publishing UGV camera; it is not a generic policy for
on-change sensors.

Snapshots carry the declared sensor ID and reject a request for another sensor.
The camera shares the driver's native SDK MQTT client and does not create a second connection. A publish error is reported when the transport
returns one, including the SDK 0.7.4 `False` result for a refused publish.
Successful submission is not a confirmed delivery receipt.

Only valid ROS images advance `captured_frame_count`. The driver supplies measured
capture freshness, captured/sent counts, actual ICE state and `kind=camera`
configuration to BaseDriver's sole SDK heartbeat. Streamer health and the old
optimistic publisher are disabled. Capture freshness remains 10 seconds and is
independent of peer connectivity. Device recovery runs on a bounded worker so
it cannot block ROS capture or the motion watchdog.

## Motion and telemetry

SDK directional commands supply `data.linear_x` or `data.angular_z`. The driver
preserves the requested magnitude, derives direction from the command, and uses
the existing velocity clamps and 500 ms deadman. SDK right turns use a positive
magnitude, so the command supplies the negative sign. Invalid numeric inputs are
rejected. Keyboard commands without those fields retain their existing behavior.

Explicit-speed directional commands replace the current velocity: forward/backward
set angular velocity to zero, and turns set linear velocity to zero. They do not
compose independent gamepad axis messages. For arc steering, send one
`velocity_command` containing both `linear_x` and `angular_z` with its duration;
the existing velocity contract handles both axes together. Keyboard commands
without explicit speeds retain combined-key behavior.

The final interpolated pan/tilt target is sent to ROS before completion is
published. For recognized UGV head schemas, joint position transforms reconcile
native and canonical axes. Explicit YAML calibration takes precedence; unknown
schemas leave the configured transforms unchanged. Native hardware command
directions are preserved. Joint telemetry describes commanded servo state, not
an independent encoder measurement.

The shared pose projection sends position and rotation through the SDK, plus an
atomic legacy pose for existing consumers. The environment anchor and measured
TF determine the world pose; unknown transforms suppress publication. Explicit
MQTT username overrides reach the SDK client. The production broker fallback
remains unchanged, and setup.py matches the Docker/CI SDK 0.7.4 pin.

## Battery reporting

Battery readings publish on `battery/status` with a percentage from 0 to 100.
A valid ROS `BatteryState.percentage` is a fraction from 0 to 1 and is converted
accordingly. Missing, nonfinite or out-of-range fractions are not published and
are not guessed from voltage. One warning per invalid episode includes available
voltage; valid readings log recovery.

The vendor Float32 voltage topic retains its existing 3S LiPo estimate over
9.0–12.6 V, clamped to 0–100 percent. This estimate is not calibrated state of
charge. The shared battery schema requires a usable percentage, so a voltage-only
BatteryState error cannot be represented as successful battery telemetry.

## Validation and troubleshooting

Tests under `mqtt_bridge/tests` cover configuration precedence, device identity,
coordinate transforms, battery contracts, fresh frames and real SDK health
payloads. See [the container test guide](../tests/e2e/README.md) for installed-driver
ROS/MQTT/H264 checks and the adapted Colab control flow. Follow
[qualification cases](../tests/e2e/QUALIFICATION.md) for browser and hardware
acceptance; broker receipt alone does not prove rendering or physical motion.

When capture fails, first check the selected device, resolved ROS topic, image
encoding and row stride. For missing sensor identity, refresh the twin from the
normalized API rather than restoring raw-schema or metadata sensor fallbacks.
For unexpected direction, inspect the bound joint axes and explicit YAML
calibration before changing hardware signs. Build and size evidence is recorded
in [IMAGE_OPTIMIZATION.md](IMAGE_OPTIMIZATION.md).

## Rollout and diagnostics

Before upgrading a deployed UGV, fetch its API twin and confirm that the camera
appears in `capabilities.sensors` with the expected ID and device binding. This
change does not prove that every deployed twin has been migrated. Streamer
initialization warns when the camera sensor ID is missing; it does not invent an
identity or restore legacy fallbacks. Refresh legacy
cached JSON from the normalized API; resolve missing capabilities in the backend
rather than restoring raw-schema sensor fallbacks in the driver.

Unsupported joint schemas preserve YAML transforms and produce a warning with the
validation reason. Repeated reloads with the same failure do not repeat the warning.
An unknown schema is not proof of an inverted camera; compare its axes and explicit
calibration before changing signs. Malformed image diagnostics are limited to one
error every ten seconds and rejected frames never refresh capture health.

Direct-paho support has been retired. The native SDK owns keyed signaling
subscriptions and reconnection. A small registry binding preserves MQTT v5
properties, unknown-command replies and the live navigation source policy.
Event subscriptions use QoS 1; latest-wins joint setpoints use QoS 0 + no_local
because 0.7.4 passes an invalid paho argument combination for QoS 1 + no_local.
The ROS tick restores event QoS after reconnect, because 0.7.4's default
resubscribe drops it to QoS 0. No additional MQTT client or flush thread is used.

The shared SDK REST client receives bounded connect/read timeouts through its
public generated ApiClient call boundary. Workspace selection comes from
`CYBERWAVE_WORKSPACE_ID` or the edge credentials workspace. All configuration
input files participate in cache invalidation; schema/device/anchor changes
wait for an inactive→active transition. A malformed refresh is ignored.

## UGV camera FOV and capability declarations

The driver consumes camera identity and parameters from `capabilities.sensors`
on the twin, falling back only to `asset.capabilities.sensors`. It never merges
sensor declarations from `metadata.sensors`, `_production_capabilities` or raw
`universal_schema.sensors`. Keep `metadata.sensors_devices`: those bindings
select hardware and are not duplicate sensor declarations.

Cyberwave derives API capabilities from the stored asset schema and the twin's
schema snapshot. Correct deployed sensors through the existing asset sensor PATCH
API and, when the twin retains an old snapshot, its revision-guarded schema PATCH
API. Verify `capabilities.sensors` on both records afterward. Do not PUT an invented
capabilities field or have the runtime driver rewrite catalog data. Before removing
a legacy metadata sensor, preserve any unique declaration through the supported
sensor authoring API and verify it is exposed in capabilities.

For the supplied 160-degree diagonal lens specification, a 640 by 480 pinhole
model gives `vfov_rad = 2.569930378050625` (147.246164 degrees vertically):
`2 * atan(tan(radians(160) / 2) * height / hypot(width, height))`.
Persist `parameters.vfov_rad` for the camera FOV; the API can still expose its
derived `fov_degrees` compatibility field. Pan/tilt travel is not lens coverage.
This approximation uses the supplied diagonal interpretation. Fisheye calibration
or a cropped 1280 by 720 stream needs measured intrinsics; changing capture size
alone does not establish optical coverage.

The dev asset used by `ugv-2` and its twin snapshot were corrected through these
APIs. Sensor ID `default`, pose, dimensions and device bindings were preserved.
Neither record contained `metadata.sensors`; both expose the corrected canonical
value through `capabilities.sensors`. No backend or frontend source change is
required for this correction.
