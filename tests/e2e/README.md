# Built-image ROS/MQTT regression probe

Run from the UGV driver directory with Python 3 and Docker. Build the image
from the `cyberwave-edge-nodes` context first; the commands below use the verified
review tag:

```bash
python3 tests/e2e/run_container.py cyberwaveos/ugv-driver:cyb-4680-review --output /tmp/ugv-e2e-results
```

The runner creates a uniquely named internal Docker network, anonymous local
Mosquitto broker, and one SDK-based driver container. It
exposes no host ports, hardware devices, Docker socket or real credentials.
Cleanup removes only resources created by that invocation. The image and broker
image must be available to Docker; Docker may pull `eclipse-mosquitto:2`.

The container probe launches the installed production bridge with its installed
configuration. A temporary copy of the mapping disables hardware camera process
management and internal wheel odometry because this fixture supplies ROS Images,
JointStates and Odometry itself. It uses real rclpy DDS, real paho MQTT, installed
driver handlers and the installed Cyberwave SDK; no pytest conftest or ROS mocks.

Checks cover UUID namespacing, live velocity commands, simulation-command rejection,
exact final servo targets, persistence against zero joint feedback, pose message
envelopes, padded ROS Image decoding, and actual aiortc H264 RTP loopback with
image identity assertions. The test forces the installed H264 codec, verifies
that the negotiated SDP excludes VP8, and decodes the received frame. Video loopback negotiates SDP locally; it does not validate
Cyberwave's broker WebRTC signaling or browser/backend rendering. Simulated
hardware does not constitute physical robot qualification.

Readiness requires namespaced ROS subscriptions and a read-only MQTT status
reply, with a bounded 60-second startup allowance. ROS subscriptions alone do
not prove that the SDK command binding has finished initializing.

Results and complete bridge logs are written under `--output`; failures exit
nonzero. The only supported driver transport is `--transport sdk`; direct-paho fallback is retired.

## SDK/API feature suite

```bash
python3 tests/e2e/run_container.py cyberwaveos/ugv-driver:cyb-4680-review \
  --feature-probe --output /tmp/ugv-features
```

This uses the image-installed driver and public SDK against an isolated broker,
real ROS DDS/Nav2 actions, synthetic sensors and a disposable HTTP API fixture.
It verifies command acknowledgements/rejections, NO_OP, estop and controller
policy, measured camera health and calibration, capture/answer-wait cancellation,
joint targets, anchored pose, IMU/LiDAR, navigation goal/path/pause/cancel,
inactive-state guards, deferred configuration refresh and ordered shutdown.
The HTTP fixture checks wire contracts and workspace/auth routing; it does not
qualify backend database persistence. Catalog export is separately compiled by
the actual backend in `tests/integration/check_backend_manifest.py`.

For the optional Zenoh production variant, build from `cyberwave-edge-nodes`
with `--build-arg CYBERWAVE_ZENOH=true`, then run:

```bash
python3 tests/e2e/run_container.py cyberwaveos/ugv-driver:cyb-4680-review-zenoh \
  --feature-probe --zenoh --output /tmp/ugv-zenoh
```

The Zenoh variant uses a loopback-only router with discovery disabled and checks
ROS-to-SDK IMU and point clouds over Zenoh, plus continuing MQTT commands and
telemetry after router loss. Unit/integration coverage can be run without ROS:

```bash
PYTHONPATH=scripts/ugv_beast/ugv_bringup/ugv_bringup python -m pytest \
  mqtt_bridge/tests tests/integration tests/e2e/test_colab_sdk_flow.py \
  scripts/ugv_beast/ugv_bringup/test/test_ugv_driver_core.py -q
```

MQTT integration tests create authenticated loopback TCP/TLS brokers, exercise
reconnection, request/response and packet limits, and compare batch joint bytes.
Zenoh integration uses real SDK DataBus sessions. Review regressions cover
calibration retry timing, MQTT shutdown races, camera command ordering,
recording preservation and lifecycle teardown.

## Current refactor qualification

The review runtime images, based on the official ARM64 builds with the current
Python modules installed, passed **217 E2E checks**: 45 native, 45 canonical,
60 SDK/API/Nav2/lifecycle feature checks, three signaling checks and 64
optional-Zenoh feature checks. Workspace smoke/build checks pass, and all
26 installed production modules match this checkout by SHA-256.

The Python 3.11 unit/integration/UART-core suite passed **506 tests with one
host USB-camera skip**. Workflow and cleanup coverage passed **23 tests plus
202 subtests**, including publication gates, exact-image tagging, transport
retries and explicit repository ownership. The unchanged manifest compilation
baseline is eight topics and 15 public commands.

Results and complete driver logs are in `/tmp/ugv-review-qualified-{native,canonical,features,signaling,zenoh}`;
unit/integration output is `/tmp/cyb-4680-review-qualification-tests.log` and
workflow results are `/tmp/cyb-4680-review-ci-qualification.log`.

These checks use real ROS, SDK 0.7.4, brokers, TLS, media and Zenoh with simulated
hardware and a disposable HTTP contract fixture. Physical movement, optical
calibration, production TURN and backend/recorder/UI persistence remain separate
qualification. Registry publication and deletion are checked with test doubles.

## Local platform fixture

`platform_smoke.py --token-file LOGIN_JSON --asset LOCAL_ASSET_UUID --output DIR`
creates a task-owned local environment/twin, assigns the seeded UGV keyboard
controller, saves revision-guarded locomotion/camera key mappings and prepares
a Simulate input session. It checks `capabilities.sensors` and records available
UGV/LLM templates. It retains these records for browser inspection and refuses
non-loopback API URLs. JSON token files must contain a `token` property.

`sdk_platform_probe.py API_TOKEN_JSON PLATFORM_RESULT_JSON OUTPUT_JSON` runs
inside the built driver image against Docker Desktop host ports 8000/1883.
It uses the installed SDK to fetch the created twin, select Live mode and send
`commands.move_forward()` then `commands.stop()` to the authenticated local
broker, independently observed with paho. Use a disposable workspace-scoped
`cw_` API token; browser login tokens cannot authenticate the MQTT broker.
SDK 0.7.4 derives its MQTT username from the API token; the raw paho observer
uses the SDK identity helper. No credentials are printed.

These are distinct checks: `run_container.py --transport sdk` tests the bridge's
SDK transport with raw MQTT command ingress; `sdk_platform_probe.py` tests SDK
command production and backend lookup, without claiming physical actuation.
An SDK helper may attach a policy on first use and invalidate saved input
revision checks; review and resave the task fixture mappings before subsequent
browser input preparation if the platform reports `robot_changed`.

## Authenticated installed-driver integration

After creating a task twin and a short-lived workspace API token, run the SDK driver
against a disposable local platform fixture:

```bash
python3 tests/e2e/run_platform_container.py cyberwaveos/ugv-driver:cyb-4680-review \
  --network ugv_audit_default \
  --token-file /tmp/ugv-platform-smoke/sdk-auth.json \
  --twin-file /tmp/ugv-platform-smoke/twin.json \
  --broker nanomq --port 1883 --base-url http://django:8000 --topic-prefix local --camera-coordinates canonical \
  --output /tmp/ugv-authenticated-final
```

Use the broker endpoint and topic prefix of your local stack. For the frontend
with `NEXT_PUBLIC_ENVIRONMENT=local`, use `--topic-prefix local` and configure
the simulator with `CYBERWAVE_TOPIC_PREFIX=local`; observe `localcyberwave`
topics. An unprefixed observer cannot establish that browser commands are absent. The runner mounts
only the probe, task token/twin JSON and output directory; production Python code
comes entirely from the image. It derives the local broker username from the task
token and supplies the driver's explicit `broker.username` override. Tokens are
read inside the container, never placed in command arguments, and redacted from
saved bridge logs. It removes only its uniquely named containers and leaves the
existing compose network/services intact. The SDK driver exercises the same
ROS/MQTT/video assertions as the isolated runner. Broker feedback is verified;
REST persistence and browser WebRTC signaling require separate validation.

For simultaneous browser observation, add `--hold-feedback-seconds 20` to keep
the final simulated odometry and camera joint feedback active before cleanup.

## Capture, battery and joint-coordinate regressions

The probe now checks absent/stale capture, recovery with new pixels, sensor-bound
JPEG snapshots (including nested command rejection), and battery percentages.
Run the SDK driver with `--camera-coordinates native` and
`--camera-coordinates canonical`. ROS servo targets stay unchanged; canonical
asset feedback uses the opposite sign. The isolated fixture provides the
selected joint schema. For platform runs, select the convention of the actual
API twin; the imported current UGV fixture uses `canonical`.

Capture loss is held for more than 10 seconds to test real-time freshness.
These tests do not certify a physical camera, battery calibration or optical FOV.

## Colab SDK control regression

Adapted from `[prod]_ugv_beast_sdk_control.py`, this optional sequence uses the
image-installed SDK 0.7.4, its real directional burst APIs and a declared camera
sensor ID:

```bash
python3 tests/e2e/run_container.py cyberwaveos/ugv-driver:cyb-4680-review \
  --colab-sdk-flow --output /tmp/ugv-colab-results
```

The isolated Docker network has no external routing or hardware devices. Live
command envelopes target only simulated ROS hardware. Each forward/left/backward/
right burst must reach MQTT repeatedly, produce ROS velocity with the expected
sign and requested speed, and finish at zero velocity. Cleanup always sends stop and disconnects.
The test waits for both MQTT stop receipt and zero ROS velocity before checking
completion, because those observations can arrive in different orders.
A sensor-bound SDK photo command must return the injected image pixels.

The fixture supplies an already attached teleop policy; this does not test REST
policy attachment. It tests driver snapshots rather than the notebook cloud
`get_frame` retrieval path. No Colab credentials, package upgrades or production
endpoints are used; physical movement and cloud recording remain separate
qualification steps.

## Historical validation before the SDK lifecycle refactor

The review image passed 43 SDK and 44 direct-paho assertions with the Colab flow
for each of the native and canonical joint schemas. The authenticated local
platform passed another 24 SDK and 25 direct-paho assertions: 223 in total.
The full Python suite passed 349 tests with one physical-camera skip; the minimal
CI environment passed 279 with nine dependency/hardware skips. These are local
results, not a claim that remote PR CI or physical qualification has completed.

The capture-health regression uses the installed SDK health implementation with
an advanced test clock. It verifies stale and recovered health payloads without
waiting a real minute. Container capture-loss tests separately stop ROS images
for more than 10 seconds and verify fresh-pixel recovery.

## CI execution

The UGV workflow runs the Colab failure-cleanup test alongside `mqtt_bridge/tests`.
After building the ARM64 image, it runs this directory's container runner with
`--colab-sdk-flow` for both native and canonical joint coordinates. Each run
covers the SDK transport and reuses the built image. The feature probe also
qualifies SDK request/response, Nav2, lifecycle, calibration, refresh and optional sensors. This applies to
pull requests and qualifying dev, staging and production pushes under the existing
UGV/shared-edge path filters; manual runs honor `skip_tests`.

An assertion failure fails the job. The canonical run still executes if the native
run fails, provided the image built and the workflow has not been cancelled.
Each run has a ten-minute timeout. JSON results, bridge logs and runner output
are uploaded even after failure and retained for fourteen days. Authenticated
platform and physical-robot qualification remain separate; CI uses an isolated
broker and simulated ROS hardware without production credentials or devices.

### Camera auto-start and signaling

Run the installed bridge with automatic video startup enabled:

```bash
python3 tests/e2e/run_signaling.py cyberwaveos/ugv-driver:local \
  --output /tmp/ugv-signaling-results
```

This test publishes simulated ROS images, receives the bridge offer through an
isolated MQTT broker, sends a WebRTC answer, and checks decoded image pixels.
It runs the SDK transport. Unlike the track loopback check,
it exercises the actual bridge startup and signaling path. CI runs it against
the built ARM64 image and retains the bridge logs and JSON results.

The test does not cover physical camera capture or external STUN/TURN routing.

### Physical camera through the platform

After pairing the robot and starting its driver, run this read-only check with
`cyberwave` and `Pillow` installed and `CYBERWAVE_API_KEY` set in your shell:

```bash
python3 tests/e2e/verify_live_video.py \
  --api https://api-dev.cyberwave.com \
  --twin YOUR_TWIN_UUID --sensor YOUR_CAPABILITY_SENSOR_ID \
  --output /tmp/ugv-live-video
```

The probe checks `capabilities.sensors`, requests live cloud frames through the
installed SDK, decodes them, and requires at least five samples with three
different decoded RGB pixel hashes. It saves the latest JPEG and a JSON result without
credentials. Run it before startup to establish a failing baseline, then after
startup to verify changing physical-camera imagery. Correlate the result with
the driver logs showing WebRTC connected and advancing capture counters; a
cloud-frame check alone does not diagnose signaling failures or prove USB
reconnect behavior. This test sends no movement commands and is separate from
isolated CI, since it requires a paired physical device and platform credentials.

The sampling timeout does not interrupt an in-flight SDK HTTP request.
For unattended runs, also apply an outer process timeout (for example,
`timeout 150s python3 tests/e2e/verify_live_video.py ...` on Linux).

### Physical Colab movement qualification

`physical_colab_flow.py` adapts the notebook movement sequence for the paired
robot. It must run inside the active driver container with ROS sourced and its
existing dev credentials. It requires `--allow-physical-motion` and checks that
`--twin` matches the container twin before sending commands. This is an opt-in
hardware test, never an automatic CI step. Clear the robot's movement area first.

The probe uses the installed Cyberwave SDK in Live mode. It verifies the initial
stop, forward/backward commands at 0.15 m/s for 0.8 seconds and left/right turns
at 0.5 rad/s for 1.5 seconds. Each movement must reach ROS at the requested speed,
end at zero velocity and produce wheel-encoder changes in the expected direction.
It records odometry separately: encoder motion does not prove chassis travel
without slip or correct platform pose rendering. Cleanup sends SDK stop and a
local ROS zero-velocity fallback, including after a failed assertion.

Copy the script into the paired container, then run:

```bash
docker exec YOUR_DRIVER_CONTAINER bash -lc '
  source /opt/ros/humble/setup.bash
  python3 /tmp/physical_colab_flow.py \
    --twin YOUR_TWIN_UUID --namespace YOUR_ROS_NAMESPACE \
    --output /tmp/physical-colab.json --allow-physical-motion
'
```

This probe currently targets dev MQTT topics over TLS. Run `verify_live_video.py`
afterward to validate cloud camera frames independently. A successful command
check with unchanged encoders is a failure, not proof of physical movement.

## SDK compatibility

Run the driver suite with the Docker/CI pin, `cyberwave==0.7.4`. The signaling
facade and capture-health tests deliberately exercise SDK integration internals.
When upgrading the SDK, review these tests and the corresponding driver hooks
together, then rerun built-image signaling and capture-loss checks. Passing with
a different monorepo SDK version is not a substitute for testing the shipped pin.
Install `jsonschema` for the formal battery-schema check; CI installs it explicitly.

Historical SDK-pin-only baseline, before the lifecycle refactor: the upgrade passed 386 Python tests (one host V4L2 skip) on Python 3.11 and
3.12. The final ARM64 image passed 43 SDK and 44 direct-paho ROS/MQTT checks for
each native/canonical joint schema, plus three signaling checks per transport:
180 E2E checks. The installed SDK version and handler source hash were verified.
These checks use simulated hardware and isolated brokers; physical motion and authenticated cloud persistence require separate qualification.
The refactored feature suite now exercises real Nav2 actions with simulated
action servers; see the current qualification section above.
