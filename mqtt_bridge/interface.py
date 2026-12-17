"""One declarative interface for runtime wiring and backend catalog authoring."""
from cyberwave.driver import (CallbackGroup, CommandArg, CommandArgs,
    DriverInterfaceRegistry, DriverOperationMode, ProtocolArgs, PublisherArgs, TopicSpec)

ALL_MODES = frozenset(DriverOperationMode)
DIRECTIONAL = ("move_forward", "move_backward", "turn_left", "turn_right")
ALIASES = ("actuation", "velocity_command", "camera_up", "camera_down", "camera_left",
           "camera_right", "camera_default", "chassis_light_toggle", "camera_light_toggle", "led_toggle", "get_status")
COMMANDS = DIRECTIONAL + ("locomotion_velocity", "camera_servo", "lights", "take_photo",
    "battery_check", "status_query", "start_video", "stop_video", "start_audio", "stop_audio",
    "start_speaker", "stop_speaker", "set_volume", "set_camera_format", "estop")
# Stock UART has no verified OLED consumer.
OPTIONAL_COMMANDS = ("oled_ctrl",)


def number(name, *, unit=None, minimum=None, maximum=None):
    return CommandArg(name, type="number", unit=unit, minimum=minimum, maximum=maximum)


def declare_interface(iface, driver):
    command_topic = TopicSpec(namespace="twin", leaf="command", payload_schema_ref="TwinCommandPayload")
    specs = {
        "camera_servo": (number("pan", unit="rad"), number("tilt", unit="rad")),
        "lights": (number("pwm", minimum=0, maximum=255),),
        "locomotion_velocity": (CommandArg("velocity_command", type="object", required=True),),
        "set_camera_format": (CommandArg("pixel_format", type="string"),
            CommandArg("width", type="integer", minimum=1), CommandArg("height", type="integer", minimum=1),
            number("fps", minimum=1, maximum=30)),
        "set_volume": (number("volume", minimum=0, maximum=1), CommandArg("sensor", type="string")),
    }
    for name in COMMANDS + ALIASES + OPTIONAL_COMMANDS:
        args = specs.get(name, ())
        if name in DIRECTIONAL:
            args = (number("linear_x" if name.startswith("move") else "angular_z",
                           unit="m/s" if name.startswith("move") else "rad/s", minimum=0),)
        iface.add_listener(command_topic, CallbackGroup(driver.on_robot_command),
            protocol=ProtocolArgs(source_types=("tele",), command_input=True),
            command=CommandArgs(name=name, catalog_hidden=name in ALIASES + OPTIONAL_COMMANDS,
                continuous=name in DIRECTIONAL, description=f"UGV Beast {name.replace('_', ' ')}", args=args),
            operation_modes=ALL_MODES)
    iface.add_listener(TopicSpec(topic_slug="cyberwave/twin/{twin_uuid}/navigate/command", payload_schema_ref="TwinNavigationCommandSchema"),
        CallbackGroup(driver.on_navigation_command),
        protocol=ProtocolArgs(direction_notes="Server-owned live navigation; accepts_navigation_command validates tele/edge and the cross-runtime stop exception"),
        operation_modes=ALL_MODES)
    iface.add_listener(TopicSpec(namespace="joint", leaf="update", payload_schema_ref="JointAggregatedPayload"),
        CallbackGroup(driver.on_joint_command), protocol=ProtocolArgs(source_types=("tele",), command_input=True),
        operation_modes=ALL_MODES)
    for namespace, leaf, schema in (("joint", "update", "JointAggregatedPayload"),
        ("twin", "position", "TwinPositionPayload"), ("twin", "rotation", "TwinRotationPayload"),
        ("twin", "battery/status", "twin.battery.v1"), ("twin", "navigate/status", "NavigationStatusPayload")):
        iface.add_publisher(TopicSpec(topic_slug=f"cyberwave/{namespace}/{{twin_uuid}}/{leaf}", payload_schema_ref=schema),
            CallbackGroup(), publisher=PublisherArgs(), operation_modes=ALL_MODES,
            protocol=ProtocolArgs(source_types=("edge",), command_input=False,
                direction_notes="Physical state from this driver; subscribe with SDK consumers"))


def export_interface():
    from cyberwave.driver.interface.registry_mixin import InterfaceRegistryMixin
    class Callbacks(InterfaceRegistryMixin):
        def __getattr__(self, _):
            return lambda *args: None
    iface = DriverInterfaceRegistry()
    callbacks = Callbacks()
    callbacks.define_interface_defaults(iface)
    declare_interface(iface, callbacks)
    return export_registry(iface)


def export_registry(iface):
    """Preserve compound topic keys collapsed by the SDK 0.7.4 exporter."""
    from cyberwave.driver.interface.registry import resolve_topic_path
    result = iface.to_cw_driver_dict(registry_id="waveshare/ugv-beast")
    buckets = {}
    seen = set()
    for mode in ALL_MODES:
        for is_listener, entries in ((True, iface.listeners_for_mode(mode)), (False, iface.publishers_for_mode(mode))):
            for entry in entries:
                key = (is_listener, id(entry))
                if key in seen or not entry.topic.enable_mqtt:
                    continue
                seen.add(key)
                slug = resolve_topic_path(entry.topic, "{twin_uuid}")
                bucket = buckets.setdefault(slug, DriverInterfaceRegistry())
                if is_listener:
                    bucket.add_listener(entry.topic, entry.callbacks, protocol=entry.protocol,
                        command=entry.command, operation_modes=ALL_MODES)
                else:
                    bucket.add_publisher(entry.topic, entry.callbacks, protocol=entry.protocol,
                        publisher=entry.publisher, from_ros=entry.from_ros, operation_modes=ALL_MODES)
    result["mqtt"]["twin"] = {}
    result["mqtt"]["joint"] = {}
    for slug, bucket in buckets.items():
        namespace = slug.split("/")[1]
        exported = bucket.to_cw_driver_dict(registry_id="waveshare/ugv-beast")["mqtt"].get(namespace, {})
        if exported:
            leaf = slug.split("/{twin_uuid}/", 1)[-1]
            result["mqtt"].setdefault(namespace, {})[leaf] = next(iter(exported.values()))
    return result
