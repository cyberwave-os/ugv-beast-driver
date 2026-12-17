"""Measured per-camera health, supplied to BaseDriver's sole SDK heartbeat."""


def camera_health(streamer, sensor_id, *, now=None):
    if streamer is None or not sensor_id:
        return {}
    track = streamer.streamer
    fresh = bool(track and track.has_frames())
    pc = getattr(streamer, "pc", None)
    connection = getattr(pc, "connectionState", "closed") if pc else "closed"
    ice = getattr(pc, "iceConnectionState", "new") if pc else "new"
    return {sensor_id: {
        "camera_id": sensor_id, "connection_state": connection, "ice_connection_state": ice,
        "is_healthy": fresh, "is_stale": not fresh,
        "frames_captured": getattr(track, "captured_frame_count", 0),
        "frames_sent": getattr(track, "frame_count", 0),
        "stream_config": streamer._build_stream_config(),
    }}
