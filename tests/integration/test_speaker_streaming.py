import asyncio
from pathlib import Path
import runpy

from test_sdk_mqtt import TOKEN, broker  # noqa: F401


def test_sdk_speaker_flow_over_authenticated_tcp_and_tls(broker):  # noqa: F811
    probe = runpy.run_path(str(Path(__file__).parents[1] / "e2e" / "speaker_sdk_probe.py"))
    _, port, ca = broker
    checks = asyncio.run(probe["run"]("127.0.0.1", port, ca=ca, api_key=TOKEN))
    assert all(checks.values())
