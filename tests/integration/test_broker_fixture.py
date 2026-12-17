import json
import os
import stat
import subprocess
from contextlib import nullcontext
from unittest.mock import Mock

import pytest

import broker_fixture
from broker_fixture import IMAGE, prepare_broker_config, wait_for_broker


@pytest.mark.parametrize("tls", [False, True], ids=["tcp", "tls"])
def test_broker_config_is_readable_by_nonroot_with_private_temp_defaults(tmp_path, tls):
    tmp_path.chmod(0o700)
    previous_umask = os.umask(0o077)
    try:
        prepare_broker_config(tmp_path, "test_user", "synthetic_password", tls=tls)
    finally:
        os.umask(previous_umask)

    assert stat.S_IMODE(tmp_path.stat().st_mode) == 0o755
    filenames = ["passwd", "mosquitto.conf"]
    if tls:
        filenames.extend(["cert.pem", "key.pem"])
    for filename in filenames:
        path = tmp_path / filename
        assert stat.S_IMODE(path.stat().st_mode) == 0o644
        assert path.stat().st_uid == os.getuid()
    assert (tmp_path / "passwd").read_text().startswith("test_user:")
    subprocess.run([
        "docker", "run", "--rm", "--user", "mosquitto", "--entrypoint", "sh",
        "-v", f"{tmp_path}:/mosquitto/config:ro", IMAGE, "-ec",
        'for file in "$@"; do test -r "/mosquitto/config/$file"; done',
        "check-readable", *filenames,
    ], check=True, capture_output=True)


def test_broker_exit_reports_logs_before_checking_port(monkeypatch):
    run = Mock(side_effect=[
        subprocess.CompletedProcess([], 0, json.dumps({"Status": "exited", "Running": False, "ExitCode": 13})),
        subprocess.CompletedProcess([], 0, "", "Unable to open pwfile"),
    ])
    connect = Mock()
    monkeypatch.setattr(broker_fixture.subprocess, "run", run)
    monkeypatch.setattr(broker_fixture.socket, "create_connection", connect)

    with pytest.raises(RuntimeError, match=r"exited before listening \(exit 13\)[\s\S]*Unable to open pwfile"):
        wait_for_broker("failed-broker", 1883)

    connect.assert_not_called()
    assert run.call_args.args[0] == ["docker", "logs", "failed-broker"]


def test_broker_readiness_waits_for_listener(monkeypatch):
    run = Mock(return_value=subprocess.CompletedProcess(
        [], 0, json.dumps({"Status": "running", "Running": True}),
    ))
    connect = Mock(side_effect=[ConnectionRefusedError(), nullcontext()])
    monkeypatch.setattr(broker_fixture.subprocess, "run", run)
    monkeypatch.setattr(broker_fixture.socket, "create_connection", connect)
    monkeypatch.setattr(broker_fixture.time, "sleep", lambda _: None)

    wait_for_broker("starting-broker", 1883)

    assert connect.call_count == 2
    assert run.call_count == 2


def test_broker_readiness_timeout_reports_logs(monkeypatch):
    run = Mock(return_value=subprocess.CompletedProcess([], 0, "broker startup log", ""))
    monkeypatch.setattr(broker_fixture.subprocess, "run", run)

    with pytest.raises(RuntimeError, match=r"did not listen[\s\S]*broker startup log"):
        wait_for_broker("stuck-broker", 1883, timeout=0)
