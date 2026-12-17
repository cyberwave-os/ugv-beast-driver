"""Isolate integration tests from developer credentials."""
import os
import pytest


@pytest.fixture(autouse=True)
def isolated_sdk_environment(monkeypatch):
    for name in list(os.environ):
        if name.startswith(("CYBERWAVE_", "ZENOH_")):
            monkeypatch.delenv(name, raising=False)
