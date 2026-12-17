"""Run the kit's original repeat_auto tests from the repository checkout."""
import importlib.util
from pathlib import Path
import sys

import pytest

KIT = Path(__file__).resolve().parent
# The installer normally copies the tests into a complete controller directory.
# In the checkout only the shared helpers and ROS stubs come from V5.
sys.path.append(str(KIT.parent / 'C2_V5_gate30_lane_early_curve_v2'))


def load_local(filename):
    spec = importlib.util.spec_from_file_location('under_test', KIT / 'repeat_auto' / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(autouse=True)
def use_kit_router(monkeypatch):
    # test_relay.load resolves relative to test_relay.py, which is in V5.
    # Keep this override local to kit tests and leave the installed kit untouched.
    import test_handoff
    monkeypatch.setattr(test_handoff, 'load', load_local)
