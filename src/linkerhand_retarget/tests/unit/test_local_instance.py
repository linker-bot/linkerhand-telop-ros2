import os
import select
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

from linkerhand_retarget.local_instance import claim_local_instance


@pytest.mark.parametrize("legacy_python", [False, True])
def test_replacement_waits_for_previous_process_to_exit(monkeypatch, tmp_path, legacy_python):
    if legacy_python:
        monkeypatch.delattr(os, "pidfd_open", raising=False)
        monkeypatch.delattr(signal, "pidfd_send_signal", raising=False)
    monkeypatch.setenv("ROS_DOMAIN_ID", str(os.getpid()))
    package_root = Path(__file__).resolve().parents[2]
    stopped = tmp_path / "stopped"
    old = subprocess.Popen(
        [sys.executable, "-u", "-c", """
import signal
import sys
from pathlib import Path
from linkerhand_retarget.local_instance import claim_local_instance

def stop(_signal, _frame):
    Path(sys.argv[1]).touch()
    sys.exit(0)

signal.signal(signal.SIGTERM, stop)
with claim_local_instance(("/test/right",)):
    print("ready", flush=True)
    signal.pause()
""", str(stopped)],
        cwd=package_root,
        stdout=subprocess.PIPE,
        text=True,
    )
    try:
        assert select.select([old.stdout], [], [], 5)[0]
        assert old.stdout.readline().strip() == "ready"
        with claim_local_instance(("/test/right",)):
            assert old.wait(timeout=1) == 0
            assert stopped.is_file()
        with claim_local_instance(("/test/right",)):
            assert old.poll() == 0
    finally:
        if old.poll() is None:
            old.send_signal(signal.SIGKILL)
            old.wait(timeout=5)
        old.stdout.close()


def test_disjoint_control_topics_can_be_claimed_together(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(os.getpid()))
    with claim_local_instance(("/robot_a/right",)):
        with claim_local_instance(("/robot_b/right",)):
            pass


def test_concurrent_startups_leave_one_owner_for_overlapping_topics(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(os.getpid()))
    package_root = Path(__file__).resolve().parents[2]
    code = """
import signal
import sys
from linkerhand_retarget.local_instance import claim_local_instance

sys.stdin.readline()
with claim_local_instance(sys.argv[1:]):
    print("ready", flush=True)
    signal.pause()
"""
    children = []
    try:
        for topics in (("/test/left", "/test/right"), ("/test/right", "/test/left")):
            children.append(subprocess.Popen(
                [sys.executable, "-u", "-c", code, *topics],
                cwd=package_root, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            ))
        for child in children:
            child.stdin.write("start\n")
            child.stdin.flush()
        ready = [child.stdout for child in children]
        for stream in ready:
            assert select.select([stream], [], [], 5)[0]
            # Each starter either claimed ownership briefly, or lost and closed its pipe.
            stream.readline()
        assert select.select([child.stdout for child in children], [], [], 5)[0]
        # Wait for the losing process to be reaped, even if it had printed ready.
        deadline = time.monotonic() + 5
        while all(child.poll() is None for child in children) and time.monotonic() < deadline:
            time.sleep(0.02)
        assert sum(child.poll() is None for child in children) == 1
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=5)
            child.stdin.close()
            child.stdout.close()
