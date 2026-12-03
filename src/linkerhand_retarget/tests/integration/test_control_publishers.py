import select
import subprocess
import sys
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.context import Context
from sensor_msgs.msg import JointState

from linkerhand_retarget.handretarget import check_control_publishers, control_publish_topics
from linkerhand_retarget.local_instance import claim_local_instance, ros_domain_id


def test_startup_detects_different_node_on_same_resolved_control_topic(monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    context = Context()
    rclpy.init(context=context)
    topic = "/teleop_conflict_fixture/right"
    old = rclpy.create_node("old_controller", namespace="/fixture", context=context)
    candidate = rclpy.create_node(
        "new_controller", context=context,
        cli_args=["--ros-args", "-r", f"/cb_right_hand_control_cmd:={topic}"],
    )
    try:
        old.create_publisher(JointState, topic, 10)
        candidate.control_sides = ("right",)
        topics = control_publish_topics(candidate)
        assert topics == (topic,)
        with pytest.raises(RuntimeError) as error:
            check_control_publishers(candidate, topics)
        assert f"{topic} 已有发布端 /fixture/old_controller" in str(error.value)
        assert "GID" in str(error.value)
        assert f"ros2 topic info --no-daemon -v {topic}" in str(error.value)

        check_control_publishers(candidate, ("/teleop_conflict_fixture/other_right",))
    finally:
        candidate.destroy_node()
        old.destroy_node()
        context.try_shutdown()



def test_local_takeover_leaves_one_live_publisher(monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    topic = "/teleop_conflict_fixture/takeover"
    old = subprocess.Popen(
        [sys.executable, "-u", "-c", """
import signal
import sys
import time
import rclpy
from sensor_msgs.msg import JointState
from linkerhand_retarget.handretarget import terminate_for_replacement
from linkerhand_retarget.local_instance import claim_local_instance

with claim_local_instance((sys.argv[1],)):
    rclpy.init()
    signal.signal(signal.SIGTERM, terminate_for_replacement)
    node = rclpy.create_node("old_local_controller")
    node.create_publisher(JointState, sys.argv[1], 10)
    print("ready", flush=True)
    try:
        while rclpy.ok():
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
""", topic],
        stdout=subprocess.PIPE, text=True,
    )
    context = Context()
    rclpy.init(context=context)
    candidate = rclpy.create_node("new_local_controller", context=context)
    try:
        assert select.select([old.stdout], [], [], 5)[0]
        assert old.stdout.readline().strip() == "ready"
        deadline = time.monotonic() + 3.0
        while not candidate.count_publishers(topic) and time.monotonic() < deadline:
            time.sleep(0.02)
        assert candidate.count_publishers(topic) == 1

        with claim_local_instance((topic,), domain=ros_domain_id(context)):
            assert old.wait(timeout=1) == 0
            check_control_publishers(candidate, (topic,))
            candidate.create_publisher(JointState, topic, 10)
            assert candidate.count_publishers(topic) == 1
    finally:
        if old.poll() is None:
            old.terminate()
            old.wait(timeout=5)
        old.stdout.close()
        candidate.destroy_node()
        context.try_shutdown()
