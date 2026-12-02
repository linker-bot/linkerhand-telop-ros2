import array
from pathlib import Path
import struct
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState

from linkerhand_retarget.motion.linkerforce import retarget


def test_g20_calibration_to_ros_control_topic(monkeypatch, tmp_path):
    from linkerhand import linkerforce
    from linkerhand.config import HandConfig
    from linkerhand.constants import HandType, RobotName
    from linkerhand.handcore import HandCore

    package = Path(retarget.__file__).resolve().parents[2]
    config = HandConfig(str(package / "assets/robots/hands"), str(package))
    config.baseconfig["system"].update(robotname_r="g20", robotname_l="g20")
    core = HandCore(config)
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    context = Context()
    rclpy.init(context=context)
    topic = "/g20_publish_test/cb_right_hand_control_cmd"
    producer = rclpy.create_node(
        "g20_publish_fixture", context=context,
        cli_args=[
            "--ros-args",
            "-r", f"/cb_right_hand_control_cmd:={topic}",
            "-r", "/cb_left_hand_control_cmd:=/g20_publish_test/cb_left_hand_control_cmd",
            "-r", "/cb_right_hand_control_angle_cmd:=/g20_publish_test/cb_right_hand_control_angle_cmd",
            "-r", "/cb_left_hand_control_angle_cmd:=/g20_publish_test/cb_left_hand_control_angle_cmd",
        ],
    )
    consumer = rclpy.create_node("g20_receive_fixture", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(consumer)
    observed = []
    consumer.create_subscription(JointState, topic, observed.append, 10)
    try:
        run = retarget.Retarget(
            producer, RobotName.g20, RobotName.g20, core, False, False,
            calibration=True, isgetdebug=False, baseconfig={"calibration": {"show_fist": False}},
            control_sides=("right",),
        )
        assert run.publisher_l is None
        reader = linkerforce.ForceSerialReader(HandType.right)
        reader.handtype = "Right"
        reader.version = "2.1.0"
        run.force_reader_right = reader
        run.force_reader_left = None
        run._apply_reader_product_config(run.righthand, reader)
        clock = SimpleNamespace(now=1.0)

        def emit(angle):
            payload = struct.pack("<21f", *([angle] * 21))
            packet = linkerforce.FrameHandler.pack_data(
                linkerforce.CommandCode.POSITION_QUERY.value, payload
            )
            reader._on_data_received(array.array("B", packet))

        def advance(seconds):
            clock.now += seconds
            emit(20.0 if run._current_calibration_pose == "original" else 120.0)

        monkeypatch.setattr(linkerforce, "time", SimpleNamespace(monotonic=lambda: clock.now))
        monkeypatch.setattr(retarget, "time", SimpleNamespace(
            monotonic=lambda: clock.now, sleep=advance, time=time.time,
        ))
        monkeypatch.setattr(retarget, "TMP_FILE_PATH", tmp_path / "calibration.json")
        emit(120.0)
        assert run.run_calibration()
        assert run._calibration_file().parent == tmp_path
        assert run._calibration_file().exists()

        deadline = time.monotonic() + 3.0
        while not producer.count_subscribers(topic) and time.monotonic() < deadline:
            time.sleep(0.02)
        assert producer.count_subscribers(topic) == 1

        def publish_and_read(angle):
            observed.clear()
            emit(angle)
            run.process_callback()
            executor.spin_once(timeout_sec=1)
            assert len(observed) == 1
            assert len(observed[0].position) == 20
            return observed[0].position[6]

        assert publish_and_read(20.0) != publish_and_read(120.0)

        observed.clear()
        reader._reset_position_snapshot()
        emit(120.0)
        run.process_callback()
        executor.spin_once(timeout_sec=0.2)
        assert not observed

        assert run._load_from_tmp()
        run.righthand.set_product_version("LFFG2-01V01", "3.2.1")
        assert run._load_from_tmp() is False
    finally:
        executor.shutdown()
        consumer.destroy_node()
        producer.destroy_node()
        context.try_shutdown()
