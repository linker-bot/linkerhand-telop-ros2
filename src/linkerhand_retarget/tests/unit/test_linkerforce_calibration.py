import sys
import types
import json
import math
import pytest
from types import SimpleNamespace


def install_ros_stubs(monkeypatch):
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda args=None: None
    rclpy.shutdown = lambda: None
    rclpy.spin = lambda node, executor: None
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = type("Node", (), {})
    rclpy_executors = types.ModuleType("rclpy.executors")
    rclpy_executors.MultiThreadedExecutor = type("MultiThreadedExecutor", (), {})
    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.JointState = type("JointState", (), {})
    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msgs_msg.PoseArray = type("PoseArray", (), {})
    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    for name in (
        "String",
        "Int32MultiArray",
        "Header",
        "Float32MultiArray",
        "MultiArrayLayout",
        "MultiArrayDimension",
    ):
        setattr(std_msgs_msg, name, type(name, (), {}))
    rcl_interfaces = types.ModuleType("rcl_interfaces")
    rcl_interfaces_msg = types.ModuleType("rcl_interfaces.msg")
    rcl_interfaces_msg.ParameterDescriptor = type("ParameterDescriptor", (), {})
    ament_index_python = types.ModuleType("ament_index_python")
    ament_index_python_packages = types.ModuleType("ament_index_python.packages")
    ament_index_python_packages.get_package_share_directory = lambda _name: "/tmp"

    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.node", rclpy_node)
    monkeypatch.setitem(sys.modules, "rclpy.executors", rclpy_executors)
    monkeypatch.setitem(sys.modules, "sensor_msgs", sensor_msgs)
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", sensor_msgs_msg)
    monkeypatch.setitem(sys.modules, "geometry_msgs", geometry_msgs)
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", geometry_msgs_msg)
    monkeypatch.setitem(sys.modules, "std_msgs", std_msgs)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", std_msgs_msg)
    monkeypatch.setitem(sys.modules, "rcl_interfaces", rcl_interfaces)
    monkeypatch.setitem(sys.modules, "rcl_interfaces.msg", rcl_interfaces_msg)
    monkeypatch.setitem(sys.modules, "ament_index_python", ament_index_python)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", ament_index_python_packages)


class FakeProgressBar:
    def __init__(self, *_args, **_kwargs):
        self.n = 0
        self.last_print_n = 0

    def __enter__(self):
        return self

    def __exit__(self, _exc_type, _exc, _traceback):
        return False

    def set_description_str(self, _value):
        pass

    def refresh(self):
        pass


class FakeLogger:
    def __init__(self):
        self.infos = []
        self.warnings = []
        self.errors = []
        self.debugs = []

    def info(self, msg):
        self.infos.append(msg)

    def warn(self, msg):
        self.warnings.append(msg)

    def warning(self, msg):
        self.warnings.append(msg)

    def error(self, msg):
        self.errors.append(msg)

    def debug(self, _msg):
        self.debugs.append(_msg)


def make_hand():
    return SimpleNamespace(
        calibrationoriginal=None,
        calibrationopose=None,
        calibrationfistpose=None,
        initialized=False,
        initialize_mapper=lambda: None,
    )


def test_calibration_progress_collects_right_only_glove(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch, ('right',))
    assert runtime._calibration_with_progress(stability_window=1) is True
    assert runtime.calibration_data_left == []
    assert runtime.calibration_data_right[-1] == [1.0] * 21
    assert clock.now >= 5


def test_calibration_checklist_uses_effective_o6_weights(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_o6 import LeftHand
    from linkerhand_retarget.linkerhand.calibration_checklist import (
        get_calibration_joint_indices,
    )

    joints = get_calibration_joint_indices(LeftHand(None))

    assert joints == (1, 4, 6, 10, 14, 18)


def test_linkerforce_hand_loads_calibration_filter_config(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_o6 import LeftHand
    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_g20 import RightHand

    o6_hand = LeftHand(None)
    g20_hand = RightHand(None)

    assert o6_hand.calibration_filter_config["enabled"] is False
    assert o6_hand.calibration_filter_config["configured_tracked_joints"] == (
        0, 1, 2, 3, 4, 6, 7, 8, 10, 11, 12, 14, 15, 16, 18, 19, 20
    )
    assert o6_hand.calibration_filter_config["tracked_joints"] == tuple(range(21))
    assert g20_hand.calibration_filter_config["tracked_joints"] == tuple(range(21))


def test_calibration_checklist_uses_effective_g20_weights(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_g20 import RightHand
    from linkerhand_retarget.linkerhand.calibration_checklist import (
        get_calibration_joint_indices,
    )

    assert get_calibration_joint_indices(RightHand(None)) == (1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, 16, 17, 18, 20)


def test_calibration_checklist_keeps_filter_code_behind_enable_switch():
    from linkerhand_retarget.linkerhand.calibration_checklist import (
        get_calibration_joint_indices,
        normalize_calibration_filter_config,
    )

    disabled_config = {
        "enabled": False,
        "tracked_joints": (0, 1),
        "pose_tracked_joints": {"fist": (2, 3)},
    }
    enabled_config = {
        "enabled": True,
        "tracked_joints": (0, 1),
        "pose_tracked_joints": {"fist": (2, 3)},
    }

    normalized_enabled = normalize_calibration_filter_config(enabled_config)

    assert get_calibration_joint_indices(disabled_config) == tuple(range(21))
    assert get_calibration_joint_indices(disabled_config, pose="fist") == tuple(range(21))
    assert get_calibration_joint_indices(enabled_config) == tuple(range(21))
    assert get_calibration_joint_indices(enabled_config, pose="fist") == tuple(range(21))
    assert normalized_enabled["configured_enabled"] is True
    assert normalized_enabled["configured_tracked_joints"] == (0, 1)
    assert normalized_enabled["configured_pose_tracked_joints"]["fist"] == (2, 3)


def test_calibration_stability_metrics_ignores_joints_outside_checklist(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module

    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    samples = []
    for frame in range(4):
        row = [1.0] * 21
        row[5] = float(frame * 100)
        samples.append(row)

    variance, drift = retarget._calibration_stability_metrics(
        samples,
        tracked_joints=[0, 1, 2, 3],
    )

    assert variance == 0.0
    assert drift == 0.0


def test_calibration_checklist_is_visible_with_debug_provenance(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module
    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_o20 import LeftHand

    logger = FakeLogger()

    class FakeNode:
        def get_logger(self):
            return logger

    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = FakeNode()

    hand = LeftHand(None)
    from linkerhand.calibration_checklist import get_calibration_joint_indices
    retarget._log_calibration_checklist("left", hand, get_calibration_joint_indices(hand), pose_name="fist")

    assert not logger.infos
    assert "LinkerForce标定抖动检测清单" in logger.debugs[0]
    assert logger.debugs
    assert "来源" in logger.debugs[1]


def test_calibration_stability_metrics_detects_tracked_joint_noise(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module

    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    samples = []
    for frame in range(4):
        row = [1.0] * 21
        row[2] = float(frame * 100)
        samples.append(row)

    variance, drift = retarget._calibration_stability_metrics(
        samples,
        tracked_joints=[0, 1, 2, 3],
    )

    assert variance > 0.0
    assert drift > 0.0


def test_run_calibration_completes_with_right_only_glove_opose_then_open(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = None
    retarget.force_reader_right = SimpleNamespace(handtype="Right")
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.show_fist_calibration = False
    retarget.fist_extend_ratio = 0.5
    retarget.calibration_in_progress = False

    samples = iter(
        [
            [10.0, 20.0, 30.0],
            [12.0, 21.0, 33.0],
        ]
    )

    def fake_collect(_stability_window):
        retarget.calibration_data_left = []
        retarget.calibration_data_right = [next(samples)]

    monkeypatch.setattr(retarget, "_calibration_with_progress", fake_collect)
    monkeypatch.setattr(retarget, "_save_to_tmp", lambda: True)

    assert retarget.run_calibration() is True
    assert retarget.lefthand.calibrationoriginal is None
    assert retarget.lefthand.calibrationopose is None
    assert retarget.lefthand.calibrationfistpose is None
    assert retarget.righthand.calibrationopose == [10.0, 20.0, 30.0]
    assert retarget.righthand.calibrationoriginal == [12.0, 21.0, 33.0]
    assert retarget.righthand.calibrationfistpose == [9.0, 19.5, 28.5]


def test_run_calibration_places_fist_first_when_enabled(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = None
    retarget.force_reader_right = SimpleNamespace(handtype="Right")
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.show_fist_calibration = True
    retarget.fist_extend_ratio = 0.5
    retarget.calibration_in_progress = False

    samples = iter(
        [
            [30.0, 31.0, 32.0],
            [20.0, 21.0, 22.0],
            [10.0, 11.0, 12.0],
        ]
    )

    def fake_collect(_stability_window):
        retarget.calibration_data_left = []
        retarget.calibration_data_right = [next(samples)]

    monkeypatch.setattr(retarget, "_calibration_with_progress", fake_collect)
    monkeypatch.setattr(retarget, "_save_to_tmp", lambda: True)

    assert retarget.run_calibration() is True
    assert retarget.righthand.calibrationfistpose == [30.0, 31.0, 32.0]
    assert retarget.righthand.calibrationopose == [20.0, 21.0, 22.0]
    assert retarget.righthand.calibrationoriginal == [10.0, 11.0, 12.0]


def test_save_to_tmp_accepts_right_only_calibration_without_left_reader(monkeypatch, tmp_path):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module
    from linkerhand.constants import RobotName

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = None
    retarget.force_reader_right = SimpleNamespace(handtype="Right")
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.robot_name_r = RobotName.o20
    retarget.robot_name_l = RobotName.o20
    retarget.righthand.calibrationoriginal = [0.0, 0.0, 0.0, 0.0]
    retarget.righthand.calibrationopose = [1.0, 1.0, 1.0, 1.0]
    retarget.righthand.calibrationfistpose = [2.0, 2.0, 2.0, 2.0]

    tmp_file = tmp_path / "jointangle_data.tmp"
    monkeypatch.setattr(retarget_module, "TMP_FILE_PATH", tmp_file)

    assert retarget._save_to_tmp() is True

    data = json.loads(tmp_file.read_text())
    assert data["jointangleoriginal_r"] == [0.0, 0.0, 0.0, 0.0]
    assert data["jointangleopose_r"] == [1.0, 1.0, 1.0, 1.0]
    assert data["jointanglefist_r"] == [2.0, 2.0, 2.0, 2.0]
    assert data["jointangleoriginal_l"] is None
    assert data["jointangleopose_l"] is None
    assert data["jointanglefist_l"] is None


def test_save_to_tmp_uses_hand_types_when_robot_name_attrs_missing(monkeypatch, tmp_path):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module
    from linkerhand.constants import RobotName

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = SimpleNamespace(handtype="Left")
    retarget.force_reader_right = SimpleNamespace(handtype="Right")
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.lefthandtype = RobotName.o20
    retarget.righthandtype = RobotName.o30
    retarget.lefthand.calibrationoriginal = [1.0, 2.0]
    retarget.lefthand.calibrationopose = [3.0, 4.0]
    retarget.lefthand.calibrationfistpose = [5.0, 6.0]
    retarget.righthand.calibrationoriginal = [7.0, 8.0]
    retarget.righthand.calibrationopose = [9.0, 10.0]
    retarget.righthand.calibrationfistpose = [11.0, 12.0]

    tmp_file = tmp_path / "jointangle_data.tmp"
    monkeypatch.setattr(retarget_module, "TMP_FILE_PATH", tmp_file)

    assert retarget._save_to_tmp() is True

    data = json.loads(tmp_file.read_text())
    assert data["robotname_r"] == "o30"
    assert data["robotname_l"] == "o20"


def test_load_from_tmp_rejects_mismatched_robot_models(monkeypatch, tmp_path):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module
    from linkerhand.constants import RobotName

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = None
    retarget.force_reader_right = None
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.robot_name_r = RobotName.o30
    retarget.robot_name_l = RobotName.o30

    tmp_file = tmp_path / "jointangle_data.tmp"
    monkeypatch.setattr(retarget_module, "TMP_FILE_PATH", tmp_file)
    tmp_file.write_text(
        json.dumps(
            {
                "timestamp": "2026-06-24T17:51:31.146022",
                "robotname_r": "o20",
                "robotname_l": "o20",
                "jointangleoriginal_r": [1.0, 2.0, 3.0],
                "jointangleopose_r": [4.0, 5.0, 6.0],
                "jointanglefist_r": [7.0, 8.0, 9.0],
                "jointangleoriginal_l": [1.0, 2.0, 3.0],
                "jointangleopose_l": [4.0, 5.0, 6.0],
                "jointanglefist_l": [7.0, 8.0, 9.0],
            },
            indent=2,
        )
    )

    assert retarget._load_from_tmp() is False
    assert retarget.righthand.calibrationoriginal is None
    assert retarget.lefthand.calibrationoriginal is None


def test_load_from_tmp_uses_hand_types_when_robot_name_attrs_missing(monkeypatch, tmp_path):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module
    from linkerhand.constants import RobotName

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = None
    retarget.force_reader_right = None
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.lefthandtype = RobotName.o20
    retarget.righthandtype = RobotName.o30

    tmp_file = tmp_path / "jointangle_data.tmp"
    monkeypatch.setattr(retarget_module, "TMP_FILE_PATH", tmp_file)
    tmp_file.write_text(
        json.dumps(
            {
                "timestamp": "2026-06-24T17:51:31.146022",
                "robotname_r": "o30",
                "robotname_l": "o20",
                "jointangleoriginal_r": [1.0, 2.0, 3.0],
                "jointangleopose_r": [4.0, 5.0, 6.0],
                "jointanglefist_r": [7.0, 8.0, 9.0],
                "jointangleoriginal_l": [1.0, 2.0, 3.0],
                "jointangleopose_l": [4.0, 5.0, 6.0],
                "jointanglefist_l": [7.0, 8.0, 9.0],
            },
            indent=2,
        )
    )

    assert retarget._load_from_tmp() is True
    assert retarget.righthand.calibrationoriginal == [1.0, 2.0, 3.0]
    assert retarget.lefthand.calibrationoriginal == [1.0, 2.0, 3.0]
    assert retarget.righthand.calibrationfistpose == [7.0, 8.0, 9.0]
    assert retarget.lefthand.calibrationopose == [4.0, 5.0, 6.0]


def test_save_to_tmp_persists_robot_models(monkeypatch, tmp_path):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget.motion.linkerforce import retarget as retarget_module
    from linkerhand.constants import RobotName

    logger = FakeLogger()
    retarget = retarget_module.Retarget.__new__(retarget_module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: logger)
    retarget.force_reader_left = SimpleNamespace(handtype="Left")
    retarget.force_reader_right = SimpleNamespace(handtype="Right")
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.lefthand.calibrationoriginal = [1.0, 2.0]
    retarget.lefthand.calibrationopose = [3.0, 4.0]
    retarget.lefthand.calibrationfistpose = [5.0, 6.0]
    retarget.righthand.calibrationoriginal = [7.0, 8.0]
    retarget.righthand.calibrationopose = [9.0, 10.0]
    retarget.righthand.calibrationfistpose = [11.0, 12.0]
    retarget.robot_name_l = RobotName.o20
    retarget.robot_name_r = RobotName.o30

    tmp_file = tmp_path / "jointangle_data.tmp"
    monkeypatch.setattr(retarget_module, "TMP_FILE_PATH", tmp_file)

    assert retarget._save_to_tmp() is True

    data = json.loads(tmp_file.read_text())
    assert data["robotname_r"] == "o30"
    assert data["robotname_l"] == "o20"


def test_process_stops_without_entering_spin_when_calibration_fails(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget import handretarget as handretarget_module

    events = {"process_called": 0, "mujoco_called": 0, "spin_called": 0}

    class FakeRetarget:
        def __init__(self, *_args, **_kwargs):
            pass

        def process(self):
            events["process_called"] += 1
            return False

    class FakeNode:
        def __init__(self):
            self.retarget = FakeRetarget()
            self.mujoco_displays = []

        def get_logger(self):
            return FakeLogger()

        def retargetrun(self):
            result = self.retarget.process()
            if result:
                self._started = True
                self._start_mujoco_display_if_enabled()
            return result

        def _start_mujoco_display_if_enabled(self):
            events["mujoco_called"] += 1

        def destroy_node(self):
            pass

    monkeypatch.setattr(handretarget_module, "HandRetargetNode", FakeNode)
    monkeypatch.setattr(
        handretarget_module,
        "MultiThreadedExecutor",
        type("FakeExecutor", (), {}),
    )
    monkeypatch.setattr(handretarget_module.rclpy, "init", lambda args=None: None)
    monkeypatch.setattr(handretarget_module.rclpy, "shutdown", lambda: None)
    monkeypatch.setattr(handretarget_module.rclpy, "spin", lambda node, executor: events.__setitem__("spin_called", events["spin_called"] + 1))
    monkeypatch.setattr(handretarget_module.signal, "signal", lambda *_args, **_kwargs: None)

    from contextlib import nullcontext
    monkeypatch.setattr(handretarget_module, "claim_local_instance", lambda _: nullcontext())
    monkeypatch.setattr(handretarget_module, "control_publish_topics", lambda _: ())
    monkeypatch.setattr(handretarget_module, "check_control_publishers", lambda *_: None)

    handretarget_module.main()

    assert events["process_called"] == 1
    assert events["mujoco_called"] == 0
    assert events["spin_called"] == 0


def test_handretarget_node_logs_sdk_version_on_start(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget import handretarget as handretarget_module

    logger = FakeLogger()
    calls = {"node_init": 0}

    def fake_node_init(self, name):
        calls["node_init"] += 1
        self._logger = logger

    monkeypatch.setattr(handretarget_module.Node, "__init__", fake_node_init)
    monkeypatch.setattr(handretarget_module.HandRetargetNode, "get_logger", lambda self: self._logger, raising=False)
    monkeypatch.setattr(handretarget_module, "get_version", lambda: "9.8.7")
    monkeypatch.setattr(handretarget_module, "HandConfig", lambda *_args, **_kwargs: (_ for _ in ()).throw(RuntimeError("stop after version log")))

    try:
        handretarget_module.HandRetargetNode()
    except RuntimeError as exc:
        assert str(exc) == "stop after version log"

    assert calls["node_init"] == 1
    assert "LinkerHand Retarget SDK 版本: 9.8.7" in logger.infos


def test_real_retargetrun_returns_false_and_skips_mujoco_when_process_fails(monkeypatch):
    install_ros_stubs(monkeypatch)

    from linkerhand_retarget import handretarget as handretarget_module
    from linkerhand.constants import MotionSource, RobotName

    events = {"mujoco_called": 0, "process_called": 0}

    class FakeRetarget:
        def __init__(self, *_args, **_kwargs):
            pass

        def process(self):
            events["process_called"] += 1
            return False

    node = handretarget_module.HandRetargetNode.__new__(
        handretarget_module.HandRetargetNode
    )
    node.motion_type = MotionSource.linkerforce
    node.control_sides = ("left", "right")
    node.robot_name_r = RobotName.o20
    node.robot_name_l = RobotName.o20
    node.handcore = object()
    node.lefthandprint = False
    node.righthandprint = False
    node.calibration = "auto_calibrate"
    node.baseconfig = {}
    node.cmd_ports = []
    node.cmd_baudrate = None
    node.cmd_auto_scan = False
    node.retarget = None
    node.get_logger = lambda: FakeLogger()
    node._start_mujoco_display_if_enabled = (
        lambda: events.__setitem__("mujoco_called", events["mujoco_called"] + 1)
    )

    monkeypatch.setattr(
        "linkerhand_retarget.motion.linkerforce.retarget.Retarget",
        FakeRetarget,
    )

    assert node.retargetrun() is False
    assert events["process_called"] == 1
    assert events["mujoco_called"] == 0


@pytest.mark.parametrize("show_fist", [False, True])
@pytest.mark.parametrize("versions", [
    ("3.1.3", "3.2.1"),
    ("3.9.9", "3.1.2"),
    ("3.1.2", "3.9.9"),
    ("3.9.10", "4.0.0"),
    (None, "unknown"),
])
def test_fixed_side_splay_calibration_is_versioned_and_saved(
    monkeypatch, tmp_path, show_fist, versions
):
    install_ros_stubs(monkeypatch)
    from linkerhand_retarget.motion.linkerforce import retarget as module
    from linkerhand.constants import RobotName

    retarget = module.Retarget.__new__(module.Retarget)
    retarget.node = SimpleNamespace(get_logger=lambda: FakeLogger())
    retarget.force_reader_left = SimpleNamespace(handtype="Left", version=versions[0])
    retarget.force_reader_right = SimpleNamespace(handtype="Right", version=versions[1])
    retarget.lefthand = make_hand()
    retarget.righthand = make_hand()
    retarget.robot_name_l = retarget.robot_name_r = RobotName.o30
    retarget.show_fist_calibration = show_fist
    retarget.fist_extend_ratio = 0.5
    samples = iter(([4.0] * 21, [2.0] * 21, [1.0] * 21) if show_fist
                   else ([2.0] * 21, [1.0] * 21))

    def collect(_window):
        sample = next(samples)
        retarget.calibration_data_left = [sample.copy()]
        retarget.calibration_data_right = [sample.copy()]

    monkeypatch.setattr(retarget, "_calibration_with_progress", collect)
    cache = tmp_path / "calibration.json"
    monkeypatch.setattr(module, "TMP_FILE_PATH", cache)
    assert retarget.run_calibration() is True
    saved = json.loads(cache.read_text())

    for side, version, direction in zip(("l", "r"), versions, (-1, 1)):
        fixed = version in ("3.1.3", "3.2.1", "3.9.9")
        hand = retarget.lefthand if side == "l" else retarget.righthand
        for pose, attr, sampled in (
            ("original", "calibrationoriginal", 1.0),
            ("opose", "calibrationopose", 2.0),
            ("fist", "calibrationfistpose", 4.0 if show_fist else 2.5),
        ):
            expected = [sampled] * 21
            if fixed:
                for index, offset in ((5, 10), (9, 0), (13, -10), (17, -10)):
                    expected[index] = 3.14 + (direction * math.radians(offset) if pose == "original" else 0)
            assert getattr(hand, attr) == pytest.approx(expected)
            assert saved[f"jointangle{pose}_{side}"] == pytest.approx(expected)


class CalibrationClock:
    def __init__(self):
        self.now = 0.0

    def sleep(self, seconds):
        self.now += seconds
        assert self.now < 35, 'Calibration never completed or rejected stale data'


class CalibrationReader:
    def __init__(self, side, clock, noise_until=0, unused_noise=False, stop_at=None, hz=30):
        self.handtype = side.title()
        self.clock = clock
        self.noise_until = noise_until
        self.unused_noise = unused_noise
        self.stop_at = stop_at
        self.hz = hz
        self.version = '3.2.1'
        self.product_version = 'LFFG2-V01'
        self.on_read = None
        self.session = 0

    def get_position_snapshot(self):
        if self.on_read:
            self.on_read()
        t = self.clock.now if self.stop_at is None else min(self.clock.now, self.stop_at)
        frame = int((t + 1e-8) * self.hz)
        positions = [1.0] * 21
        noisy = self.clock.now < self.noise_until if not callable(self.noise_until) else self.noise_until(self.clock.now)
        if noisy:
            positions[0] += 0.6 if frame % 2 else -0.6
        if self.unused_noise:
            positions[20] += 0.8 if frame % 2 else -0.8
        return self.session, frame + 1, frame / self.hz, positions


def calibration_runtime(monkeypatch, sides=('left', 'right')):
    install_ros_stubs(monkeypatch)
    from linkerhand_retarget.motion.linkerforce import retarget as module
    clock = CalibrationClock()
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock.now)
    monkeypatch.setattr(module.time, 'sleep', clock.sleep)
    monkeypatch.setattr(module, 'tqdm', FakeProgressBar)
    runtime = module.Retarget.__new__(module.Retarget)
    runtime.node = SimpleNamespace(get_logger=lambda: FakeLogger())
    for side in ('left', 'right'):
        hand = make_hand()
        hand.multi_state_mapper = SimpleNamespace(
            finger_configs={'finger': {'joints': [0, 20], 'weights': [1, 0]}},
            mapping_order=['finger'], dynamic_weight_configs={})
        setattr(runtime, side + 'hand', hand)
        setattr(runtime, 'force_reader_' + side, CalibrationReader(side, clock) if side in sides else None)
    return runtime, clock


def test_calibration_progress_moves_smoothly_with_whole_second_countdown(monkeypatch):
    runtime, _ = calibration_runtime(monkeypatch, sides=('left',))
    from linkerhand_retarget.motion.linkerforce import retarget as module

    updates = []

    class RecordingProgressBar(FakeProgressBar):
        def __init__(self, *, total, desc, bar_format):
            super().__init__()
            assert total == 5.0
            assert bar_format == "{desc} |{bar}|"
            assert desc == "标定：等待手套数据"

        def set_description_str(self, message):
            updates.append((self.n, message))

    monkeypatch.setattr(module, 'tqdm', RecordingProgressBar)

    assert runtime._calibration_with_progress(stability_window=10)
    assert updates[0] == (0.0, "标定：等待手套数据")
    elapsed = [value for value, message in updates if "剩余" in message]
    assert len(elapsed) >= 35
    assert all(0 < second - first <= 0.15 for first, second in zip(elapsed, elapsed[1:]))
    countdown = [message for _, message in updates if "剩余" in message]
    assert list(dict.fromkeys(countdown)) == [
        f"标定：保持姿势 · 剩余 {seconds} 秒" for seconds in range(5, 0, -1)
    ]
    assert updates[-1] == (5.0, "标定：完成")


def test_per_channel_noise_cannot_be_diluted_by_other_channels(monkeypatch):
    install_ros_stubs(monkeypatch)
    from linkerhand_retarget.motion.linkerforce.retarget import Retarget
    runtime = Retarget.__new__(Retarget)
    samples = [[0.0] * 21 for _ in range(4)]
    for i, sample in enumerate(samples):
        sample[0] = .4 if i % 2 else -.4
    variance, drift = runtime._calibration_stability_metrics(samples, list(range(21)))
    assert variance == pytest.approx(.16)
    assert drift == pytest.approx(.8)


@pytest.mark.parametrize('sides', [('left',), ('right',), ('left', 'right')])
def test_weighted_calibration_saves_all_channels_but_ignores_unused_noise(monkeypatch, sides):
    runtime, clock = calibration_runtime(monkeypatch, sides)
    for side in sides:
        getattr(runtime, 'force_reader_' + side).unused_noise = True
    assert runtime._calibration_with_progress(stability_window=2) is True
    assert 5 <= clock.now < 6
    for side in sides:
        samples = getattr(runtime, 'calibration_data_' + side)
        assert samples and all(len(frame) == 21 for frame in samples)
        assert {round(frame[20], 1) for frame in samples} == {.2, 1.8}


@pytest.mark.parametrize("degrees, expected_duration", [(4, 5), (6, 6)])
def test_calibration_drift_uses_five_degree_threshold(monkeypatch, degrees, expected_duration):
    runtime, clock = calibration_runtime(monkeypatch, sides=("left",))
    reader = runtime.force_reader_left
    snapshot = reader.get_position_snapshot

    def with_drift():
        session, sequence, timestamp, positions = snapshot()
        if clock.now < 1 and sequence % 2:
            positions[0] += math.radians(degrees)
        return session, sequence, timestamp, positions

    monkeypatch.setattr(reader, "get_position_snapshot", with_drift)
    assert runtime._calibration_with_progress(stability_window=2)
    assert expected_duration <= clock.now < expected_duration + 0.2


@pytest.mark.parametrize('side', ['left', 'right'])
def test_either_hand_noise_delays_shared_stability_timer(monkeypatch, side):
    runtime, clock = calibration_runtime(monkeypatch)
    getattr(runtime, 'force_reader_' + side).noise_until = 2
    assert runtime._calibration_with_progress(stability_window=2) is True
    assert 7 <= clock.now < 8


def test_separate_stable_intervals_cannot_be_combined(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch)
    runtime.force_reader_left.noise_until = lambda t: 3 <= t < 9
    runtime.force_reader_right.noise_until = 3
    assert runtime._calibration_with_progress(stability_window=2) is True
    assert 14 <= clock.now < 15


def test_midway_noise_resets_stable_samples_and_time(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch)
    runtime.force_reader_left.noise_until = lambda t: 2 <= t < 3
    assert runtime._calibration_with_progress(stability_window=2) is True
    assert 8 <= clock.now < 9
    assert all(sample[0] == 1.0 for sample in runtime.calibration_data_left)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_stale_positions_abort_both_sides_without_partial_results(monkeypatch, side):
    runtime, clock = calibration_runtime(monkeypatch)
    getattr(runtime, 'force_reader_' + side).stop_at = 2
    assert runtime._calibration_with_progress(stability_window=2) is False
    assert 2.5 <= clock.now < 3
    assert runtime.calibration_data_left == runtime.calibration_data_right == []


def test_slower_hand_only_adds_new_paired_samples(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch)
    runtime.force_reader_right.hz = 10
    assert runtime._calibration_with_progress(stability_window=2) is True
    assert 50 <= len(runtime.calibration_data_left) <= 53
    assert len(runtime.calibration_data_left) == len(runtime.calibration_data_right)


@pytest.mark.parametrize('change', ['disconnect', 'config'])
def test_disconnect_or_configuration_change_aborts_calibration(monkeypatch, change):
    runtime, clock = calibration_runtime(monkeypatch)
    def mutate():
        if clock.now >= 2:
            if change == 'disconnect':
                runtime.force_reader_right.handtype = None
            else:
                runtime.righthand.multi_state_mapper.finger_configs['finger']['weights'] = [0, 1]
    runtime.force_reader_right.on_read = mutate
    assert runtime._calibration_with_progress(stability_window=2) is False
    assert clock.now < 3
    assert runtime.calibration_data_left == runtime.calibration_data_right == []


def test_no_valid_position_frame_cannot_calibrate(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch, ('left',))
    runtime.force_reader_left.get_position_snapshot = lambda: (0, 0, None, [0.0] * 21)
    assert runtime._calibration_with_progress(stability_window=2) is False
    assert .5 <= clock.now < 1


@pytest.mark.parametrize('samples,indices', [([], [0]), ([[0.] * 21], []),
    ([[float('nan')] * 21], [0]), ([[0.] * 20], [0]), ([[0.] * 21], [21])])
def test_invalid_stability_inputs_are_not_reported_stable(monkeypatch, samples, indices):
    install_ros_stubs(monkeypatch)
    from linkerhand_retarget.motion.linkerforce.retarget import Retarget
    with pytest.raises(ValueError):
        Retarget.__new__(Retarget)._calibration_stability_metrics(samples, indices)


def test_frame_arriving_during_snapshot_read_is_not_future_data(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch, ('left',))
    reader = runtime.force_reader_left
    original = reader.get_position_snapshot
    def receive_during_read():
        clock.now += .001
        session, sequence, _, positions = original()
        return session, sequence, clock.now, positions
    reader.get_position_snapshot = receive_during_read
    assert runtime._calibration_with_progress(stability_window=2) is True


def test_serial_session_reset_is_rejected_even_when_sequence_has_caught_up(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch)
    def reconnect():
        if clock.now >= 2:
            runtime.force_reader_left.session = 1
    runtime.force_reader_left.on_read = reconnect
    assert runtime._calibration_with_progress(stability_window=2) is False
    assert clock.now < 3
    assert runtime.calibration_data_left == runtime.calibration_data_right == []


def test_equal_value_product_reapplication_aborts_current_interval(monkeypatch):
    runtime, clock = calibration_runtime(monkeypatch)
    def reapply():
        if clock.now >= 2:
            runtime.lefthand._product_config_generation = 1
    runtime.force_reader_left.on_read = reapply
    assert runtime._calibration_with_progress(stability_window=2) is False
    assert clock.now < 3


@pytest.mark.parametrize('change', ['session', 'config', 'new_side'])
def test_calibration_run_cannot_mix_poses_from_different_contexts(monkeypatch, change):
    runtime, clock = calibration_runtime(monkeypatch, ('left',))
    runtime.show_fist_calibration = False
    runtime.fist_extend_ratio = .5
    runtime.calibration_in_progress = False
    saved = []
    collected = []
    def collect(_window):
        collected.append(runtime._current_calibration_pose)
        runtime.calibration_data_left = [[1.0] * 21]
        runtime.calibration_data_right = []
        if change == 'session':
            runtime.force_reader_left.session += 1
        elif change == 'config':
            runtime.lefthand._product_config_generation = 1
        else:
            runtime.force_reader_right = CalibrationReader('right', clock)
        return True
    monkeypatch.setattr(runtime, '_calibration_with_progress', collect)
    monkeypatch.setattr(runtime, '_save_to_tmp', lambda: saved.append(True) or True)
    assert runtime.run_calibration() is False
    assert saved == []
    assert collected == ['opose']
    assert runtime.calibration_in_progress is False


def test_real_serial_frames_drive_mixed_l6_g20_calibration_without_hardware(monkeypatch):
    import array
    import struct
    from linkerhand.linkerforce import ForceSerialReader, FrameHandler, CommandCode
    from linkerhand.constants import HandType
    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_l6 import LeftHand
    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_g20 import RightHand
    runtime, clock = calibration_runtime(monkeypatch)
    runtime.lefthand, runtime.righthand = LeftHand(None), RightHand(None)
    runtime.lefthand.set_product_version('LFFG2-V01', '3.2.1')
    runtime.righthand.set_product_version(None, '2.1.0')
    for side in ('left', 'right'):
        reader = ForceSerialReader(HandType[side])
        reader.handtype = side.title()
        setattr(runtime, 'force_reader_' + side, reader)
    def emit():
        values = [90.0] * 21
        values[3] = 45.0 if int(clock.now * 30 + 1e-6) % 2 else 135.0
        frame = array.array('B', FrameHandler.pack_data(CommandCode.POSITION_QUERY.value,
                                                       struct.pack('<21f', *values)))
        runtime.force_reader_left._on_data_received(frame)
        runtime.force_reader_right._on_data_received(frame)
    def sleep(seconds):
        clock.sleep(seconds)
        emit()
    from linkerhand_retarget.motion.linkerforce import retarget as module
    monkeypatch.setattr(module.time, 'sleep', sleep)
    emit()
    assert runtime._calibration_with_progress(stability_window=2) is True
    assert clock.now >= 5
    assert len(runtime.calibration_data_left) == len(runtime.calibration_data_right)
    assert len(runtime.calibration_data_left[-1]) == 21
    assert max(row[3] for row in runtime.calibration_data_right) > min(row[3] for row in runtime.calibration_data_right)
