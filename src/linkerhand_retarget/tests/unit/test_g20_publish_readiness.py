from types import SimpleNamespace

import pytest

from .test_linkerforce_calibration import FakeLogger, install_ros_stubs


@pytest.mark.parametrize("side", ["left", "right"])
def test_g20_refuses_six_axis_fallback_for_live_output(monkeypatch, side):
    install_ros_stubs(monkeypatch)
    from linkerhand_retarget.motion.linkerforce.hand import linkerforce_g20

    convert = lambda qpos: [128] * 20
    core = SimpleNamespace(trans_to_motor_left=convert, trans_to_motor_right=convert)
    hand = (linkerforce_g20.LeftHand if side == "left" else linkerforce_g20.RightHand)(core)

    assert hand.joint_update([0.5] * 21, require_full_mapping=True) is False
    assert hand.g_jointpositions == [255] * 20


def test_g20_failure_does_not_suppress_other_side(monkeypatch):
    install_ros_stubs(monkeypatch)
    from linkerhand_retarget.motion.linkerforce import retarget
    from linkerhand_retarget.motion.linkerforce.hand.linkerforce_g20 import LeftHand

    logger = FakeLogger()
    out = []
    runtime = retarget.Retarget.__new__(retarget.Retarget)
    runtime.node = SimpleNamespace(
        get_logger=lambda: logger,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
    )
    runtime.runing = True
    runtime.pubprintcount = 0
    runtime.force_glove_pose = None
    runtime.force_reader_left = SimpleNamespace(handtype="Left", poslist=[0.5] * 21)
    runtime.force_reader_right = SimpleNamespace(handtype="Right", poslist=[0.5] * 21)
    runtime.lefthand = LeftHand(SimpleNamespace(trans_to_motor_left=lambda _: [128] * 20))
    runtime.lefthandtype = retarget.RobotName.g20
    runtime.righthand = SimpleNamespace(
        joint_update=lambda _: None, speed_update=lambda: None, g_jointpositions=[123],
    )
    runtime.publisher_l = SimpleNamespace(publish=lambda msg: out.append(("left", msg.position)))
    runtime.publisher_r = SimpleNamespace(publish=lambda msg: out.append(("right", msg.position)))
    runtime.lefthandpubprint = runtime.righthandpubprint = runtime.isdebugpub = False
    runtime._apply_motor_output_runtime_limits = lambda _, output: output
    runtime._capture_o6_right_pinky_raw_jump = lambda *_, **__: None
    runtime._trace_o6_right_publish_frame_rate = lambda _: None
    runtime._trace_endpoint_motor_jump = lambda *_: None
    monkeypatch.setattr(retarget, "JointState", lambda: SimpleNamespace(header=SimpleNamespace()))

    runtime.process_callback()
    runtime.process_callback()

    assert out == [("right", [123.0]), ("right", [123.0])]
    assert len(logger.warnings) == 1
    assert "G20" in logger.warnings[0]


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("product, firmware", [(None, "2.1.0"), ("LFFG2-01V01", "3.2.1")])
def test_g20_complete_mapping_drives_index_splay_motor(monkeypatch, side, product, firmware):
    install_ros_stubs(monkeypatch)
    from pathlib import Path
    from linkerhand_retarget.linkerhand.config import HandConfig
    from linkerhand_retarget.linkerhand.handcore import HandCore
    from linkerhand_retarget.motion.linkerforce.hand import linkerforce_g20

    package = Path(linkerforce_g20.__file__).resolve().parents[3]
    config = HandConfig(str(package / "assets/robots/hands"), str(package))
    config.baseconfig["system"].update(robotname_l="g20", robotname_r="g20")
    core = HandCore(config)
    hand_class = linkerforce_g20.LeftHand if side == "left" else linkerforce_g20.RightHand
    hand = hand_class(core)
    hand.set_product_version(product, firmware)
    hand.calibrationoriginal = [0.0] * 21
    hand.calibrationopose = [1.0] * 21
    hand.calibrationfistpose = [2.0] * 21
    assert hand.initialize_mapper()

    assert hand.joint_update([0.0] * 21, require_full_mapping=True)
    first = list(hand.g_jointpositions)
    for _ in range(12):
        assert hand.joint_update([1.0] * 21, require_full_mapping=True)
    assert len(hand.g_jointpositions) == 20
    # Motor 6 uses qpos[0], which is never assigned in the six-axis fallback.
    assert first[6] != hand.g_jointpositions[6]

    monkeypatch.setattr(hand.multi_state_mapper, "map_glove_to_robot", lambda _: None)
    assert hand.joint_update([1.0] * 21, require_full_mapping=True) is False
    hand.set_product_version(product, firmware)
    assert hand.joint_update([1.0] * 21, require_full_mapping=True) is False
