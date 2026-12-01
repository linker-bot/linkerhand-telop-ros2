from linkerhand_retarget.motion.linkerforce.hand.simple_linear_mapper import (
    apply_linkerforce_product_config,
    load_linkerforce_config,
    resolve_linkerforce_finger_configs,
    resolve_linkerforce_motor_constraints,
    resolve_linkerforce_product,
)
from types import SimpleNamespace
import copy
import numpy as np
import pytest
from linkerhand.handcoreex import DynamicWeightMultiStateLinearMapper


def _flat_config():
    return {
        "thumb": {
            "joints": [0, 1],
            "weights": {
                "v1": [1, 0],
                "v2": [0, 1],
            },
            "reverse_motion": {
                "v1": False,
                "v2": True,
            },
            "extended_mapping": {
                "enabled": True,
                "scale_factor": 1.0,
            },
        }
    }


def test_lffg2_v01_selects_lffg2_v1():
    assert resolve_linkerforce_product("LFFG2-G20-V01", "3.1.3") == (
        "LFFG2",
        "v1",
    )


def test_lffg2_non_v01_selects_lffg2_v2():
    assert resolve_linkerforce_product("LFFG2-G20-V02", "3.1.3") == (
        "LFFG2",
        "v2",
    )


def test_non_lffg2_uses_firmware_major_version():
    assert resolve_linkerforce_product("LinkerForce-G20", "1.8.2") == (
        "LFFG1",
        "v1",
    )
    assert resolve_linkerforce_product("LinkerForce-G20", "2.12.10") == (
        "LFFG1",
        "v2",
    )
    assert resolve_linkerforce_product("LinkerForce-G20", "3.1.3") == (
        "LFFG1",
        "v1",
    )


def test_empty_product_type_falls_back_to_firmware_version():
    assert resolve_linkerforce_product("", "v1.4") == ("LFFG1", "v1")
    assert resolve_linkerforce_product(None, "v2.4") == ("LFFG1", "v2")
    assert resolve_linkerforce_product(None, "v3.1.3") == ("LFFG1", "v1")


def test_resolver_reduces_flat_version_fields_without_mutating_source():
    configs = _flat_config()

    resolved = resolve_linkerforce_finger_configs(configs, "LFFG2-G20-V01", "3.1.3")

    assert resolved["thumb"]["weights"] == [1, 0]
    assert resolved["thumb"]["reverse_motion"] is False
    assert resolved["thumb"]["extended_mapping"]["scale_factor"] == 1.0
    assert configs["thumb"]["weights"]["v1"] == [1, 0]


def test_motor_constraints_are_selected_by_side_and_copied():
    constraints = {
        "left": [{"min": 10}],
        "right": [{"min": 1}],
    }

    left = resolve_linkerforce_motor_constraints(
        constraints, "left", "LFFG2-G20-V01", "3.1.3"
    )
    right = resolve_linkerforce_motor_constraints(
        constraints, "right", "LinkerForce-G20", "2.12.10"
    )

    assert left == [{"min": 10}]
    assert right == [{"min": 1}]
    left[0]["min"] = 99
    assert constraints["left"][0]["min"] == 10


def test_loader_selects_flat_lffg_family_config_module():
    lffg1 = load_linkerforce_config("g20", None, "3.1.2")
    lffg2 = load_linkerforce_config("g20", "LFFG2-G20-V01", "3.1.3")

    assert lffg1.__name__.endswith("config.lffg1.g20_config")
    assert lffg2.__name__.endswith("config.lffg2.g20_config")
    assert set(lffg1.FINGER_CONFIGS["thumb_end_flexion"]["weights"]) == {"v1", "v2"}
    assert lffg1.FINGER_CONFIGS["thumb_end_flexion"]["extended_mapping"]["scale_factor"] == 0.8
    assert lffg2.FINGER_CONFIGS["thumb_end_flexion"]["extended_mapping"]["scale_factor"] == 0.8


@pytest.mark.parametrize("model_name", ("g20", "l10", "l20", "l30", "l6", "o20", "o30", "o6", "o7"))
def test_every_model_has_flat_configs_for_both_product_families(model_name):
    lffg1 = load_linkerforce_config(model_name, None, "3.1.2")
    lffg2 = load_linkerforce_config(model_name, f"LFFG2-{model_name}-V01", "3.1.3")

    for module, family in ((lffg1, "lffg1"), (lffg2, "lffg2")):
        assert module.__name__.endswith(f"config.{family}.{model_name}_config")
        assert module.FINGER_CONFIGS
        assert isinstance(module.MOTOR_CONSTRAINTS["left"], list)
        assert isinstance(module.MOTOR_CONSTRAINTS["right"], list)
        for config in module.FINGER_CONFIGS.values():
            assert "LFFG1" not in config.get("weights", {})
            assert "LFFG2" not in config.get("weights", {})
            reverse_motion = config.get("reverse_motion", {})
            if isinstance(reverse_motion, dict):
                assert "LFFG1" not in reverse_motion
                assert "LFFG2" not in reverse_motion


def test_apply_product_config_loads_selected_family_module():
    mapper = SimpleNamespace(finger_configs={})
    hand = SimpleNamespace(multi_state_mapper=mapper)

    apply_linkerforce_product_config(
        hand,
        "g20",
        "right",
        "LFFG2-G20-V01",
        "3.1.3",
    )

    assert hand.product_family == "LFFG2"
    assert hand.glove_version == "v1"
    assert hand.product_config_module.__name__.endswith("config.lffg2.g20_config")
    assert mapper.finger_configs["thumb_end_flexion"]["extended_mapping"]["scale_factor"] == 0.8


@pytest.mark.parametrize("firmware,version", [("3.1.3", "v1"), ("2.1.0", "v2")])
def test_resolver_selects_current_version_in_dynamic_branches(firmware, version):
    configs = _flat_config()
    configs["thumb"]["dynamic_weight"] = {
        "trigger_finger": "thumb",
        "threshold": 0.3,
        "low_weight_config": {
            "joints": [2, 3],
            "weights": {"v1": [0.3, 0.7], "v2": [0.8, 0.2]},
            "reverse_motion": {"v1": True, "v2": False},
        },
        "high_weight_config": {
            "weights": {"v1": [0.6, 0.4], "v2": [0.1, 0.9]},
            "reverse_motion": {"v1": False, "v2": True},
        },
    }
    original = copy.deepcopy(configs)

    resolved = resolve_linkerforce_finger_configs(configs, None, firmware)["thumb"]

    for field in ("weights", "reverse_motion"):
        assert resolved[field] == original["thumb"][field][version]
        for branch in ("low_weight_config", "high_weight_config"):
            assert resolved["dynamic_weight"][branch][field] == (
                original["thumb"]["dynamic_weight"][branch][field][version]
            )
    assert configs == original
    resolved["dynamic_weight"]["low_weight_config"]["joints"].append(4)
    assert configs == original


@pytest.mark.parametrize(
    "branch,expected",
    [
        ({"weights": [0.2, 0.8], "reverse_motion": False},
         {"weights": [0.2, 0.8], "reverse_motion": False}),
        ({"weights": {"v2": [0.2, 0.8]}, "reverse_motion": {"v2": True}},
         {"weights": [0.2, 0.8], "reverse_motion": True}),
        ({"weights": {"legacy": [0.2, 0.8]}}, {"weights": {"legacy": [0.2, 0.8]}}),
        ({"joints": [4, 5]}, {"joints": [4, 5]}),
        ({}, {}),
    ],
)
def test_dynamic_resolution_preserves_fallback_and_inherited_fields(branch, expected):
    configs = _flat_config()
    configs["thumb"]["dynamic_weight"] = {"low_weight_config": branch}
    original = copy.deepcopy(configs)

    resolved = resolve_linkerforce_finger_configs(configs, None, "3.1.3")["thumb"]

    assert resolved["dynamic_weight"] == {
        "low_weight_config": {"joints": [0, 1], "weights": [1, 0], **expected}
    }
    assert resolved["weights"] == [1, 0]
    assert resolved["reverse_motion"] is False
    assert configs == original


@pytest.mark.parametrize("firmware", ["3.1.3", "2.1.0"])
def test_apply_registers_resolved_dynamic_configs(firmware):
    module = load_linkerforce_config("l20", None, firmware)
    original = copy.deepcopy(module.FINGER_CONFIGS)
    registered = {}
    mapper = SimpleNamespace(
        finger_configs={},
        dynamic_weight_configs={"stale": {}},
        set_dynamic_weight_config=registered.__setitem__,
    )
    hand = SimpleNamespace(multi_state_mapper=mapper)

    apply_linkerforce_product_config(hand, "l20", "right", None, firmware)

    dynamic = mapper.finger_configs["thumb_root_flexion"]["dynamic_weight"]
    assert registered == {"thumb_root_flexion": dynamic}
    assert isinstance(registered["thumb_root_flexion"]["low_weight_config"]["weights"], list)
    assert isinstance(registered["thumb_root_flexion"]["high_weight_config"]["reverse_motion"], bool)
    assert mapper.dynamic_weight_configs == {}
    assert module.FINGER_CONFIGS == original


def test_same_product_reapplication_increments_config_generation():
    hand = SimpleNamespace(multi_state_mapper=SimpleNamespace(finger_configs={}))

    apply_linkerforce_product_config(hand, "l20", "right", None, "3.1.3")
    assert hand._product_config_generation == 1
    first_config = copy.deepcopy(hand.multi_state_mapper.finger_configs)

    apply_linkerforce_product_config(hand, "l20", "right", None, "3.1.3")
    assert hand._product_config_generation == 2
    assert hand.multi_state_mapper.finger_configs == first_config


@pytest.mark.parametrize("low_branch", [{"weights": [0, 1]}, {"joints": [0, 1]}, {}])
def test_real_dynamic_mapper_inherits_missing_low_branch_fields(low_branch):
    configs = {"thumb": {
        "joints": [0, 1], "weights": {"v1": [1, 0], "v2": [0, 1]},
        "robot_idx": 0,
        "dynamic_weight": {
            "trigger_finger": "thumb", "threshold": 0.9,
            "low_weight_config": low_branch,
        },
    }}
    original = copy.deepcopy(configs)
    resolved = resolve_linkerforce_finger_configs(configs, None, "3.1.3")
    mapper = DynamicWeightMultiStateLinearMapper(resolved, ["thumb"])
    mapper.add_state("original", [0, 0], [0])
    mapper.add_state("fist", [1, 1], [10])
    mapper.set_state_order(["original", "fist"])
    mapper.set_dynamic_weight_config("thumb", resolved["thumb"]["dynamic_weight"])

    output = mapper._map_finger_dynamic_weight(
        np.array([0.2, 0.6]), "thumb", resolved["thumb"]["dynamic_weight"],
        resolved["thumb"],
    )

    assert output == pytest.approx(6 if "weights" in low_branch else 2)
    assert "high_weight_config" not in resolved["thumb"]["dynamic_weight"]
    assert configs == original


def test_omitted_entire_low_branch_uses_resolved_base_at_runtime():
    configs = {'finger': {'joints': [0, 1], 'weights': {'v1': [1, 0], 'v2': [0, 1]},
        'robot_idx': 0, 'dynamic_weight': {'trigger_finger': 'finger', 'threshold': .9}}}
    resolved = resolve_linkerforce_finger_configs(configs, None, '3.1.3')
    mapper = DynamicWeightMultiStateLinearMapper(resolved, ['finger'])
    mapper.add_state('original', [0, 0], [0])
    mapper.add_state('fist', [1, 1], [10])
    mapper.set_state_order(['original', 'fist'])
    assert mapper._map_finger_dynamic_weight(np.array([.2, .6]), 'finger',
        resolved['finger']['dynamic_weight'], resolved['finger']) == pytest.approx(2)
    assert 'low_weight_config' not in configs['finger']['dynamic_weight']
