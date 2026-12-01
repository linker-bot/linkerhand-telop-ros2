"""Calibration uses the exact runtime mapping dependencies, not a model table."""
from types import SimpleNamespace
from pathlib import Path
import copy
import pytest

from linkerhand import calibration_checklist
from linkerhand.calibration_checklist import get_calibration_joint_indices

def build_calibration_checklist(*args):
    return calibration_checklist.build_calibration_checklist(*args)
from linkerhand_retarget.motion.linkerforce.hand.simple_linear_mapper import (
    load_linkerforce_config, resolve_linkerforce_finger_configs,
)


def entry(joints, weights):
    return {'joints': joints, 'weights': weights}


def test_l6_tracks_only_positive_weights_and_follows_edits():
    module = load_linkerforce_config('l6', 'LFFG2-L6-V01', '3.2.1')
    configs = resolve_linkerforce_finger_configs(module.FINGER_CONFIGS, 'LFFG2-L6-V01', '3.2.1')
    assert build_calibration_checklist(configs, module.MAPPING_ORDER, {})['tracked_joints'] == (1, 4, 6, 10, 14, 18)
    configs['index_root_flexion']['weights'] = [0.3, 0, 0.7]
    result = build_calibration_checklist(configs, module.MAPPING_ORDER, {})
    assert result['tracked_joints'] == (1, 4, 6, 8, 10, 14, 18)
    assert set(result['tracked_joints']).isdisjoint(result['skipped_joints'])
    assert len(result['tracked_joints']) + len(result['skipped_joints']) == 21


def test_dynamic_branches_and_trigger_are_included_without_unexecuted_entries():
    configs = {'finger': entry([6, 7, 8], [1, 0, 0]),
               'trigger': entry([1, 2], [0, 1]),
               'unused': entry([20], [1])}
    dynamic = {'finger': {'trigger_finger': 'trigger',
                         'low_weight_config': {'weights': [0, 1, 0]},
                         'high_weight_config': entry([8, 9], [0.5, 0.5])}}
    before = copy.deepcopy((configs, dynamic))
    result = build_calibration_checklist(configs, ['finger'], dynamic)
    assert result['tracked_joints'] == (2, 6, 7, 8, 9)
    assert result['sources'][2] == ('trigger/trigger',)
    assert (configs, dynamic) == before


@pytest.mark.parametrize('joints,weights', [([1, 2], [1]), ([21], [1]), ([-1], [1]),
    ([1.5], [1]), ([True], [1]), ([1], [-1]), ([1], [float('nan')]),
    ([1], [float('inf')]), ([1], [0]), ([], [])])
def test_invalid_effective_mapping_is_rejected(joints, weights):
    with pytest.raises(ValueError):
        build_calibration_checklist({'x': entry(joints, weights)}, ['x'], {})


def test_missing_mapping_trigger_or_empty_order_is_rejected():
    with pytest.raises(ValueError):
        build_calibration_checklist({}, ['missing'], {})
    with pytest.raises(ValueError):
        build_calibration_checklist({'x': entry([1], [1])}, ['x'], {'x': {'trigger_finger': 'missing'}})
    with pytest.raises(ValueError):
        build_calibration_checklist({}, [], {})


def test_hand_query_uses_mapper_instead_of_legacy_filter():
    hand = SimpleNamespace(multi_state_mapper=SimpleNamespace(
        finger_configs={'x': entry([1, 4], [1, 0])}, mapping_order=['x'], dynamic_weight_configs={}),
        calibration_filter_config={'enabled': True, 'tracked_joints': [4]})
    assert get_calibration_joint_indices(hand, pose='fist') == (1,)
    with pytest.raises(ValueError):
        get_calibration_joint_indices(SimpleNamespace())


@pytest.mark.parametrize('family,version', [('lffg1', 'v1'), ('lffg1', 'v2'), ('lffg2', 'v1'), ('lffg2', 'v2')])
def test_all_registered_configs_follow_selected_version(family, version):
    folder = Path(__file__).parents[2] / 'linkerhand_retarget/motion/linkerforce/config' / family
    product = ('LFFG2-V01' if version == 'v1' else 'LFFG2-V02') if family == 'lffg2' else None
    firmware = '1.0' if version == 'v1' else '2.0'
    for path in folder.glob('*_config.py'):
        module = load_linkerforce_config(path.stem[:-7], product, firmware)
        configs = resolve_linkerforce_finger_configs(module.FINGER_CONFIGS, product, firmware)
        dynamic = {name: c['dynamic_weight'] for name, c in configs.items() if c.get('dynamic_weight')}
        expected = set()
        for name in module.MAPPING_ORDER:
            base = configs[name]
            dependencies = [base]
            if name in dynamic:
                branch = dynamic[name]
                dependencies.append(configs[branch['trigger_finger']])
                dependencies.extend({**base, **branch.get(key, {})} for key in ('low_weight_config', 'high_weight_config'))
            for dependency in dependencies:
                expected.update(j for j, w in zip(dependency['joints'], dependency['weights']) if w > 0)
        assert build_calibration_checklist(configs, module.MAPPING_ORDER, dynamic)['tracked_joints'] == tuple(sorted(expected))


@pytest.mark.parametrize('model,module_name', [('l6','l6'), ('l10','l10'), ('l20','l20'),
    ('l30','l30'), ('o6','o6'), ('o7','l7'), ('o20','o20'), ('o30','o30'), ('g20','g20')])
@pytest.mark.parametrize('family,version', [('lffg1', 'v1'), ('lffg1', 'v2'), ('lffg2', 'v1'), ('lffg2', 'v2')])
def test_actual_hand_uses_selected_configuration_before_calibration(model, module_name, family, version):
    import importlib
    product = ('LFFG2-V01' if version == 'v1' else 'LFFG2-V02') if family == 'lffg2' else None
    firmware = '1.0' if version == 'v1' else '2.0'
    module = importlib.import_module('linkerhand_retarget.motion.linkerforce.hand.linkerforce_' + module_name)
    for side in ('left', 'right'):
        hand = getattr(module, side.title() + 'Hand')(SimpleNamespace(hand_numjoints_l=20, hand_numjoints_r=20))
        hand.set_product_version(product, firmware)
        configs = resolve_linkerforce_finger_configs(hand.product_config_module.FINGER_CONFIGS, product, firmware)
        expected = build_calibration_checklist(configs, hand.product_config_module.MAPPING_ORDER,
                    {name: c['dynamic_weight'] for name, c in configs.items() if c.get('dynamic_weight')})
        assert get_calibration_joint_indices(hand) == expected['tracked_joints']
