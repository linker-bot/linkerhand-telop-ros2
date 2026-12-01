import math
from numbers import Integral, Real

DEFAULT_CALIBRATION_JOINT_COUNT = 21
CALIBRATION_FILTER_FEATURE_ENABLED = False

DEFAULT_CALIBRATION_JOINT_LABELS = {
    0: "拇指侧摆0",
    1: "拇指旋转/侧摆1",
    2: "拇指弯曲/侧摆2",
    3: "拇指弯曲3",
    4: "拇指指尖4",
    5: "食指侧摆",
    6: "食指指根",
    7: "食指指中",
    8: "食指指尖",
    9: "中指侧摆",
    10: "中指指根",
    11: "中指指中",
    12: "中指指尖",
    13: "无名指侧摆",
    14: "无名指指根",
    15: "无名指指中",
    16: "无名指指尖",
    17: "小指侧摆",
    18: "小指指根",
    19: "小指指中",
    20: "小指指尖",
}

DEFAULT_CALIBRATION_FILTER_CONFIG = {
    "enabled": False,
    "tracked_joints": tuple(range(DEFAULT_CALIBRATION_JOINT_COUNT)),
    "pose_tracked_joints": {},
    "joint_labels": DEFAULT_CALIBRATION_JOINT_LABELS,
}

_POSE_ALIASES = {
    "open": "original",
    "original": "original",
    "opose": "opose",
    "fist": "fist",
}


def _normalize_indices(indices):
    seen = set()
    result = []
    for idx in indices:
        int_idx = int(idx)
        if int_idx < 0 or int_idx in seen:
            continue
        seen.add(int_idx)
        result.append(int_idx)
    return tuple(result)


def normalize_calibration_filter_config(config=None):
    config = config or {}
    configured_tracked_joints = _normalize_indices(
        config.get("tracked_joints", DEFAULT_CALIBRATION_FILTER_CONFIG["tracked_joints"])
    )

    configured_pose_tracked_joints = {}
    for pose_name, indices in config.get("pose_tracked_joints", {}).items():
        pose_key = _POSE_ALIASES.get(str(pose_name), str(pose_name))
        configured_pose_tracked_joints[pose_key] = _normalize_indices(indices)

    joint_labels = dict(DEFAULT_CALIBRATION_JOINT_LABELS)
    joint_labels.update({int(k): str(v) for k, v in config.get("joint_labels", {}).items()})

    configured_enabled = bool(config.get("enabled", DEFAULT_CALIBRATION_FILTER_CONFIG["enabled"]))
    enabled = CALIBRATION_FILTER_FEATURE_ENABLED and configured_enabled
    if enabled:
        tracked_joints = configured_tracked_joints
        pose_tracked_joints = configured_pose_tracked_joints
    else:
        tracked_joints = DEFAULT_CALIBRATION_FILTER_CONFIG["tracked_joints"]
        pose_tracked_joints = {}

    return {
        "enabled": enabled,
        "configured_enabled": configured_enabled,
        "tracked_joints": tracked_joints,
        "pose_tracked_joints": pose_tracked_joints,
        "configured_tracked_joints": configured_tracked_joints,
        "configured_pose_tracked_joints": configured_pose_tracked_joints,
        "joint_labels": joint_labels,
    }


def build_calibration_checklist(finger_configs, mapping_order, dynamic_weight_configs):
    """Derive glove input dependencies from resolved, actually executed mappings."""
    sources = {}

    def collect(config, origin):
        joints, weights = config.get("joints"), config.get("weights")
        if not isinstance(joints, (list, tuple)) or not isinstance(weights, (list, tuple)):
            raise ValueError(f"{origin}: joints and resolved weights must be sequences")
        if not joints or len(joints) != len(weights):
            raise ValueError(f"{origin}: joints/weights length mismatch or empty mapping")
        if any(isinstance(j, bool) or not isinstance(j, Integral) or not 0 <= j < 21 for j in joints):
            raise ValueError(f"{origin}: glove joint indices must be integers from 0 to 20")
        if any(isinstance(w, bool) or not isinstance(w, Real) or not math.isfinite(w) or w < 0 for w in weights):
            raise ValueError(f"{origin}: weights must be finite nonnegative numbers")
        if not math.isfinite(sum(weights)) or sum(weights) <= 0:
            raise ValueError(f"{origin}: weights must have a positive finite sum")
        for joint, weight in zip(joints, weights):
            if weight > 0:
                sources.setdefault(int(joint), set()).add(origin)

    def mapping(name):
        if name not in finger_configs:
            raise ValueError(f"Calibration mapping/trigger {name!r} is missing")
        return finger_configs[name]

    for name in mapping_order:
        base = mapping(name)
        collect(base, f"{name}/base")
        dynamic = dynamic_weight_configs.get(name)
        if dynamic:
            trigger = dynamic.get("trigger_finger")
            collect(mapping(trigger), f"{trigger}/trigger")
            for branch in ("low_weight_config", "high_weight_config"):
                collect({**base, **dynamic.get(branch, {})}, f"{name}/{branch}")
    if not sources:
        raise ValueError("Calibration requires at least one effective glove channel")
    tracked = tuple(sorted(sources))
    return {
        "tracked_joints": tracked,
        "skipped_joints": tuple(j for j in range(21) if j not in sources),
        "sources": {joint: tuple(sorted(origins)) for joint, origins in sorted(sources.items())},
    }


def get_hand_calibration_checklist(hand):
    mapper = getattr(hand, "multi_state_mapper", None)
    if mapper is None:
        raise ValueError("Calibration requires an initialized hand mapping configuration")
    return build_calibration_checklist(mapper.finger_configs, mapper.mapping_order,
                                       getattr(mapper, "dynamic_weight_configs", {}))


def get_calibration_joint_indices(source=None, pose=None):
    if not isinstance(source, dict):
        return get_hand_calibration_checklist(source)["tracked_joints"]
    # Legacy dictionary callers retain normalization; runtime hands use weights above.
    normalized = normalize_calibration_filter_config(source)
    pose_key = _POSE_ALIASES.get(str(pose), str(pose)) if pose is not None else None
    return normalized["pose_tracked_joints"].get(pose_key, normalized["tracked_joints"])


def get_calibration_skipped_joint_indices(
    source=None,
    pose=None,
    total_joints=DEFAULT_CALIBRATION_JOINT_COUNT,
):
    tracked = set(get_calibration_joint_indices(source, pose=pose))
    return tuple(idx for idx in range(total_joints) if idx not in tracked)
