"""LinkerForce L30 LFFG1 mapping configuration."""

FINGER_CONFIGS = {
    'thumb_rotate': {
        'name': '拇指旋转',
        'joints': [1, 2],
        'weights': {
            'v1': [1, 0],
            'v2': [1, 0]
        },
        'robot_idx': 1,
        'type': 'thumb',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 10,
            'extended_exp_factor': 50
        }
    },
    'thumb_abduction': {
        'name': '拇指侧摆',
        'joints': [0, 1, 2],
        'weights': {
            'v1': [0, 1, 0],
            'v2': [0, 1, 0]
        },
        'robot_idx': 0,
        'type': 'thumb',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 0.9,
            'extended_exp_factor': 2
        }
    },
    'thumb_root_flexion': {
        'name': '拇指根部弯曲',
        'joints': [2, 3, 4],
        'weights': {
            'v1': [1, 0, 0],
            'v2': [1, 0, 0]
        },
        'robot_idx': 2,
        'type': 'thumb',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 0.8,
            'extended_exp_factor': 10
        }
    },
    'thumb_end_flexion': {
        'name': '拇指指尖弯曲',
        'joints': [2, 3, 4],
        'weights': {
            'v1': [0, 0, 1],
            'v2': [0, 0, 1]
        },
        'robot_idx': 3,
        'type': 'thumb',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 0.7,
            'extended_exp_factor': 10
        }
    },
    'index_roll': {
        'name': '食指',
        'joints': [5],
        'weights': {
            'v1': [1],
            'v2': [1]
        },
        'robot_idx': 4,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': False,
            'scale_factor': 1.0
        }
    },
    'index_root_flexion': {
        'name': '食指',
        'joints': [6, 7, 8],
        'weights': {
            'v1': [1, 0, 0],
            'v2': [1, 0, 0]
        },
        'robot_idx': 5,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1.2,
            'extended_exp_factor': 10
        }
    },
    'index_end_flexion': {
        'name': '食指',
        'joints': [6, 7, 8],
        'weights': {
            'v1': [0, 0, 1],
            'v2': [0, 0, 1]
        },
        'robot_idx': 6,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1,
            'extended_exp_factor': 10
        }
    },
    'middle_roll': {
        'name': '中指',
        'joints': [9],
        'weights': {
            'v1': [1],
            'v2': [1]
        },
        'robot_idx': 8,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1.5,
            'extended_exp_factor': 10
        }
    },
    'middle_root_flexion': {
        'name': '中指',
        'joints': [10, 11, 12],
        'weights': {
            'v1': [1, 0, 0],
            'v2': [1, 0, 0]
        },
        'robot_idx': 9,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1.2,
            'extended_exp_factor': 10
        }
    },
    'middle_end_flexion': {
        'name': '中指',
        'joints': [10, 11, 12],
        'weights': {
            'v1': [0, 0, 1],
            'v2': [0, 0, 1]
        },
        'robot_idx': 10,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1,
            'extended_exp_factor': 10
        }
    },
    'ring_roll': {
        'name': '无名指',
        'joints': [13],
        'weights': {
            'v1': [1],
            'v2': [1]
        },
        'robot_idx': 12,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': False,
            'scale_factor': 1.0
        }
    },
    'ring_root_flexion': {
        'name': '无名指',
        'joints': [14, 15, 16],
        'weights': {
            'v1': [1, 0, 0],
            'v2': [1, 0, 0]
        },
        'robot_idx': 13,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1.2,
            'extended_exp_factor': 10
        }
    },
    'ring_end_flexion': {
        'name': '无名指',
        'joints': [14, 15, 16],
        'weights': {
            'v1': [0, 0, 1],
            'v2': [0, 0, 1]
        },
        'robot_idx': 14,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1,
            'extended_exp_factor': 10
        }
    },
    'pinky_roll': {
        'name': '小指',
        'joints': [17],
        'weights': {
            'v1': [1],
            'v2': [1]
        },
        'robot_idx': 16,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': False,
            'scale_factor': 1.0
        }
    },
    'pinky_root_flexion': {
        'name': '小指',
        'joints': [18, 19, 20],
        'weights': {
            'v1': [1, 0, 0],
            'v2': [1, 0, 0]
        },
        'robot_idx': 17,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1.5,
            'extended_exp_factor': 10
        }
    },
    'pinky_end_flexion': {
        'name': '小指',
        'joints': [18, 19, 20],
        'weights': {
            'v1': [0, 0, 1],
            'v2': [0, 0, 1]
        },
        'robot_idx': 18,
        'type': 'finger',
        'reverse_motion': {
            'v1': False,
            'v2': False
        },
        'dynamic_weight': None,
        'extended_mapping': {
            'enabled': True,
            'scale_factor': 1.2,
            'extended_exp_factor': 10
        }
    }
}

MAPPING_ORDER = [
    'thumb_rotate', 'thumb_abduction', 'thumb_root_flexion', 'thumb_end_flexion',
    'index_roll', 'index_root_flexion', 'index_end_flexion',
    'middle_roll', 'middle_root_flexion', 'middle_end_flexion',
    'ring_roll', 'ring_root_flexion', 'ring_end_flexion',
    'pinky_roll', 'pinky_root_flexion', 'pinky_end_flexion'
]

MULTI_SEGMENT_CONFIG_FROZEN = ('original', 'opose')

CALIBRATION_FILTER_CONFIG = {
    'enabled': False,
    'tracked_joints': (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20),
    'pose_tracked_joints': {}
}

# ROBOT_*: thumb_cmc_yaw, thumb_cmc_roll, thumb_mcp, thumb_dip; then fingers; wrist last.
ROBOT_ORIGINAL_RIGHT = [
    0.0, 0.0, 0.0, 0.0,
    0.23, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0,
    -0.17, 0.0, 0.0, 0.0,
    0.0  # 腕部独立目标 wrist_pitch（robot_idx=20，默认 0 rad）
]

ROBOT_ORIGINAL_LEFT = [
    0.0, 0.0, 0.0, 0.0,
    0.23, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0,
    -0.1, 0.0, 0.0, 0.0,
    -0.17, 0.0, 0.0, 0.0,
    0.0  # 腕部独立目标 wrist_pitch（robot_idx=20，默认 0 rad）
]

ROBOT_OPOSE_RIGHT = [
    0.5, 1.2, 0.71, 0.73,
    0.0, 0.73, 0.93, 0.95,
    0.0, 0.73, 0.93, 0.95,
    -0.1, 0.73, 0.93, 0.95,
    0.0, 0.73, 0.93, 0.95,
    0.0  # 腕部独立目标 wrist_pitch（robot_idx=20，默认 0 rad）
]

ROBOT_OPOSE_LEFT = [
    0.5, 1.2, 0.71, 0.73,
    0.0, 0.73, 0.93, 0.95,
    0.0, 0.73, 0.93, 0.95,
    0.0, 0.73, 0.93, 0.95,
    0.0, 0.73, 0.93, 0.95,
    0.0  # 腕部独立目标 wrist_pitch（robot_idx=20，默认 0 rad）
]

ROBOT_FIST_RIGHT = [
    0.61, 1.63, 1.51, 1.66,
    0.0, 1.77, 1.63, 1.55,
    0.0, 1.77, 1.63, 1.55,
    -0.1, 1.77, 1.63, 1.55,
    0.0, 1.77, 1.63, 1.55,
    0.0  # 腕部独立目标 wrist_pitch（robot_idx=20，默认 0 rad）
]

ROBOT_FIST_LEFT = [
    0.61, 1.63, 1.51, 1.66,
    0.0, 1.77, 1.63, 1.55,
    0.0, 1.77, 1.63, 1.55,
    0.0, 1.77, 1.63, 1.55,
    0.0, 1.77, 1.63, 1.55,
    0.0  # 腕部独立目标 wrist_pitch（robot_idx=20，默认 0 rad）
]

L30_TOPIC_JOINT_NAMES = (
    '拇指指根',
    '拇指指尖',
    '拇指侧摆',
    '拇指旋转',
    '无名指侧摆',
    '无名指指尖',
    '无名指指根',
    '中指指根',
    '中指指尖',
    '小指指根',
    '小指指尖',
    '小指侧摆',
    '中指侧摆',
    '食指侧摆',
    '食指指根',
    '食指指尖',
    '手腕',
    '未使用17',
)

L30_MOTOR_QPOS_INDICES = (
    0, 19, 1, 18, 5, 14, 4, 12, 10, 17, 6, 16, 13, 9, 8, 2, None, None
)

L30_MOTOR_ARC_INDICES = (
    2, 3, 0, 1, 12, 14, 13, 9, 10, 17, 18, 16, 8, 4, 5, 6, 20, None
)

L30_MOTOR_URDF_INDICES = (
    19, 20, 17, 18, 5, 7, 6, 10, 11, 2, 3, 1, 9, 13, 14, 15, 0, None
)

L30_MOTOR_TARGET_LIMITS = (
    (0, 1000),
    (0, 1500),
    (0, 1000),
    (0, 900),
    (-200, 200),
    (0, 1500),
    (0, 1600),
    (0, 1600),
    (0, 1500),
    (0, 1600),
    (0, 1500),
    (-200, 200),
    (-200, 200),
    (-200, 200),
    (0, 1600),
    (0, 1500),
    (-1000, 1000),
    None,
)

MOTOR_CONSTRAINTS = {
    'left': [
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False}
    ],
    'right': [
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False},
        {'min': 0, 'max': 255, 'enabled': False}
    ]
}

L30_MOTOR_DEFAULTS = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

L30_MUJOCO_JOINT_ARC_INDICES = (
    20, 16, 17, 18, 18, 12, 13, 14, 14, 8, 9, 10, 10, 4, 5, 6, 6, 0, 1, 2, 3
)

L30_MUJOCO_JOINT_ARC_SIGNS = (
    1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0
)
