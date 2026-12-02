import time
import sys
import rclpy
from rclpy.node import Node
try:
    from rclpy.executors import SingleThreadedExecutor
except ImportError:
    SingleThreadedExecutor = None
try:
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
except ImportError:
    MutuallyExclusiveCallbackGroup = None
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Int32MultiArray, Header, Float32MultiArray, MultiArrayLayout, MultiArrayDimension
from pathlib import Path

# 将项目根目录放在最前面
# 强制使用项目本地的 linkerhand 模块
_project_root = Path(__file__).absolute().parent.parent.parent
_project_root_str = str(_project_root)

if _project_root_str in sys.path:
    sys.path.remove(_project_root_str)
sys.path.insert(0, _project_root_str)

from linkerhand.linkerforce import (
    ForceSerialReader,
    append_linkerforce_abnormal_log,
    parse_linkerforce_version,
)
from linkerhand.constants import RobotName, ROBOT_LEN_MAP, HandType
from linkerhand.handcore import HandCore
from tqdm import tqdm
from pathlib import Path
from colorama import Fore, init
from datetime import datetime, timedelta
import threading
import copy
import importlib
import pickle
import os
import json
import sys
import serial.tools.list_ports
import numpy as np
import math
import yaml
from linkerhand.calibration_checklist import (
    get_calibration_joint_indices,
    get_hand_calibration_checklist,
    get_calibration_skipped_joint_indices,
    normalize_calibration_filter_config,
)


from linkerhand_retarget.local_instance import CONTROL_TOPICS, control_topic_key

CALIBRATION_MIN_POSE_DISTANCE = 3.0
TMP_FILE_PATH = Path(__file__).parent / "tmp" / "jointangle_data.tmp"
SAMPLE_FILE_PATH = Path(__file__).parent.parent.parent / "config" / "calibration_sample.yml"
MOTOR_OUTPUT_LIMIT_LOG_FILE_PATH = Path(__file__).parent / "log" / "motor_output_limit.log"
FORCE_FEEDBACK_THREAD_HZ = 30.0
DEFAULT_MOTOR_OUTPUT_FRAME_RATE = 30.0
DEFAULT_MOTOR_OUTPUT_TRAVEL_RANGE = 255.0
DEFAULT_OUTPUT_RUNTIME_LIMIT_MS = 300.0
MOTOR_OUTPUT_RUNTIME_CONFIG_MODULES = {
    RobotName.o7: "o7_config",
    RobotName.l7: "o7_config",
    RobotName.o7v1: "o7_config",
    RobotName.o7v3: "o7_config",
    RobotName.o6: "o6_config",
    RobotName.l6: "l6_config",
    RobotName.l10: "l10_config",
    RobotName.l10v7: "l10_config",
    RobotName.l20lite: "l10_config",
    RobotName.l20: "l20_config",
    RobotName.o20: "o20_config",
    RobotName.o30: "o30_config",
    RobotName.l30: "l30_config",
    RobotName.l25: "g20_config",
    RobotName.g20: "g20_config",
}


class Retarget():
    def __init__(self, 
                node,
                righthand: RobotName, 
                lefthand: RobotName, 
                handcore: HandCore,
                lefthandpubprint: bool, 
                righthandpubprint: bool,
                calibration: bool = False,
                auto_detect: bool = True,
                isgetdebug: bool = True,
                baseconfig: dict = None,
                cmd_ports: list = None,
                cmd_baudrate: int = None,
                cmd_auto_scan: bool = None,
                control_sides=("left", "right")):
        """
        初始化 LinkerForce Retarget 模块 (ROS1 版本)
        
        Args:
            leftport: 左手串口路径（如 '/dev/ttyUSB0'），auto_detect=True 时可忽略
            leftbaudrate: 左手波特率
            rightport: 右手串口路径（如 '/dev/ttyUSB1'），auto_detect=True 时可忽略
            rightbaudrate: 右手波特率
            lefthand: 左手机器人类型
            righthand: 右手机器人类型
            handcore: HandCore 实例
            lefthandpubprint: 是否打印左手调试信息
            righthandpubprint: 是否打印右手调试信息
            calibration: True=强制标定, False=尝试加载缓存
            auto_detect: 是否自动检测串口（默认 True）
            isgetdebug: 是否发布debug测试数据话题（默认False）
            baseconfig: 基础配置字典
        """        

        self.node = node
        self.lefthandtype = lefthand
        self.righthandtype = righthand
        self.robot_name_l = lefthand
        self.robot_name_r = righthand
        self.handcore = handcore
        self.runing = True
        self.lefthandpubprint = lefthandpubprint
        self.righthandpubprint = righthandpubprint
        self.isdebugpub = isgetdebug
        self.baseconfig = baseconfig or {}
        self.retarget_callback_group = MutuallyExclusiveCallbackGroup() if MutuallyExclusiveCallbackGroup else None
        self.touch_node = None
        self.touch_executor = None
        self.touch_executor_thread = None
        
        self.show_fist_calibration = self.baseconfig.get('calibration', {}).get('show_fist', True)
        self.fist_extend_ratio = self.baseconfig.get('calibration', {}).get('fist_extend_ratio', 0.5)
        debug_config = self.baseconfig.get('debug', {})
        self.motor_output_limit_debug = debug_config.get('motor_output_limit_debug', False)
        # 力反馈斜率增益：放大 mass→阻力扭矩 的斜率，相同 mass 输出更大力，1.0=不变
        self.force_feedback_slope_gain = float(self.baseconfig.get('force_feedback', {}).get('slope_gain', 1.0))

        # 命令行串口参数（候选列表，系统自动识别左右手）
        self.cmd_ports = cmd_ports
        self.cmd_baudrate = cmd_baudrate
        self.cmd_auto_scan = cmd_auto_scan

        # 根据右手类型初始化
        mapper_debug = self.baseconfig.get('debug', {}).get('mapper_debug', False)
        
        if self.righthandtype == RobotName.o7 \
            or self.righthandtype == RobotName.l7 \
            or self.righthandtype == RobotName.o7v1 \
            or self.righthandtype == RobotName.o7v3:
            from .hand.linkerforce_l7 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
            
        elif self.righthandtype == RobotName.o6:
            from .hand.linkerforce_o6 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.l6:
            from .hand.linkerforce_l6 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.o20:
            from .hand.linkerforce_o20 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.o30:
            from .hand.linkerforce_o30 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.l30:
            from .hand.linkerforce_l30 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.l25 \
            or self.righthandtype == RobotName.g20:
            from .hand.linkerforce_g20 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.l20:
            from .hand.linkerforce_l20 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        elif self.righthandtype == RobotName.l10 \
            or self.righthandtype == RobotName.l10v7 \
            or self.righthandtype == RobotName.l20lite:
            from .hand.linkerforce_l10 import RightHand
            self.righthand = RightHand(handcore, length=ROBOT_LEN_MAP[righthand], is_debug=mapper_debug)
        else:
            print("未正确定义机械左手对象，请检查支持清单列表!")

        # 根据左手类型初始化
        if self.lefthandtype == RobotName.o7 \
            or self.lefthandtype == RobotName.l7 \
            or self.lefthandtype == RobotName.o7v1 \
            or self.lefthandtype == RobotName.o7v3:
            from .hand.linkerforce_l7 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.o6:
            from .hand.linkerforce_o6 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.l6:
            from .hand.linkerforce_l6 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.o20:
            from .hand.linkerforce_o20 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.o30:
            from .hand.linkerforce_o30 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.l30:
            from .hand.linkerforce_l30 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.l25 \
            or self.lefthandtype == RobotName.g20:
            from .hand.linkerforce_g20 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.l20:
            from .hand.linkerforce_l20 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        elif self.lefthandtype == RobotName.l10 \
            or self.lefthandtype == RobotName.l10v7 \
            or self.lefthandtype == RobotName.l20lite:
            from .hand.linkerforce_l10 import LeftHand
            self.lefthand = LeftHand(handcore, length=ROBOT_LEN_MAP[lefthand], is_debug=mapper_debug)
        else:
            print("未正确定义机械右手对象，请检查支持清单列表!")

        self.node.get_logger().info(f"[机械手] 左手型号: {self.lefthandtype.name}, 右手型号: {self.righthandtype.name}")

        self.control_sides = tuple(control_sides)

        # ROS2 发布器
        self.publisher_r = self.node.create_publisher(
            JointState,
            CONTROL_TOPICS["right"],
            self.handcore.hand_numjoints_r) if "right" in control_sides else None
            
        self.publisher_l = self.node.create_publisher(
            JointState,
            CONTROL_TOPICS["left"],
            self.handcore.hand_numjoints_l) if "left" in control_sides else None

        self.publisher_angle_r = self.node.create_publisher(
            JointState,
            '/cb_right_hand_control_angle_cmd',
            self.handcore.hand_numjoints_r)
            
        self.publisher_angle_l = self.node.create_publisher(
            JointState,
            '/cb_left_hand_control_angle_cmd',
            self.handcore.hand_numjoints_l)

        if self.isdebugpub:
            # # ROS1 发布器，触感矩阵转换相关
            # self.publisher_hand_matrix2int_r = self.node.create_publisher(
            #     '/cb_right_hand_matrix2int', 
            #     Int32MultiArray, 
            #     self.handcore.hand_numjoints_r)
            
            # self.publisher_hand_matrix2int_l = self.node.create_publisher(
            #     '/cb_left_hand_matrix2int', 
            #     Int32MultiArray, 
            #     self.handcore.hand_numjoints_l)


            self.publisher_hand_debugdata_r = self.node.create_publisher(
                Float32MultiArray, 
                '/cb_right_hand_debug', 
                self.handcore.hand_numjoints_r)


            self.publisher_hand_debugdata_l = self.node.create_publisher(
                Float32MultiArray, 
                '/cb_left_hand_debug', 
                self.handcore.hand_numjoints_l)

        # 初始化统计结果
        self.results = {
            'left':{},
            'right':{}
        } 
        self.leftforcesendcount = -1
        self.rightforcesendcount = -1

        # 状态变量
        self.pubprintcount = 0
        self.force_reader_left = None
        self.force_reader_right = None
        self.calibration = calibration
        self.leftport = None
        self.leftbaudrate = None
        self.rightport = None
        self.rightbaudrate = None
        
        # 强制手套数据源 (none/open/fist/opose)
        self.force_glove_pose = None
        self.calibration_cache = None  # 缓存标定数据

        # 力数据线程锁
        self.forcelock = threading.Lock()
        self.force_feedback_thread_interval = 1.0 / FORCE_FEEDBACK_THREAD_HZ
        self.force_feedback_running = threading.Event()
        self.force_feedback_thread = None

        # 自动标定相关变量
        self.calibration_data_left = []
        self.calibration_data_right = []
        self.calibration_in_progress = False
        
        # ========== 调试：映射层跳变检测 ==========
        self.debug_enabled = True  # 设为 False 关闭调试
        self.debug_motor_jump_threshold = 20  # 电机值跳变阈值
        self.debug_raw_jump_threshold = 0.35  # 手套原始弧度跳变阈值
        self.debug_last_motor_l = [255] * 6
        self.debug_last_motor_r = [255] * 6
        self.debug_last_raw_l = [0.0] * 21
        self.debug_last_raw_r = [0.0] * 21
        self.debug_last_o6_pinky_raw_r = None
        self.debug_last_endpoint_motor_l = None
        self.debug_last_endpoint_motor_r = None
        self.debug_last_endpoint_raw_l = None
        self.debug_last_endpoint_raw_r = None
        self.debug_o6_publish_rate_enabled = False
        self.debug_o6_publish_rate_interval = 1.0
        self.debug_o6_publish_rate_start_time = None
        self.debug_o6_publish_rate_last_time = None
        self.debug_o6_publish_rate_total_count = 0
        self.debug_o6_publish_rate_window_count = 0
        self.debug_last_force04_l = None
        self.debug_last_force04_r = None

        self.motor_output_frame_rate = self._get_motor_output_frame_rate()
        self.motor_output_runtime_limits_l = self._load_motor_output_runtime_limits(
            self.lefthandtype
        )
        self.motor_output_runtime_limits_r = self._load_motor_output_runtime_limits(
            self.righthandtype
        )
        self.last_limited_motor_l = None
        self.last_limited_motor_r = None
        self.motor_output_filter_state_l = None
        self.motor_output_filter_state_r = None



    def touch_left_callback(self, msg):
        self.process_touch_data(msg.data,'left')   
           
    def touch_right_callback(self, msg):
        self.process_touch_data(msg.data,'right')

    def _start_touch_subscription_worker(self):
        if self.touch_executor_thread and self.touch_executor_thread.is_alive():
            return

        self.touch_node = Node(
            'linkerforce_touch_feedback',
            context=self.node.context,
        )
        self.left_touch_subscription = self.touch_node.create_subscription(
            String,
            '/cb_left_hand_matrix_touch_mass',
            self.touch_left_callback,
            1,
        )
        self.right_touch_subscription = self.touch_node.create_subscription(
            String,
            '/cb_right_hand_matrix_touch_mass',
            self.touch_right_callback,
            1,
        )
        self.touch_executor = SingleThreadedExecutor(context=self.node.context)
        self.touch_executor.add_node(self.touch_node)
        self.touch_executor_thread = threading.Thread(
            target=self.touch_executor.spin,
            daemon=True,
        )
        self.touch_executor_thread.start()

    def _stop_touch_subscription_worker(self):
        if self.touch_executor:
            self.touch_executor.shutdown()
        if self.touch_executor_thread and self.touch_executor_thread.is_alive():
            self.touch_executor_thread.join(timeout=1.0)
        if self.touch_node:
            self.touch_node.destroy_node()
        self.touch_node = None
        self.touch_executor = None
        self.touch_executor_thread = None

    def process_touch_data(self, json_str, hand_type):
        # 触发阈值：合力 mass > TRIGGER_MASS_THRESHOLD (g) 才输出力反馈
        # mass 量程 0-2000 g，误差约 10%，故取 200 作为触发底噪线
        # 触发后使用带 onset 偏置的线性映射：mass ∈ [200, 2000] → force ∈ [FORCE_ONSET, ...]
        # FORCE_ONSET 是接触瞬间的初始反馈力，让操作员即时感知"碰到了"（不随斜率增益变化）
        # MAX_FORCE_OUTPUT 是 slope_gain=1 时 mass 满量程对应的力（500 对应舵机 50% 扭矩，末端约 1.8 N）
        # slope_gain 放大斜率：相同 mass 输出更大力，最终钳位到舵机满量程 FORCE_HARDWARE_LIMIT(=1000, 100% 扭矩)
        TRIGGER_MASS_THRESHOLD = 200
        MASS_RANGE_MAX = 2000
        FORCE_ONSET = 150
        MAX_FORCE_OUTPUT = 500
        FORCE_HARDWARE_LIMIT = 1000
        slope_gain = self.force_feedback_slope_gain
        FINGER_MASS_KEYS = [
            ('thumb_matrix', 'thumb_mass'),
            ('index_matrix', 'index_mass'),
            ('middle_matrix', 'middle_mass'),
            ('ring_matrix', 'ring_mass'),
            ('little_matrix', 'little_mass'),
        ]
        with self.forcelock:
            try:
                data = json.loads(json_str)
                self.results[hand_type] = {}
                for finger_key, mass_key in FINGER_MASS_KEYS:
                    mass = float(data.get(mass_key, 0))
                    if mass > TRIGGER_MASS_THRESHOLD:
                        ratio = (mass - TRIGGER_MASS_THRESHOLD) / (MASS_RANGE_MAX - TRIGGER_MASS_THRESHOLD)
                        max_force = FORCE_ONSET + slope_gain * ratio * (MAX_FORCE_OUTPUT - FORCE_ONSET)
                        max_force = min(max_force, FORCE_HARDWARE_LIMIT)
                    else:
                        max_force = 0
                    self.results[hand_type][finger_key] = {
                        'mass': mass,
                        'max_force': max_force,
                    }

            except Exception as e:
                self.node.get_logger().error("Error processing touch data: %s" % str(e))
                return None

    def _get_force_feedback_payload(self, hand_type):
        with self.forcelock:
            hand_result = self.results.get(hand_type, {})
            forcelist = hand_result.get('forcelist')
            if forcelist is None:
                finger_names = [
                    'thumb_matrix',
                    'index_matrix',
                    'middle_matrix',
                    'ring_matrix',
                    'little_matrix',
                ]
                if not all(finger in hand_result for finger in finger_names):
                    return None
                forcelist = [hand_result[finger]['max_force'] for finger in finger_names]
            return [float(value) for value in forcelist]

    def _send_force_feedback_once(self, hand_type):
        reader = getattr(self, f"force_reader_{hand_type}", None)
        if reader is None or getattr(reader, "serial_port", None) is None:
            return False

        forcelist = self._get_force_feedback_payload(hand_type)
        if not forcelist:
            return False

        try:
            reader.forcelist = forcelist
            write_force_feedback = getattr(reader, "write_force_feedback", None)
            if write_force_feedback:
                write_force_feedback()
            else:
                reader.serial_port.write(reader.pack_04_data())
            if hand_type == 'right':
                self.debug_last_force04_r = list(forcelist)
            elif hand_type == 'left':
                self.debug_last_force04_l = list(forcelist)
            return True
        except Exception as e:
            self.node.get_logger().warn(f"{hand_type} 力反馈发送失败: {e}")
            return False

    def _force_feedback_loop(self):
        while self.force_feedback_running.is_set():
            self._send_force_feedback_once('left')
            self._send_force_feedback_once('right')
            time.sleep(self.force_feedback_thread_interval)

    def _start_force_feedback_worker(self):
        if self.force_feedback_thread and self.force_feedback_thread.is_alive():
            return
        self.force_feedback_running.set()
        self.force_feedback_thread = threading.Thread(
            target=self._force_feedback_loop,
            daemon=True,
        )
        self.force_feedback_thread.start()

    def _stop_force_feedback_worker(self):
        self.force_feedback_running.clear()
        if self.force_feedback_thread and self.force_feedback_thread.is_alive():
            self.force_feedback_thread.join(timeout=1.0)
        self.force_feedback_thread = None

    @staticmethod
    def _write_reader_packet(reader, data):
        write_packet = getattr(reader, "write_packet", None)
        if write_packet:
            return write_packet(data)

        serial_port = getattr(reader, "serial_port", None)
        if serial_port is None:
            return False
        serial_port.write(data)
        return True

    def _apply_reader_product_config(self, hand, reader):
        """Apply firmware and optional 0x09 product data to one hand mapper."""
        if hand is None or reader is None:
            return

        firmware_version = getattr(reader, "version", None)
        product_type = getattr(reader, "product_version", None)
        set_product_version = getattr(hand, "set_product_version", None)
        if callable(set_product_version):
            set_product_version(product_type, firmware_version)
            side = str(getattr(reader, "handtype", "")).lower()
            if side in ("left", "right") and self._g20_side(side):
                reader.set_reconnect_callback(
                    lambda: setattr(self, f"_g20_calibration_session_{side}", None)
                )
            return

        # Keep compatibility with hand implementations from older deployments.
        set_glove_version = getattr(hand, "set_glove_version", None)
        if callable(set_glove_version) and firmware_version:
            set_glove_version(firmware_version)

    def _log_glove_version(self, hand_name, reader):
        version = getattr(reader, "version", None)
        if not version:
            return

        product_version = getattr(reader, "product_version", None) or "Null"
        self.node.get_logger().info(
            f"[手套版本] {hand_name}: v{str(version).split('.')[0]} ({version}), "
            f"产品型号: {product_version}"
        )

    def _capture_o6_right_pinky_raw_jump(self, right_positions, left_valid=False, right_valid=True):
        if not getattr(self, "debug_enabled", False) or getattr(self.righthandtype, "name", self.righthandtype) != "o6":
            return None
        if not right_valid or right_positions is None or len(right_positions) <= 20:
            return None

        indices = [18, 19, 20]
        current = [float(right_positions[index]) for index in indices]
        previous = self.debug_last_o6_pinky_raw_r
        self.debug_last_o6_pinky_raw_r = current

        if previous is None:
            deltas = [0.0] * len(current)
        else:
            deltas = [current_value - previous_value for current_value, previous_value in zip(current, previous)]
        max_local_index = max(range(len(deltas)), key=lambda index: abs(deltas[index]))
        max_delta = deltas[max_local_index]
        threshold = getattr(self, "debug_raw_jump_threshold", 0.35)
        is_jump = previous is not None and abs(max_delta) >= threshold

        glove_version = getattr(getattr(self, "righthand", None), "glove_version", None)
        trace = {
            "raw_indices": indices,
            "raw_previous": previous,
            "raw_current": current,
            "raw_delta": deltas,
            "max_index": indices[max_local_index],
            "max_delta": max_delta,
            "is_jump": is_jump,
            "threshold": threshold,
            "left_valid": left_valid,
            "right_valid": right_valid,
            "glove_version": glove_version,
        }
        return trace

    def _trace_endpoint_motor_jump(self, hand_type, raw_positions, motor_positions):
        if not getattr(self, "debug_enabled", False):
            return
        if hand_type not in ("left", "right") or raw_positions is None or motor_positions is None:
            return

        try:
            current_motor = [float(value) for value in motor_positions]
            current_raw = [float(value) for value in raw_positions]
        except (TypeError, ValueError):
            return
        if not current_motor:
            return

        side = "l" if hand_type == "left" else "r"
        previous_motor = getattr(self, f"debug_last_endpoint_motor_{side}", None)
        previous_raw = getattr(self, f"debug_last_endpoint_raw_{side}", None)
        setattr(self, f"debug_last_endpoint_motor_{side}", current_motor)
        setattr(self, f"debug_last_endpoint_raw_{side}", current_raw)

        if previous_motor is None or len(previous_motor) != len(current_motor):
            return

        hand_name = "左手" if hand_type == "left" else "右手"
        for index, (previous, current) in enumerate(zip(previous_motor, current_motor)):
            direction = None
            if previous == 255 and current == 0:
                direction = "255->0"
            elif previous == 0 and current == 255:
                direction = "0->255"
            if direction is None:
                continue

            message = (
                f"[LinkerForce{hand_name}电机端点跳变] "
                f"timestamp={datetime.now().isoformat()}, "
                f"idx={index}, "
                f"prev={previous:.6f}, "
                f"current={current:.6f}, "
                f"方向={direction}, "
                f"raw_previous={previous_raw}, "
                f"raw_current={current_raw}"
            )
            append_linkerforce_abnormal_log(message)

    def _trace_o6_right_publish_frame_rate(self, raw_jump_trace):
        if not getattr(self, "debug_o6_publish_rate_enabled", False):
            return
        if not raw_jump_trace:
            return

        now = time.monotonic()
        interval = float(getattr(self, "debug_o6_publish_rate_interval", 1.0) or 1.0)
        if interval <= 0:
            interval = 1.0

        if getattr(self, "debug_o6_publish_rate_start_time", None) is None:
            self.debug_o6_publish_rate_start_time = now
            self.debug_o6_publish_rate_last_time = now
            self.debug_o6_publish_rate_total_count = 0
            self.debug_o6_publish_rate_window_count = 0

        self.debug_o6_publish_rate_total_count += 1
        self.debug_o6_publish_rate_window_count += 1

        last_time = getattr(self, "debug_o6_publish_rate_last_time", now)
        elapsed = now - last_time
        if elapsed < interval:
            return

        window_frames = self.debug_o6_publish_rate_window_count
        total_elapsed = now - self.debug_o6_publish_rate_start_time
        fps = window_frames / elapsed if elapsed > 0 else 0.0
        avg_fps = (
            self.debug_o6_publish_rate_total_count / total_elapsed
            if total_elapsed > 0
            else 0.0
        )
        force04 = getattr(self, "debug_last_force04_r", None)
        force04_text = (
            "None"
            if not force04
            else "[" + ", ".join(f"{float(value):.2f}" for value in force04) + "]"
        )

        self.node.get_logger().info(
            "[O6右手发布帧率跟踪] "
            f"pub_count={getattr(self, 'pubprintcount', None)}, "
            f"window_frames={window_frames}, "
            f"total_frames={self.debug_o6_publish_rate_total_count}, "
            f"elapsed={elapsed:.3f}s, "
            f"fps={fps:.2f}Hz, "
            f"avg_fps={avg_fps:.2f}Hz, "
            f"force04={force04_text}"
        )
        self.debug_o6_publish_rate_last_time = now
        self.debug_o6_publish_rate_window_count = 0

    def linkerforce_init(self):
        # 从配置读取串口参数
        serial_config = self.baseconfig.get('serial', {})
        debug_config = self.baseconfig.get('debug', {})
        baudrates = serial_config.get('baudrates', [2000000, 1000000, 921600, 460800])
        exclude_ports = serial_config.get('exclude_ports', [])
        serial_debug = serial_config.get('serial_debug', False)
        linkerforce_packet_log_debug = debug_config.get('linkerforce_packet_log_debug', False)
        config_auto_scan = serial_config.get('auto_scan', False)
        
        # 自动扫描开关：命令行参数 > 配置文件 > 默认false
        auto_scan = self.cmd_auto_scan if self.cmd_auto_scan is not None else config_auto_scan
        
        saved_left = serial_config.get('left', {})
        saved_right = serial_config.get('right', {})
        
        # 确定候选端口列表
        if self.cmd_ports:
            candidate_ports = self.cmd_ports
            self.node.get_logger().info(f"使用命令行候选串口: {candidate_ports}")
        elif auto_scan:
            ports = serial.tools.list_ports.comports()
            candidate_ports = [
                port.device
                for port in ports
                if (
                    port.device not in exclude_ports
                    and (
                        port.device.startswith("/dev/ttyUSB")
                        or port.device.startswith("/dev/ttyACM")
                        or port.device.startswith("/dev/ttyXRUSB")
                        or port.device.startswith("/dev/ttyOBC")
                    )
                )
            ]
            self.node.get_logger().info(f"自动扫描候选串口: {candidate_ports}")
        else:
            candidate_ports = None
            self.node.get_logger().info(f"使用配置文件串口: 左手={saved_left.get('port')}, 右手={saved_right.get('port')}")
        
        # 确定波特率
        if self.cmd_baudrate:
            baudrates = [self.cmd_baudrate]
        
        self.node.get_logger().info(
            f"波特率组合: {baudrates}, 自动扫描={auto_scan}, "
            f"调试={serial_debug}, 报文日志={linkerforce_packet_log_debug}"
        )
        
        # 日志回调函数
        def serial_logger(level, msg):
            if level == 'error':
                self.node.get_logger().error(msg)
            elif level == 'warn':
                self.node.get_logger().warn(msg)
            elif level == 'debug':
                self.node.get_logger().debug(msg)
            else:
                self.node.get_logger().info(msg)
        
        # 如果提供了候选端口列表，从中自动检测左右手
        if candidate_ports:
            left_found, right_found = self._init_from_candidates(
                candidate_ports,
                baudrates,
                exclude_ports,
                serial_debug,
                serial_logger,
                linkerforce_packet_log_debug,
            )
        else:
            # 使用配置文件的预设端口
            left_found = right_found = False
            enabled_sides = getattr(self, "control_sides", CONTROL_TOPICS)
            if "left" in enabled_sides:
                self.force_reader_left = ForceSerialReader(
                    HandType.left,
                    excludelist=exclude_ports,
                    baudrates=baudrates,
                    isdebug=serial_debug,
                    logger=serial_logger,
                    log_position_packets=linkerforce_packet_log_debug,
                )
                left_found = self._init_hand(
                    self.force_reader_left,
                    'Left',
                    saved_left.get('port'),
                    saved_left.get('baudrate'),
                    '左手',
                    auto_scan
                )
            if "right" in enabled_sides:
                exclude_right = exclude_ports + ([self.leftport] if left_found else [])
                self.force_reader_right = ForceSerialReader(
                    HandType.right,
                    excludelist=exclude_right,
                    baudrates=baudrates,
                    isdebug=serial_debug,
                    logger=serial_logger,
                    log_position_packets=linkerforce_packet_log_debug,
                )
                right_found = self._init_hand(
                    self.force_reader_right,
                    'Right',
                    saved_right.get('port') if saved_right.get('port') not in exclude_right else None,
                    saved_right.get('baudrate'),
                    '右手',
                    auto_scan
                )

        # 保存检测到的串口配置
        if (left_found or right_found) and self._calibration_file() == TMP_FILE_PATH:
            self._save_serial_to_config(left_found, right_found)
        
        time.sleep(1)

        # 标定流程
        if self.calibration is True:
            self.calibration = "auto_calibrate"
            self.node.get_logger().info("强制标定模式：将进行自动标定")
        else:
            if self._load_from_tmp() is True:
                self.node.get_logger().info("已加载缓存标定数据，跳过标定流程")
                self.calibration = -1
                self._initialize_ready_mappers()
            else:
                self.calibration = "auto_calibrate"
                self.node.get_logger().info("未找到有效缓存，将进行自动标定")
    
    def _init_from_candidates(
        self,
        candidate_ports,
        baudrates,
        exclude_ports,
        serial_debug,
        serial_logger,
        linkerforce_packet_log_debug=False,
    ):
        """从候选端口列表中自动检测并初始化左右手"""
        left_found = False
        right_found = False
        detected_ports = {}
        
        for port in candidate_ports:
            if port in exclude_ports:
                continue
            
            # 检查端口是否存在
            if not os.path.exists(port):
                self.node.get_logger().warn(f"端口不存在: {port}")
                continue
            
            self.node.get_logger().info(f"检测候选端口: {port}")
            
            temp_reader = ForceSerialReader(
                HandType.left,
                excludelist=[],
                baudrates=baudrates,
                isdebug=serial_debug,
                logger=serial_logger,
                log_position_packets=linkerforce_packet_log_debug,
            )
            
            detected = False
            for baudrate in baudrates:
                try:
                    if temp_reader.openserial(port=port, baudrate=baudrate):
                        if temp_reader.query_version_sync(log_version_hint=False):
                            detected_ports[port] = (
                                temp_reader.handtype,
                                baudrate,
                                temp_reader.version,
                                getattr(temp_reader, "product_version", None),
                            )
                            self.node.get_logger().info(f"检测到 {port}: {temp_reader.handtype} @ {baudrate}")
                            detected = True

                        if detected:
                            break
                except Exception as e:
                    self.node.get_logger().debug(f"端口 {port} @ {baudrate} 检测失败: {e}")
                finally:
                    temp_reader.stop()
            
            if not detected:
                self.node.get_logger().warn(f"端口 {port} 未能识别设备类型")
        
        # 根据检测到的手型初始化
        enabled_sides = getattr(self, "control_sides", CONTROL_TOPICS)
        for port, (handtype, baudrate, version, product_version) in detected_ports.items():
            if handtype == 'Left' and not left_found and "left" in enabled_sides:
                self.force_reader_left = ForceSerialReader(
                    HandType.left,
                    excludelist=exclude_ports,
                    baudrates=baudrates,
                    isdebug=serial_debug,
                    logger=serial_logger,
                    log_position_packets=linkerforce_packet_log_debug,
                )
                if self.force_reader_left.openserial(port=port, baudrate=baudrate):
                    self.force_reader_left.handtype = handtype
                    self.force_reader_left.version = version
                    self.force_reader_left.product_version = product_version
                    self.force_reader_left.start()
                    self._write_reader_packet(self.force_reader_left, self.force_reader_left.pack_01_data())
                    self.leftport = port
                    self.leftbaudrate = baudrate
                    left_found = True
                    self.node.get_logger().info(f"左手已连接: {port} @ {baudrate}, 版本 {version}")
                    self._apply_reader_product_config(self.lefthand, self.force_reader_left)
                    self._log_glove_version("左手", self.force_reader_left)
                    
            elif handtype == 'Right' and not right_found and "right" in enabled_sides:
                self.force_reader_right = ForceSerialReader(
                    HandType.right,
                    excludelist=exclude_ports + ([self.leftport] if left_found else []),
                    baudrates=baudrates,
                    isdebug=serial_debug,
                    logger=serial_logger,
                    log_position_packets=linkerforce_packet_log_debug,
                )
                if self.force_reader_right.openserial(port=port, baudrate=baudrate):
                    self.force_reader_right.handtype = handtype
                    self.force_reader_right.version = version
                    self.force_reader_right.product_version = product_version
                    self.force_reader_right.start()
                    self._write_reader_packet(self.force_reader_right, self.force_reader_right.pack_01_data())
                    self.rightport = port
                    self.rightbaudrate = baudrate
                    right_found = True
                    self.node.get_logger().info(f"右手已连接: {port} @ {baudrate}, 版本 {version}")
                    self._apply_reader_product_config(self.righthand, self.force_reader_right)
                    self._log_glove_version("右手", self.force_reader_right)
        
        # 初始化未找到的 reader（占位）
        if not left_found:
            if "left" in enabled_sides:
                self.node.get_logger().error("未找到左手力反馈手套")
            self.force_reader_left = None
        if not right_found:
            if "right" in enabled_sides:
                self.node.get_logger().error("未找到右手力反馈手套")
            self.force_reader_right = None
        
        return left_found, right_found
    
    def _init_hand(self, reader, hand_type, saved_port, saved_baudrate, hand_name, auto_scan=False):
        """初始化单个手的串口连接"""
        found = False
        
        # 尝试预设串口
        if saved_port and saved_baudrate:
            self.node.get_logger().info(f"尝试预设{hand_name}串口: {saved_port}")
            try:
                if reader.openserial(port=saved_port, baudrate=int(saved_baudrate)):
                    if reader.query_version_sync() and reader.handtype == hand_type:
                        reader.start()
                        self.node.get_logger().info(f"预设{hand_name}串口有效, 版本{reader.version}")
                        if hand_type == 'Left':
                            self.leftport = saved_port
                            self.leftbaudrate = int(saved_baudrate)
                            self._apply_reader_product_config(self.lefthand, reader)
                            self._log_glove_version("左手", reader)
                        else:
                            self.rightport = saved_port
                            self.rightbaudrate = int(saved_baudrate)
                            self._apply_reader_product_config(self.righthand, reader)
                            self._log_glove_version("右手", reader)
                        found = True
                    else:
                        reader.stop()
                        self.node.get_logger().warn(f"预设{hand_name}串口类型不匹配")
            except Exception as e:
                self.node.get_logger().warn(f"预设{hand_name}串口无效: {e}")
        
        # 预设无效，根据 auto_scan 决定是否搜索设备
        if not found:
            if auto_scan:
                self.node.get_logger().info(f"搜索{hand_name}力反馈手套...")
                port, baudrate, errorcode = reader.find_valid_ports(timeout=0.001)
                if port:
                    if reader.openserial(port=port, baudrate=baudrate):
                        if reader.query_version_sync() and reader.handtype == hand_type:
                            reader.start()
                            self.node.get_logger().info(f"已搜索到{hand_name}力反馈手套, 版本{reader.version}")
                            if hand_type == 'Left':
                                self.leftport = port
                                self.leftbaudrate = baudrate
                                self._apply_reader_product_config(self.lefthand, reader)
                                self._log_glove_version("左手", reader)
                            else:
                                self.rightport = port
                                self.rightbaudrate = baudrate
                                self._apply_reader_product_config(self.righthand, reader)
                                self._log_glove_version("右手", reader)
                            found = True
                        else:
                            reader.stop()
                            self.node.get_logger().warn(f"{hand_name}无法正常识别")
                else:
                    self.node.get_logger().warn(f"未搜索到{hand_name}力反馈手套")
            else:
                self.node.get_logger().warn(f"{hand_name}串口未连接（自动扫描已禁用）")
        
        return found
    
    def _save_serial_to_config(self, left_found, right_found):
        """保存检测到的串口配置到 base_config.yml"""
        config_path = Path(__file__).parent.parent.parent / "config" / "base_config.yml"
        try:
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f)
            
            if 'serial' not in config:
                config['serial'] = {}
            if 'left' not in config['serial']:
                config['serial']['left'] = {}
            if 'right' not in config['serial']:
                config['serial']['right'] = {}
            
            if left_found:
                config['serial']['left']['port'] = self.leftport
                config['serial']['left']['baudrate'] = self.leftbaudrate
            if right_found:
                config['serial']['right']['port'] = self.rightport
                config['serial']['right']['baudrate'] = self.rightbaudrate
            
            with open(config_path, 'w') as f:
                yaml.dump(config, f, default_flow_style=False)
            
            self.node.get_logger().info(f"串口配置已保存: 左手={self.leftport}, 右手={self.rightport}")
        except Exception as e:
            self.node.get_logger().error(f"保存串口配置失败: {e}")
          
    def _g20_side(self, side):
        model = self._resolve_robot_name_for_cache(side)
        return getattr(model, "name", model) == "g20"

    def _g20_product(self, side):
        hand = getattr(self, f"{side}hand")
        return [hand.product_family, hand.glove_version, hand.product_type]

    def _update_hand_for_publish(self, side, positions):
        hand = getattr(self, f"{side}hand")
        if not self._g20_side(side):
            hand.joint_update(positions)
            return True

        reader = getattr(self, f"force_reader_{side}")
        session = getattr(self, f"_g20_calibration_session_{side}", None)
        state = "完整映射未就绪，请重新标定"
        ready = False
        if session is not None and self._is_reader_connected(side):
            current_session, _, received_at, latest = reader.get_position_snapshot()
            if current_session != session:
                state = "手套连接已变化，请重新标定"
            elif received_at is None or time.monotonic() - received_at > 0.5:
                state = "等待有效手套位置帧"
            else:
                try:
                    ready = hand.joint_update(positions if self.force_glove_pose else latest, require_full_mapping=True)
                except (TypeError, ValueError, IndexError, KeyError) as exc:
                    state = f"完整映射失败：{exc}"
                if ready:
                    state = "完整映射就绪 · 20 路"
        state_attr = f"_g20_publish_state_{side}"
        if getattr(self, state_attr, None) != state:
            setattr(self, state_attr, state)
            log = self.node.get_logger()
            source = getattr(self, f"_g20_calibration_source_{side}", "无可用标定")
            publisher = getattr(self, f"publisher_{side[0]}")
            topic = getattr(publisher, "topic_name", f"/cb_{side}_hand_control_cmd")
            message = f"G20 {side} · {hand.product_family} · {source} · {state} · {topic}"
            if ready:
                log.info(message)
            else:
                log.warn(message)
        return ready

    def process_callback(self):
        if not self.runing:
            return

        self.pubprintcount += 1
        
        left_valid = self.force_reader_left and self.force_reader_left.handtype == 'Left'
        right_valid = self.force_reader_right and self.force_reader_right.handtype == 'Right'
        
        warn_interval = 150
        
        if not left_valid and not right_valid and not self.force_glove_pose:
            if self.pubprintcount % warn_interval == 1:
                self.node.get_logger().warn("设备未连接: 左手套(未连接), 右手套(未连接)")
            return
        
        if left_valid and self.publisher_r is not None and not right_valid and not self.force_glove_pose:
            if self.pubprintcount % warn_interval == 1:
                self.node.get_logger().warn("设备未连接: 右手套(未连接)")
        elif right_valid and self.publisher_l is not None and not left_valid and not self.force_glove_pose:
            if self.pubprintcount % warn_interval == 1:
                self.node.get_logger().warn("设备未连接: 左手套(未连接)")
        

        if self.publisher_l is not None and (left_valid or self.force_glove_pose):
            if self.force_glove_pose:
                left_positions = self._get_forced_positions(self.force_glove_pose, 'left')
                if left_positions is None:
                    if left_valid:
                        left_positions = copy.deepcopy(self.force_reader_left.poslist)
                        self.node.get_logger().warn(f"强制姿态 {self.force_glove_pose} 数据不存在，使用实际数据")
                    else:
                        self.node.get_logger().warn(f"强制姿态 {self.force_glove_pose} 数据不存在且无设备")
            else:
                left_positions = copy.deepcopy(self.force_reader_left.poslist)
            
            if left_positions is not None and self._update_hand_for_publish("left", left_positions):
                self.lefthand.speed_update()
                left_motor_positions = self._apply_motor_output_runtime_limits(
                    "left",
                    self.lefthand.g_jointpositions,
                )
                if self.lefthandpubprint and self.pubprintcount % 5 == 0:
                    print(f"左手位置: {left_motor_positions}")
                msg_l = JointState()
                msg_l.header.stamp = self.node.get_clock().now().to_msg()
                msg_l.name = self._joint_names_for(self.lefthand)
                msg_l.position = [float(num) for num in left_motor_positions]
                self._trace_endpoint_motor_jump(
                    "left",
                    left_positions,
                    msg_l.position,
                )
                self.publisher_l.publish(msg_l)

                if self.isdebugpub:
                    msg_debug_l = Float32MultiArray()
                    msg_debug_l.data = [float(num) for num in self.lefthand.multi_state_mapper.debug_value]
                    self.publisher_hand_debugdata_l.publish(msg_debug_l)

        if self.publisher_r is not None and (right_valid or self.force_glove_pose):
            if self.force_glove_pose:
                right_positions = self._get_forced_positions(self.force_glove_pose, 'right')
                if right_positions is None:
                    if right_valid:
                        right_positions = copy.deepcopy(self.force_reader_right.poslist)
                        self.node.get_logger().warn(f"强制姿态 {self.force_glove_pose} 数据不存在，使用实际数据")
                    else:
                        self.node.get_logger().warn(f"强制姿态 {self.force_glove_pose} 数据不存在且无设备")
                        return
            else:
                right_positions = copy.deepcopy(self.force_reader_right.poslist)

            o6_pinky_raw_jump_trace = self._capture_o6_right_pinky_raw_jump(
                right_positions,
                left_valid=left_valid,
                right_valid=right_valid,
            )
            if self._update_hand_for_publish("right", right_positions):
                self.righthand.speed_update()
                right_motor_positions = self._apply_motor_output_runtime_limits(
                    "right",
                    self.righthand.g_jointpositions,
                )
                if self.righthandpubprint and self.pubprintcount % 5 == 0:
                    print(f"右手位置: {right_motor_positions}")
                # print( self.debug_last_force04_r )
                msg_r = JointState()
                msg_r.header.stamp = self.node.get_clock().now().to_msg()
                msg_r.name = self._joint_names_for(self.righthand)
                msg_r.position = [float(num) for num in right_motor_positions]
                # msg_r.velocity = [float(num) for num in self.righthand.g_jointvelocity]
                self._trace_endpoint_motor_jump(
                    "right",
                    right_positions,
                    msg_r.position,
                )
                self._trace_o6_right_publish_frame_rate(o6_pinky_raw_jump_trace)

                self.publisher_r.publish(msg_r)

                if self.isdebugpub:
                    msg_debug_r = Float32MultiArray()
                    msg_debug_r.data = [float(num) for num in self.righthand.multi_state_mapper.debug_value]

                    self.publisher_hand_debugdata_r.publish(msg_debug_r)

        self.pubprintcount += 1

    def _joint_names_for(self, hand):
        positions = getattr(hand, "g_jointpositions", [])
        topic_joint_names = getattr(hand, "topic_joint_names", None)
        if topic_joint_names and len(topic_joint_names) == len(positions):
            return list(topic_joint_names)
        return [f'joint{i + 1}' for i in range(len(positions))]

    def _get_motor_output_frame_rate(self):
        motor_output_config = self.baseconfig.get('motor_output', {})
        frame_rate = motor_output_config.get(
            'frame_rate',
            DEFAULT_MOTOR_OUTPUT_FRAME_RATE,
        )
        try:
            frame_rate = float(frame_rate)
        except (TypeError, ValueError):
            return DEFAULT_MOTOR_OUTPUT_FRAME_RATE

        if not math.isfinite(frame_rate) or frame_rate <= 0:
            return DEFAULT_MOTOR_OUTPUT_FRAME_RATE
        return frame_rate

    def _load_motor_output_runtime_limits(self, robot_name):
        config_module_name = MOTOR_OUTPUT_RUNTIME_CONFIG_MODULES.get(robot_name)
        if not config_module_name:
            return []

        try:
            module = importlib.import_module(
                f".config.lffg1.{config_module_name}",
                package=__package__,
            )
        except ImportError:
            return []

        motor_constraints = getattr(module, "MOTOR_CONSTRAINTS", {})
        left_constraints = motor_constraints.get("left", [])
        right_constraints = motor_constraints.get("right", [])
        if len(left_constraints) != len(right_constraints):
            return []

        motor_count = len(left_constraints)
        motor_output_config = getattr(self, "baseconfig", {}).get("motor_output", {})
        runtime_limit = motor_output_config.get(
            "OUTPUT_RUNTIME_LIMITS",
            {"max_runtime_ms": DEFAULT_OUTPUT_RUNTIME_LIMIT_MS},
        )
        if isinstance(runtime_limit, dict):
            max_runtime_ms = runtime_limit.get("max_runtime_ms", 0.0)
        else:
            max_runtime_ms = runtime_limit

        try:
            max_runtime_ms = float(max_runtime_ms)
        except (TypeError, ValueError):
            max_runtime_ms = 0.0

        if (
            motor_count <= 0
            or not math.isfinite(max_runtime_ms)
            or max_runtime_ms <= 0
        ):
            return []

        return [{"max_runtime_ms": max_runtime_ms} for _ in range(motor_count)]

    def _apply_motor_output_runtime_limits(self, hand_type, motor_positions):
        if hand_type == "left":
            limits = getattr(self, "motor_output_runtime_limits_l", [])
            last_attr = "last_limited_motor_l"
            state_attr = "motor_output_filter_state_l"
            hand_label = "left"
        elif hand_type == "right":
            limits = getattr(self, "motor_output_runtime_limits_r", [])
            last_attr = "last_limited_motor_r"
            state_attr = "motor_output_filter_state_r"
            hand_label = "right"
        else:
            return [float(value) for value in motor_positions]

        current = [float(value) for value in motor_positions]
        previous = getattr(self, last_attr, None)
        state = self._ensure_motor_output_filter_state(state_attr, len(current))

        if previous is None:
            setattr(self, last_attr, current.copy())
            self._reset_motor_output_filter_state(state)
            return current

        if not limits or len(previous) != len(current):
            setattr(self, last_attr, current.copy())
            self._reset_motor_output_filter_state(state)
            return current

        frame_rate = getattr(
            self,
            "motor_output_frame_rate",
            DEFAULT_MOTOR_OUTPUT_FRAME_RATE,
        )
        if not math.isfinite(frame_rate) or frame_rate <= 0:
            frame_rate = DEFAULT_MOTOR_OUTPUT_FRAME_RATE

        limited = []
        frame_interval_ms = 1000.0 / frame_rate
        for index, value in enumerate(current):
            previous_value = previous[index]
            limit_config = limits[index] if index < len(limits) else None
            mode = state["mode"][index]
            direction = state["direction"][index]
            limited_value = value
            reason = None

            if isinstance(limit_config, dict):
                max_runtime_ms = limit_config.get("max_runtime_ms", 0.0)
            else:
                max_runtime_ms = limit_config

            try:
                max_runtime_ms = float(max_runtime_ms)
            except (TypeError, ValueError):
                max_runtime_ms = 0.0

            if max_runtime_ms > 0:
                max_delta = (
                    DEFAULT_MOTOR_OUTPUT_TRAVEL_RANGE
                    * frame_interval_ms
                    / max_runtime_ms
                )
                delta = value - previous_value

                if mode == "stable":
                    if abs(delta) > max_delta:
                        state["mode"][index] = "pending"
                        state["direction"][index] = 1 if delta > 0 else -1
                        limited_value = previous_value
                        reason = "pending"
                    else:
                        limited_value = self._limit_step(previous_value, value, max_delta)
                        reason = "slew"

                elif mode == "pending":
                    if abs(delta) <= max_delta:
                        state["mode"][index] = "stable"
                        state["direction"][index] = 0
                        limited_value = self._limit_step(previous_value, value, max_delta)
                        reason = "pulse_recovered"
                    elif (delta > 0 and direction > 0) or (delta < 0 and direction < 0):
                        state["mode"][index] = "tracking"
                        limited_value = self._limit_step(previous_value, value, max_delta)
                        reason = "confirm"
                    else:
                        state["mode"][index] = "pending"
                        state["direction"][index] = 1 if delta > 0 else -1
                        limited_value = previous_value
                        reason = "recheck"

                else:  # tracking
                    if abs(delta) <= max_delta:
                        state["mode"][index] = "stable"
                        state["direction"][index] = 0
                        limited_value = value
                        reason = "settled"
                    elif (delta > 0 and direction > 0) or (delta < 0 and direction < 0):
                        limited_value = self._limit_step(previous_value, value, max_delta)
                        reason = "tracking"
                    else:
                        state["mode"][index] = "pending"
                        state["direction"][index] = 1 if delta > 0 else -1
                        limited_value = previous_value
                        reason = "recheck"

                if limited_value != value:
                    self._log_motor_output_limit_cutoff(
                        hand_label,
                        index,
                        previous_value,
                        value,
                        limited_value,
                        max_delta,
                        max_runtime_ms,
                        frame_rate,
                        reason,
                    )

            limited.append(limited_value)

        setattr(self, last_attr, limited.copy())
        return limited

    def _ensure_motor_output_filter_state(self, state_attr, length):
        state = getattr(self, state_attr, None)
        if (
            state is None
            or len(state.get("mode", [])) != length
            or len(state.get("direction", [])) != length
        ):
            state = {
                "mode": ["stable"] * length,
                "direction": [0] * length,
            }
            setattr(self, state_attr, state)
        return state

    @staticmethod
    def _reset_motor_output_filter_state(state):
        for index in range(len(state.get("mode", []))):
            state["mode"][index] = "stable"
            state["direction"][index] = 0

    @staticmethod
    def _limit_step(previous_value, target_value, max_delta):
        if abs(target_value - previous_value) <= max_delta:
            return target_value
        stepped = previous_value + (max_delta if target_value > previous_value else -max_delta)
        return float(int(round(stepped)))

    def _log_motor_output_limit_cutoff(
        self,
        hand_label,
        motor_index,
        previous_value,
        current_value,
        limited_value,
        max_delta,
        max_runtime_ms,
        frame_rate,
        reason=None,
    ):
        if not getattr(self, "motor_output_limit_debug", False):
            return

        message = (
            f"timestamp={datetime.now().isoformat(timespec='milliseconds')} "
            "event=motor_output_limit "
            f"hand={hand_label}, motor={motor_index}, "
            f"previous={previous_value:.3f}, current={current_value:.3f}, "
            f"limited={limited_value:.3f}, max_delta={max_delta:.3f}, "
            f"max_runtime_ms={max_runtime_ms:.3f}, frame_rate={frame_rate:.3f}"
        )
        if reason:
            message += f", reason={reason}"
        try:
            MOTOR_OUTPUT_LIMIT_LOG_FILE_PATH.parent.mkdir(parents=True, exist_ok=True)
            with MOTOR_OUTPUT_LIMIT_LOG_FILE_PATH.open("a", encoding="utf-8") as file:
                file.write(message + "\n")
        except OSError:
            return

    def _calculate_weighted_average(self, data_list):
        """
        计算加权平均值，后面的数据权重更高
        
        Args:
            data_list: 包含多帧数据的列表，每帧是21个关节值的列表
            
        Returns:
            加权平均后的21个关节值列表
        """
        if not data_list:
            return [0.0] * 21
        
        n = len(data_list)
        if n == 1:
            return data_list[0]
        
        # 生成权重：后面的数据权重更高
        weights = np.array([i + 1 for i in range(n)], dtype=float)
        weights = weights / weights.sum()
        
        # 转换为numpy数组进行计算
        data_array = np.array(data_list)
        
        # 加权平均
        weighted_avg = np.average(data_array, axis=0, weights=weights)
        
        return weighted_avg.tolist()

    def _check_stability(self, window_size=20, threshold=0.05):
        """
        检测手势稳定性
        
        Args:
            window_size: 检测窗口大小（帧数）
            threshold: 稳定性阈值（关节角度方差）
            
        Returns:
            (is_stable, variance): 是否稳定，当前方差
        """
        if len(self.calibration_data_left) < window_size:
            return False, 1.0
        
        recent_left = self.calibration_data_left[-window_size:]
        recent_right = self.calibration_data_right[-window_size:]
        
        var_left = np.var(recent_left, axis=0).mean()
        var_right = np.var(recent_right, axis=0).mean()
        
        is_stable = var_left < threshold and var_right < threshold
        return is_stable, max(var_left, var_right)

    def _calibration_stability_details(self, samples, tracked_joints):
        data = np.asarray(samples, dtype=float)
        indices = list(tracked_joints)
        if (data.ndim != 2 or data.shape[0] == 0 or data.shape[1] != 21
                or not np.isfinite(data).all() or not indices
                or any(isinstance(j, bool) or not isinstance(j, (int, np.integer))
                       or not 0 <= j < 21 for j in indices)):
            raise ValueError("Calibration requires finite 21-channel samples and valid tracked indices")
        selected = data[:, indices]
        variances = np.var(selected, axis=0)
        drifts = np.abs(selected[-1] - selected[0])
        return {
            "variance": float(variances.max()), "drift": float(drifts.max()),
            "variance_joint": indices[int(variances.argmax())],
            "drift_joint": indices[int(drifts.argmax())],
            "channels": {joint: {"variance": float(v), "drift": float(d)}
                         for joint, v, d in zip(indices, variances, drifts)},
        }

    def _calibration_stability_metrics(self, samples, tracked_joints):
        details = self._calibration_stability_details(samples, tracked_joints)
        return details["variance"], details["drift"]

    @staticmethod
    def _calibration_mapping_signature(hand, reader):
        mapper = hand.multi_state_mapper
        return copy.deepcopy((
            getattr(hand, "product_family", None), getattr(hand, "glove_version", None),
            getattr(hand, "product_type", None), getattr(hand, "product_config_module", None).__name__
            if getattr(hand, "product_config_module", None) else None,
            getattr(reader, "version", None), getattr(reader, "product_version", None),
            getattr(hand, "_product_config_generation", 0),
            mapper.finger_configs, mapper.mapping_order,
            getattr(mapper, "dynamic_weight_configs", {}),
        ))

    def _log_calibration_checklist(self, side, hand, tracked_joints, pose_name=None, total_joints=21):
        node = getattr(self, "node", None)
        if node is None or not hasattr(node, "get_logger"):
            return

        log_debug = getattr(node.get_logger(), "debug", None)
        if not callable(log_debug):
            return

        config = normalize_calibration_filter_config(
            getattr(hand, "calibration_filter_config", None)
        )
        labels = config.get("joint_labels", {})
        skipped_joints = get_calibration_skipped_joint_indices(
            hand,
            pose=pose_name,
            total_joints=total_joints,
        )
        tracked_desc = ", ".join(
            f"{idx}:{labels.get(idx, idx)}" for idx in tracked_joints
        )
        skipped_desc = ", ".join(
            f"{idx}:{labels.get(idx, idx)}" for idx in skipped_joints
        ) or "无"

        pose_desc = pose_name or "default"
        module = getattr(hand, "product_config_module", None)
        log_debug(
            f"LinkerForce标定抖动检测清单: hand={side}, pose={pose_desc}, "
            f"family={getattr(hand, 'product_family', 'unknown')}, "
            f"version={getattr(hand, 'glove_version', 'unknown')}, "
            f"config={getattr(module, '__name__', 'runtime mapper')}, "
            f"tracked_count={len(tracked_joints)}, tracked=[{tracked_desc}], "
            f"skipped=[{skipped_desc}]; 检测通道由正权重自动生成，旧手工清单不参与选择"
        )
        log_debug(f"LinkerForce标定检测来源: {get_hand_calibration_checklist(hand)['sources']}")

    def _is_reader_connected(self, hand):
        reader = getattr(self, f"force_reader_{hand}", None)
        expected_handtype = "Left" if hand == "left" else "Right"
        return reader is not None and getattr(reader, "handtype", None) == expected_handtype

    def _has_complete_calibration(self, hand):
        return (
            getattr(hand, "calibrationoriginal", None) is not None
            and getattr(hand, "calibrationopose", None) is not None
            and getattr(hand, "calibrationfistpose", None) is not None
        )

    def _initialize_ready_mappers(self, source="现场缓存"):
        for side, label in (("right", "右"), ("left", "左")):
            hand = getattr(self, f"{side}hand")
            if self._g20_side(side):
                reader = getattr(self, f"force_reader_{side}", None)
                ready = (
                    self._is_reader_connected(side)
                    and hand.initialize_mapper()
                    and math.dist(hand.calibrationoriginal, hand.calibrationfistpose) > CALIBRATION_MIN_POSE_DISTANCE
                )
                session = reader.get_position_snapshot()[0] if ready else None
                setattr(self, f"_g20_calibration_session_{side}", session)
                if ready:
                    setattr(self, f"_g20_calibration_source_{side}", source)
            elif self._has_complete_calibration(hand):
                hand.initialize_mapper()
            elif self._is_reader_connected(side):
                self.node.get_logger().warn(f"{label}手标定数据不完整，跳过{label}手映射器初始化")

    def _calibration_with_progress(self, stability_window=30, stability_threshold=0.03, pose_name=None):
        """Collect full glove frames during one shared, continuously stable interval."""
        self.calibration_data_left = []
        self.calibration_data_right = []

        def fail(reason):
            logger = getattr(getattr(self, "node", None), "get_logger", lambda: None)()
            if logger is not None:
                logger.error(f"标定采集失败: {reason}")
            else:
                print(f"标定采集失败: {reason}")
            return False

        participants = [side for side in ("left", "right") if self._is_reader_connected(side)]
        if not participants:
            return fail("没有可用的手套数据")
        if stability_window < 1 or not math.isfinite(stability_threshold) or stability_threshold <= 0:
            return fail("稳定窗口和阈值必须为正数")
        pose_name = pose_name or getattr(self, "_current_calibration_pose", None)
        readers, hands, tracked, signatures, sessions = {}, {}, {}, {}, {}
        try:
            for side in participants:
                readers[side] = getattr(self, f"force_reader_{side}")
                hands[side] = getattr(self, f"{side}hand")
                tracked[side] = get_calibration_joint_indices(hands[side], pose=pose_name)
                signatures[side] = self._calibration_mapping_signature(hands[side], readers[side])
                sessions[side] = readers[side].get_position_snapshot()[0]
                self._log_calibration_checklist(side, hands[side], tracked[side], pose_name=pose_name)
        except (ValueError, AttributeError, TypeError) as error:
            return fail(f"配置无效: {error}")

        buffers = {side: [] for side in participants}
        consumed = {side: 0 for side in participants}
        samples = []
        stable_start = None
        started = time.monotonic()
        variance_threshold = stability_threshold
        drift_threshold = math.radians(5.0)
        target_stable_duration = 5.0

        with tqdm(total=target_stable_duration, desc="标定：等待手套数据",
                  bar_format="{desc} |{bar}|") as pbar:
            last_display = -math.inf

            def show_progress(message, elapsed=0.0):
                nonlocal last_display
                now = time.monotonic()
                if elapsed >= target_stable_duration or now - last_display >= 0.1:
                    pbar.n = elapsed
                    pbar.set_description_str(f"标定：{message}")
                    last_display = now

            while True:
                now = time.monotonic()
                snapshots = {}
                for side in participants:
                    reader = readers[side]
                    if not self._is_reader_connected(side):
                        return fail(f"{side} 手套断连或身份改变，请重新开始标定")
                    if signatures[side] != self._calibration_mapping_signature(hands[side], reader):
                        return fail(f"{side} 产品/映射配置改变，请重新开始标定")
                    session, sequence, received_at, positions = reader.get_position_snapshot()
                    if session != sessions[side]:
                        return fail(f"{side} 位置会话重置，请重新开始标定")
                    frame_now = time.monotonic()
                    if received_at is None:
                        if frame_now - started >= 0.5:
                            return fail(f"{side} 超过 0.5s 未收到有效位置帧")
                    elif (not math.isfinite(received_at) or received_at > frame_now + 1e-6
                          or frame_now - received_at > 0.5):
                        return fail(f"{side} 有效位置帧已过期（0.5s），请检查连接")
                    if sequence < consumed[side]:
                        return fail(f"{side} 位置会话重置，请重新开始标定")
                    snapshots[side] = (sequence, received_at, positions)

                # Never append the faster side's old counterpart or finish on cached frames.
                if any(stamp is None or seq <= consumed[side]
                       for side, (seq, stamp, _) in snapshots.items()):
                    show_progress("等待手套数据")
                    time.sleep(1.0 / 30)
                    continue

                for side, (sequence, _, positions) in snapshots.items():
                    try:
                        self._calibration_stability_metrics([positions], tracked[side])
                    except (ValueError, TypeError) as error:
                        return fail(f"{side} 位置帧无效: {error}")
                    consumed[side] = sequence
                    buffers[side].append(list(positions))
                    if len(buffers[side]) > stability_window:
                        buffers[side].pop(0)
                count = min(len(buffer) for buffer in buffers.values())
                if count < stability_window:
                    show_progress("等待手套数据")
                    time.sleep(1.0 / 30)
                    continue

                now = time.monotonic()
                details = {side: self._calibration_stability_details(buffers[side], tracked[side])
                           for side in participants}
                stable = all(d["variance"] < variance_threshold and d["drift"] < drift_threshold
                             for d in details.values())
                if stable:
                    if stable_start is None:
                        stable_start = now
                    samples.append({side: list(snapshots[side][2]) for side in participants})
                    duration = now - stable_start
                    if duration >= target_stable_duration:
                        show_progress("完成", target_stable_duration)
                        for side in participants:
                            setattr(self, f"calibration_data_{side}", [sample[side] for sample in samples])
                        return True
                    remaining = math.ceil(target_stable_duration - duration)
                    show_progress(f"保持姿势 · 剩余 {remaining} 秒", duration)
                else:
                    stable_start = None
                    samples.clear()
                    show_progress("请稳住手势")
                time.sleep(1.0 / 30)

    def run_calibration(self):
        """
        执行自动标定流程
        """
        # 检查手套连接状态
        left_valid = self._is_reader_connected("left")
        right_valid = self._is_reader_connected("right")
        
        if not left_valid and not right_valid:
            print(f"\n{Fore.RED}【标定失败】左右手套均未连接，请检查设备连接后重试{Fore.RESET}\n")
            self.calibration_in_progress = False
            return False
        
        def context():
            result = {}
            for side in ("left", "right"):
                if self._is_reader_connected(side):
                    reader, hand = getattr(self, f"force_reader_{side}"), getattr(self, f"{side}hand")
                    snapshot = getattr(reader, "get_position_snapshot", None)
                    result[side] = (id(reader), id(hand), snapshot()[0] if callable(snapshot) else None,
                        self._calibration_mapping_signature(hand, reader)
                        if getattr(hand, "multi_state_mapper", None) is not None else None)
            return result

        run_context = context()

        def collect_pose():
            if context() == run_context:
                result = self._calibration_with_progress(10)
                if result is False:
                    return False
                if context() == run_context:
                    return True
            self.calibration_data_left = []
            self.calibration_data_right = []
            self.node.get_logger().error("标定期间设备/映射配置改变，不能混合不同会话的姿态，请重新标定")
            return False

        self.calibration_in_progress = True
        
        # ===== 标定顺序 =====
        # show_fist_calibration=True : fist -> opose -> open
        # show_fist_calibration=False: opose -> open, fist 由延伸计算
        self.calibration_data_left = []
        self.calibration_data_right = []
        total_steps = 2 if not self.show_fist_calibration else 3
        if self.show_fist_calibration:
            # ===== 第一步：握拳标定 (对应0) =====
            self.calibration_data_left = []
            self.calibration_data_right = []
            print(f"{Fore.YELLOW}【标定 1/{total_steps}】请握拳{Fore.RESET}")

            self._current_calibration_pose = "fist"
            if not collect_pose():
                self.calibration_in_progress = False
                return False

            fist_ok = True
            if left_valid:
                if len(self.calibration_data_left) > 0:
                    self.lefthand.calibrationfistpose = self._calculate_weighted_average(self.calibration_data_left)
                else:
                    fist_ok = False
            if right_valid:
                if len(self.calibration_data_right) > 0:
                    self.righthand.calibrationfistpose = self._calculate_weighted_average(self.calibration_data_right)
                else:
                    fist_ok = False

            if not fist_ok:
                print(f"\n{Fore.RED}【标定失败】握拳数据采集失败{Fore.RESET}\n")
                self.calibration_in_progress = False
                return False

            # ===== 第二步：O型标定 (对应中间值) =====
            self.calibration_data_left = []
            self.calibration_data_right = []
            print(f"{Fore.MAGENTA}【标定 2/{total_steps}】请保持 O 型手势{Fore.RESET}")

            self._current_calibration_pose = "opose"
            if not collect_pose():
                self.calibration_in_progress = False
                return False

            opose_ok = True
            if left_valid:
                if len(self.calibration_data_left) > 0:
                    self.lefthand.calibrationopose = self._calculate_weighted_average(self.calibration_data_left)
                else:
                    opose_ok = False
            if right_valid:
                if len(self.calibration_data_right) > 0:
                    self.righthand.calibrationopose = self._calculate_weighted_average(self.calibration_data_right)
                else:
                    opose_ok = False

            if not opose_ok:
                print(f"\n{Fore.RED}【标定失败】O型手势数据采集失败{Fore.RESET}\n")
                self.calibration_in_progress = False
                return False

            # ===== 第三步：五指张开标定 (对应255) =====
            self.calibration_data_left = []
            self.calibration_data_right = []
            print(f"{Fore.GREEN}【标定 3/{total_steps}】请张开五指并保持{Fore.RESET}")

            self._current_calibration_pose = "original"
            if not collect_pose():
                self.calibration_in_progress = False
                return False

            open_ok = True
            if left_valid:
                if len(self.calibration_data_left) > 0:
                    self.lefthand.calibrationoriginal = self._calculate_weighted_average(self.calibration_data_left)
                else:
                    open_ok = False
            if right_valid:
                if len(self.calibration_data_right) > 0:
                    self.righthand.calibrationoriginal = self._calculate_weighted_average(self.calibration_data_right)
                else:
                    open_ok = False

            if not open_ok:
                print(f"\n{Fore.RED}【标定失败】五指张开数据采集失败{Fore.RESET}\n")
                self.calibration_in_progress = False
                return False
        else:
            # ===== 第一步：O型标定 (对应中间值) =====
            self.calibration_data_left = []
            self.calibration_data_right = []
            print(f"{Fore.MAGENTA}【标定 1/{total_steps}】请保持 O 型手势{Fore.RESET}")

            self._current_calibration_pose = "opose"
            if not collect_pose():
                self.calibration_in_progress = False
                return False

            opose_ok = True
            if left_valid:
                if len(self.calibration_data_left) > 0:
                    self.lefthand.calibrationopose = self._calculate_weighted_average(self.calibration_data_left)
                else:
                    opose_ok = False
            if right_valid:
                if len(self.calibration_data_right) > 0:
                    self.righthand.calibrationopose = self._calculate_weighted_average(self.calibration_data_right)
                else:
                    opose_ok = False

            if not opose_ok:
                print(f"\n{Fore.RED}【标定失败】O型手势数据采集失败{Fore.RESET}\n")
                self.calibration_in_progress = False
                return False

            # ===== 第二步：五指张开标定 (对应255) =====
            self.calibration_data_left = []
            self.calibration_data_right = []
            print(f"{Fore.GREEN}【标定 2/{total_steps}】请张开五指并保持{Fore.RESET}")

            self._current_calibration_pose = "original"
            if not collect_pose():
                self.calibration_in_progress = False
                return False

            open_ok = True
            if left_valid:
                if len(self.calibration_data_left) > 0:
                    self.lefthand.calibrationoriginal = self._calculate_weighted_average(self.calibration_data_left)
                else:
                    open_ok = False
            if right_valid:
                if len(self.calibration_data_right) > 0:
                    self.righthand.calibrationoriginal = self._calculate_weighted_average(self.calibration_data_right)
                else:
                    open_ok = False

            if not open_ok:
                print(f"\n{Fore.RED}【标定失败】五指张开数据采集失败{Fore.RESET}\n")
                self.calibration_in_progress = False
                return False

            self._calculate_fist_from_extension()
        self._apply_fixed_side_splay_calibration()
        # ===== 保存标定数据 =====
        if self._save_to_tmp():
            print(f"{Fore.GREEN}【标定完成】{'三个' if self.show_fist_calibration else '两个'}姿势数据已保存{Fore.RESET}")
        
        self.calibration_in_progress = False
        self._current_calibration_pose = None
        self._initialize_ready_mappers(source="本次标定")
        return True

    def _apply_fixed_side_splay_calibration(self):
        """新版手套四指侧摆使用固定锚点，其余通道保留采集值。"""
        for side, hand, reader, direction in (
            ("left", self.lefthand, self.force_reader_left, -1),
            ("right", self.righthand, self.force_reader_right, 1),
        ):
            if not self._is_reader_connected(side):
                continue
            version = parse_linkerforce_version(getattr(reader, "version", None))
            if version is None or not (3, 1, 3) <= version <= (3, 9, 9):
                continue

            poses = (hand.calibrationoriginal, hand.calibrationopose, hand.calibrationfistpose)
            if any(pose is None or len(pose) <= 17 for pose in poses):
                self.node.get_logger().warn(f"[固定侧摆标定] {side} 标定数据不完整，跳过固定值")
                continue

            for index, degrees in ((5, 10), (9, 0), (13, -10), (17, -10)):
                hand.calibrationoriginal[index] = 3.14 + direction * math.radians(degrees)
                hand.calibrationopose[index] = 3.14
                hand.calibrationfistpose[index] = 3.14
            self.node.get_logger().debug(
                f"[固定侧摆标定] {side} 固件 {reader.version}，通道 [5, 9, 13, 17] 已应用固定值"
            )

    def _calculate_fist_from_extension(self):
        """
        从 original 和 opose 延伸计算 fist 值
        fist = opose + (opose - original) * extend_ratio
        """
        ratio = self.fist_extend_ratio

        calculated = []
        for hand_label, hand in (("左手", self.lefthand), ("右手", self.righthand)):
            original = hand.calibrationoriginal
            opose = hand.calibrationopose
            if original is None or opose is None:
                continue

            length = min(len(original), len(opose))
            hand.calibrationfistpose = [
                opose[i] + (opose[i] - original[i]) * ratio
                for i in range(length)
            ]
            calculated.append(hand_label)

        if calculated:
            self.node.get_logger().debug(
                f"[自动计算] {','.join(calculated)}握拳值已从 O型延伸 {ratio*100:.0f}% 生成"
            )

    def _calibration_file(self):
        topics = tuple(
            getattr(getattr(self, f"publisher_{side[0]}", None), "topic_name", CONTROL_TOPICS[side])
            for side in getattr(self, "control_sides", CONTROL_TOPICS)
        )
        if topics == tuple(CONTROL_TOPICS.values()):
            return TMP_FILE_PATH
        key = control_topic_key(topics)[:16]
        return TMP_FILE_PATH.with_name(f"{TMP_FILE_PATH.stem}-{key}{TMP_FILE_PATH.suffix}")

    def _save_to_tmp(self):
        """
        保存标定数据到临时文件 (JSON格式，与ROS2一致)
        - jointangleoriginal: 五指张开 (对应电机255)
        - jointanglefist: 握拳 (对应电机0)
        """
        cache_path = self._calibration_file()
        # v2.8.6 版本添加标定差异检测
        def calculate_vector_difference(vec1, vec2):
                """计算两个向量之间的差异"""
                if not vec1 or not vec2:
                    return 0
                
                # 确保向量长度一致
                min_len = min(len(vec1), len(vec2))
                if min_len == 0:
                    return 0
                
                # 计算欧几里得距离作为差异度量
                squared_diff = 0
                for i in range(min_len):
                    squared_diff += (vec1[i] - vec2[i]) ** 2
                return math.sqrt(squared_diff)
            
        # 检查右手标定数据的差异
        right_diff_original_fist = calculate_vector_difference(
            self.righthand.calibrationoriginal, 
            self.righthand.calibrationfistpose
        )
        
        # 检查左手标定数据的差异
        left_diff_original_fist = calculate_vector_difference(
            self.lefthand.calibrationoriginal,
            self.lefthand.calibrationfistpose
        )   
        
        right_connected = self._is_reader_connected("right")
        left_connected = self._is_reader_connected("left")

        # 检查右手数据是否有效
        right_valid = False
        if right_connected:
            # 检查original和fistpose的差异
            if right_diff_original_fist > CALIBRATION_MIN_POSE_DISTANCE:
                right_valid = True
            else:
                self.node.get_logger().error("右手张手和握拳标定数据差异过小，可能未正确标定")
        
        # 检查左手数据是否有效
        left_valid = False
        if left_connected:
            # 检查original和fistpose的差异
            if left_diff_original_fist > CALIBRATION_MIN_POSE_DISTANCE:
                left_valid = True
            else:
                self.node.get_logger().error("左手张手和握拳标定数据差异过小，可能未正确标定")
        
        # 如果没有有效的新数据，直接返回不保存
        if not right_valid and not left_valid:
            self.node.get_logger().error("没有有效的标定数据差异，取消保存")
            return False

        robot_name_r = self._resolve_robot_name_for_cache("right")
        robot_name_l = self._resolve_robot_name_for_cache("left")
        data = {
            "timestamp": datetime.now().isoformat(),
            "robotname_r": getattr(robot_name_r, "name", str(robot_name_r)),
            "robotname_l": getattr(robot_name_l, "name", str(robot_name_l)),
            "jointangleoriginal_r": self.righthand.calibrationoriginal,
            "jointangleoriginal_l": self.lefthand.calibrationoriginal,
            "jointanglefist_r": self.righthand.calibrationfistpose,
            "jointanglefist_l": self.lefthand.calibrationfistpose,
            "jointangleopose_r": self.righthand.calibrationopose,
            "jointangleopose_l": self.lefthand.calibrationopose
        }

        for side, valid in (("right", right_valid), ("left", left_valid)):
            if valid and self._g20_side(side):
                data[f"g20_product_{side}"] = self._g20_product(side)

        try:
            cache_path.parent.mkdir(parents=True, exist_ok=True)
            if cache_path.exists():
                content = cache_path.read_text()
                historydata = json.loads(content)
                for side, label, valid in (("right", "右", right_valid), ("left", "左", left_valid)):
                    if valid:
                        continue
                    suffix = side[0]
                    hand = getattr(self, f"{side}hand")
                    if self._g20_side(side):
                        product_key = f"g20_product_{side}"
                        if historydata.get(f"robotname_{suffix}") != "g20" or not historydata.get(product_key):
                            for pose in ("original", "fistpose", "opose"):
                                data[f"jointangle{pose}_{suffix}"] = None
                            continue
                        data[product_key] = historydata[product_key]
                    for pose in ("original", "fistpose", "opose"):
                        key = f"jointangle{pose}_{suffix}"
                        data[key] = historydata.get(key)
                        if not self._g20_side(side):
                            setattr(hand, f"calibration{pose}", data[key])
                    self.node.get_logger().warning(f"{label}手未能正确标定，缓存保留上一次的标定内容。")
            json_str = json.dumps(data, indent=2)
            cache_path.write_text(json_str)
            return True
        except Exception as e:
            self.node.get_logger().error(f"保存失败: {e}")
            return False

    def _load_from_tmp(self):
        """
        从临时文件读取数据 (JSON格式)
        如果文件不存在，自动从样本数据(YAML)加载并保存
        """
        cache_path = self._calibration_file()
        data = None
        from_sample = False
        
        if cache_path.exists():
            try:
                content = cache_path.read_text()
                data = json.loads(content)
                self.node.get_logger().info("加载用户标定数据")
            except Exception as e:
                self.node.get_logger().error(f"读取标定数据失败: {e}")
        
        if data is None and SAMPLE_FILE_PATH.exists():
            try:
                with open(SAMPLE_FILE_PATH, 'r') as f:
                    data = yaml.safe_load(f)
                from_sample = True
                self.node.get_logger().info("首次使用，加载样本标定数据")
            except Exception as e:
                self.node.get_logger().error(f"读取样本数据失败: {e}")
        
        if data is None:
            self.node.get_logger().warn("标定数据不存在")
            return False

        if 'timestamp' not in data or not data['timestamp']:
            self.node.get_logger().warn("无效的时间戳...")
            return False

        try:
            saved_time = datetime.fromisoformat(str(data['timestamp']))
            current_time = datetime.now()
            time_diff = current_time - saved_time
            if time_diff > timedelta(days=30):
                self.node.get_logger().warn("标定数据已超过30天有效期，建议重新标定...")
        except:
            pass

        robot_name_r = self._resolve_robot_name_for_cache("right")
        robot_name_l = self._resolve_robot_name_for_cache("left")
        current_robot_r = getattr(robot_name_r, "name", str(robot_name_r)).lower()
        current_robot_l = getattr(robot_name_l, "name", str(robot_name_l)).lower()
        saved_robot_r = str(data.get("robotname_r", "") or "").strip().lower()
        saved_robot_l = str(data.get("robotname_l", "") or "").strip().lower()

        if not from_sample:
            if not saved_robot_r or not saved_robot_l:
                self.node.get_logger().warning("标定缓存缺少机器人型号信息，忽略旧缓存并重新标定")
                return False
            if saved_robot_r != current_robot_r or saved_robot_l != current_robot_l:
                self.node.get_logger().warning(
                    "标定缓存型号不匹配，忽略旧缓存并重新标定: "
                    f"tmp=({saved_robot_r}, {saved_robot_l}), "
                    f"current=({current_robot_r}, {current_robot_l})"
                )
                return False
        else:
            data["robotname_r"] = getattr(robot_name_r, "name", str(robot_name_r))
            data["robotname_l"] = getattr(robot_name_l, "name", str(robot_name_l))

        for side in ("left", "right"):
            if self._g20_side(side) and self._is_reader_connected(side):
                if from_sample or data.get(f"g20_product_{side}") != self._g20_product(side):
                    self.node.get_logger().warn(f"G20 {side} 没有匹配当前手套的现场标定，将重新标定")
                    return False

        self.righthand.calibrationoriginal = data.get('jointangleoriginal_r')
        self.lefthand.calibrationoriginal = data.get('jointangleoriginal_l')
        
        if data.get('jointanglefist_r'):
            self.righthand.calibrationfistpose = data['jointanglefist_r']
        if data.get('jointanglefist_l'):
            self.lefthand.calibrationfistpose = data['jointanglefist_l']
        
        if data.get('jointangleopose_r'):
            self.righthand.calibrationopose = data['jointangleopose_r']
        if data.get('jointangleopose_l'):
            self.lefthand.calibrationopose = data['jointangleopose_l']
        
        if self.lefthand.calibrationfistpose is None or self.righthand.calibrationfistpose is None:
            if self.lefthand.calibrationoriginal and self.lefthand.calibrationopose:
                self._calculate_fist_from_extension()
        
        if from_sample:
            cache_path.parent.mkdir(parents=True, exist_ok=True)
            with open(cache_path, 'w') as f:
                json.dump(data, f, indent=2)
            self.node.get_logger().info("样本标定数据已保存到用户标定文件")
        
        self.node.get_logger().info("标定数据加载成功")
        return True

    def _resolve_robot_name_for_cache(self, side: str):
        if side == "right":
            robot_name = getattr(self, "robot_name_r", None)
            if robot_name is None:
                robot_name = getattr(self, "righthandtype", None)
            return robot_name
        robot_name = getattr(self, "robot_name_l", None)
        if robot_name is None:
            robot_name = getattr(self, "lefthandtype", None)
        return robot_name

    def _get_forced_positions(self, pose_type: str, hand_type: str):
        """
        获取强制姿态的标定数据
        
        Args:
            pose_type: 姿态类型 (open/fist/opose)
            hand_type: 手类型 (left/right)
            
        Returns:
            位置数据列表，如果不存在返回 None
        """
        cache_path = self._calibration_file()
        if not cache_path.exists():
            return None
        
        if self.calibration_cache is None:
            try:
                content = cache_path.read_text()
                self.calibration_cache = json.loads(content)
            except:
                return None
        
        hand = hand_type.lower()
        pose_map = {
            'open': f'jointangleoriginal_{hand[0]}',
            'fist': f'jointanglefist_{hand[0]}',
            'opose': f'jointangleopose_{hand[0]}'
        }
        
        key = pose_map.get(pose_type)
        if key and self.calibration_cache:
            return self.calibration_cache.get(key)
        return None

    def process(self):
        """主处理函数"""
        # 初始化串口连接
        self.linkerforce_init()
        # 执行标定（如果需要）
        if self.calibration == "auto_calibrate":
            if not self.run_calibration():
                self.node.get_logger().error("标定失败，退出程序")
                return False
            self.calibration = -1
        self._start_touch_subscription_worker()
        self._start_force_feedback_worker()
        self.node.create_timer(
            1.0 / self.motor_output_frame_rate,
            self.process_callback,
            callback_group=self.retarget_callback_group,
        )
        return True

    def stop_serial_threads(self):
        """停止串口线程，在 destroy_node 时调用"""
        self.runing = False
        self._stop_touch_subscription_worker()
        self._stop_force_feedback_worker()
        if self.force_reader_left:
            self.force_reader_left.stop()
        if self.force_reader_right:
            self.force_reader_right.stop()
        self.node.get_logger().info("串口线程已停止")

    def set_mode(self, mode, param=None):
        """
        设置遥操作模式
        
        Args:
            mode: 运行模式
                - 'glove': 使用手套数据
                - 'fixed_opose': 使用固定O型姿态
                - 'fixed_fist': 使用固定握拳姿态
            param: 额外参数 (dict)
                - serial_debug: bool, 开启串口调试
                - mapper_debug: bool, 开启映射器调试
        """
        if param is None:
            param = {}

        if 'wrist_pitch' in param:
            angles = param['wrist_pitch']
            if not isinstance(angles, dict):
                raise ValueError("wrist_pitch must be a mapping of left/right to radians")
            for side, angle in angles.items():
                if side not in ('left', 'right'):
                    raise ValueError("wrist_pitch side must be left or right")
                if not callable(getattr(getattr(self, f'{side}hand'), 'set_wrist_pitch', None)):
                    raise ValueError(f"{side} hand does not support independent wrist input")
                if not math.isfinite(float(angle)):
                    raise ValueError("wrist_pitch must be finite radians")
            for side, angle in angles.items():
                applied = getattr(self, f'{side}hand').set_wrist_pitch(angle)
                self.node.get_logger().info(f"L30 {side} wrist_pitch={applied:.6f} rad")
        
        # 处理串口调试开关
        if 'serial_debug' in param:
            debug_enabled = param['serial_debug']
            if hasattr(self.force_reader_left, 'isdebug'):
                self.force_reader_left.isdebug = debug_enabled
            if hasattr(self.force_reader_right, 'isdebug'):
                self.force_reader_right.isdebug = debug_enabled
            self.node.get_logger().info(f"串口调试: {'开启' if debug_enabled else '关闭'}")
        
        # 处理映射器调试开关
        if 'mapper_debug' in param:
            mapper_debug_enabled = param['mapper_debug']
            self.baseconfig.setdefault('debug', {})['mapper_debug'] = mapper_debug_enabled
            if hasattr(self.righthand, 'multi_state_mapper') and hasattr(self.righthand.multi_state_mapper, 'set_debug'):
                self.righthand.multi_state_mapper.set_debug(mapper_debug_enabled)
            if hasattr(self.lefthand, 'multi_state_mapper') and hasattr(self.lefthand.multi_state_mapper, 'set_debug'):
                self.lefthand.multi_state_mapper.set_debug(mapper_debug_enabled)
            if isinstance(mapper_debug_enabled, list):
                fingers_str = ', '.join(mapper_debug_enabled) if mapper_debug_enabled else '全部'
                self.node.get_logger().info(f"映射器调试: 开启 (手指: {fingers_str})")
            else:
                self.node.get_logger().info(f"映射器调试: {'开启' if mapper_debug_enabled else '关闭'}")
        
        # 处理强制手套数据源
        if 'force_glove_pose' in param:
            pose = param['force_glove_pose']
            if pose in ['open', 'fist', 'opose', 'none', None]:
                self.force_glove_pose = pose if pose != 'none' else None
                if self.force_glove_pose:
                    self.node.get_logger().info(f"强制手套数据源: {self.force_glove_pose}")
                else:
                    self.node.get_logger().info("强制手套数据源: 关闭，使用实际数据")
            else:
                self.node.get_logger().warn(f"无效的强制姿态: {pose}，可选: open/fist/opose/none")
        
        # 处理延伸指数因子
        if 'mapper_exp_factor' in param:
            exp_factor = param['mapper_exp_factor']
            if isinstance(exp_factor, dict):
                # 指定手指设置
                for finger, value in exp_factor.items():
                    if hasattr(self.righthand, 'multi_state_mapper') and hasattr(self.righthand.multi_state_mapper, 'exp_factors'):
                        if finger in self.righthand.multi_state_mapper.exp_factors:
                            self.righthand.multi_state_mapper.exp_factors[finger] = value
                    if hasattr(self.lefthand, 'multi_state_mapper') and hasattr(self.lefthand.multi_state_mapper, 'exp_factors'):
                        if finger in self.lefthand.multi_state_mapper.exp_factors:
                            self.lefthand.multi_state_mapper.exp_factors[finger] = value
                fingers_str = ', '.join([f"{k}:{v}" for k, v in exp_factor.items()])
                self.node.get_logger().info(f"延伸指数因子(指定): {fingers_str}")
            else:
                # 全部手指设置
                if hasattr(self.righthand, 'multi_state_mapper') and hasattr(self.righthand.multi_state_mapper, 'exp_factors'):
                    for finger in self.righthand.multi_state_mapper.exp_factors:
                        self.righthand.multi_state_mapper.exp_factors[finger] = exp_factor
                if hasattr(self.lefthand, 'multi_state_mapper') and hasattr(self.lefthand.multi_state_mapper, 'exp_factors'):
                    for finger in self.lefthand.multi_state_mapper.exp_factors:
                        self.lefthand.multi_state_mapper.exp_factors[finger] = exp_factor
                self.node.get_logger().info(f"延伸指数因子(全部): {exp_factor}")
        
        # 处理缩放因子
        if 'mapper_scale_factor' in param:
            scale_factor = param['mapper_scale_factor']
            if isinstance(scale_factor, dict):
                # 指定手指设置
                for finger, value in scale_factor.items():
                    if hasattr(self.righthand, 'multi_state_mapper') and hasattr(self.righthand.multi_state_mapper, 'scale_factors'):
                        if finger in self.righthand.multi_state_mapper.scale_factors:
                            self.righthand.multi_state_mapper.scale_factors[finger] = value
                    if hasattr(self.lefthand, 'multi_state_mapper') and hasattr(self.lefthand.multi_state_mapper, 'scale_factors'):
                        if finger in self.lefthand.multi_state_mapper.scale_factors:
                            self.lefthand.multi_state_mapper.scale_factors[finger] = value
                fingers_str = ', '.join([f"{k}:{v}" for k, v in scale_factor.items()])
                self.node.get_logger().info(f"缩放因子(指定): {fingers_str}")
            else:
                # 全部手指设置
                if hasattr(self.righthand, 'multi_state_mapper') and hasattr(self.righthand.multi_state_mapper, 'scale_factors'):
                    for finger in self.righthand.multi_state_mapper.scale_factors:
                        self.righthand.multi_state_mapper.scale_factors[finger] = scale_factor
                if hasattr(self.lefthand, 'multi_state_mapper') and hasattr(self.lefthand.multi_state_mapper, 'scale_factors'):
                    for finger in self.lefthand.multi_state_mapper.scale_factors:
                        self.lefthand.multi_state_mapper.scale_factors[finger] = scale_factor
                self.node.get_logger().info(f"缩放因子(全部): {scale_factor}")
        
        # 模式切换（仅当 mode 有明确值时）
        if mode == 'glove':
            if hasattr(self.righthand, 'use_fixed_pose'):
                self.righthand.use_fixed_pose = False
            if hasattr(self.lefthand, 'use_fixed_pose'):
                self.lefthand.use_fixed_pose = False
            self.node.get_logger().info("模式切换: 手套数据")
            
        elif mode == 'fixed_opose':
            if hasattr(self.righthand, 'use_fixed_pose'):
                self.righthand.use_fixed_pose = True
                self.righthand.fixed_pose = self.righthand.robot_opose
            if hasattr(self.lefthand, 'use_fixed_pose'):
                self.lefthand.use_fixed_pose = True
                self.lefthand.fixed_pose = self.lefthand.robot_opose
            self.node.get_logger().info("模式切换: 固定O型姿态")
            
        elif mode == 'fixed_fist':
            if hasattr(self.righthand, 'use_fixed_pose'):
                self.righthand.use_fixed_pose = True
                self.righthand.fixed_pose = self.righthand.robot_fist
            if hasattr(self.lefthand, 'use_fixed_pose'):
                self.lefthand.use_fixed_pose = True
                self.lefthand.fixed_pose = self.lefthand.robot_fist
            self.node.get_logger().info("模式切换: 固定握拳姿态")
            
        elif mode is not None:
            self.node.get_logger().warn(f"未知模式: {mode}")
