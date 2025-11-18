"""
增强版简化瞄准驱动程序
在保持简单核心的基础上，提供可选的高级功能
"""
import cv2
import serial
import time
import numpy as np
import json
import logging
import signal
import sys
import atexit
import platform
import threading
from pathlib import Path
from ultralytics import YOLO
from coordinate_converter import CoordinateConverter
from uservo import UartServoManager, UartServoInfo
from auto_tuner import SimpleAutoTuner, AdaptivePIDController
from realtime_tuner import RealtimeTuner
from detection_monitor import DetectionMonitor

# 设置日志
logging.basicConfig(    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger("EnhancedAimDriver")

# 全局变量用于信号处理
global_driver = None

def signal_handler(signum, frame):
    """信号处理函数"""
    logger.info(f"收到信号 {signum}，正在清理资源...")
    if global_driver is not None:
        try:
            global_driver.cleanup()
        except Exception as e:
            logger.error(f"信号处理时清理资源出错: {e}")
    # 强制释放OpenCV资源
    cv2.destroyAllWindows()
    sys.exit(0)

def cleanup_on_exit():
    """程序退出时的清理函数"""
    if global_driver is not None:
        try:
            global_driver.cleanup()
            logger.info("程序退出时资源清理完成")
        except Exception as e:
            logger.error(f"程序退出时清理资源出错: {e}")
    # 强制释放OpenCV资源
    cv2.destroyAllWindows()

def get_default_serial_port():
    """根据操作系统获取默认串口"""
    system = platform.system()
    if system == "Windows":
        return "COM4"
    elif system == "Linux":
        return "/dev/ttyUSB0"
    elif system == "Darwin":  # macOS
        return "/dev/tty.usbserial"
    else:
        return "/dev/ttyUSB0"  # 默认为Linux格式

# 注册信号处理器和退出清理函数
signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)
atexit.register(cleanup_on_exit)

class SimplePID:
    """简化的PID控制器"""
    def __init__(self, kp=1.0, ki=0.0, kd=0.0, output_limit=20.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        
        self.last_error = 0
        self.integral = 0
        self.last_time = time.time()
        
    def update(self, error):
        """更新PID控制器"""
        current_time = time.time()
        dt = current_time - self.last_time
        
        if dt <= 0:
            return 0.0
        
        # 比例项
        p_term = self.kp * error
        
        # 积分项（带限制）
        self.integral += error * dt
        if abs(self.integral) > 50:
            self.integral = 50 * (1 if self.integral > 0 else -1)
        i_term = self.ki * self.integral
        
        # 微分项
        derivative = (error - self.last_error) / dt
        d_term = self.kd * derivative
        
        # 总输出
        output = p_term + i_term + d_term
        
        # 输出限制
        if abs(output) > self.output_limit:
            output = self.output_limit * (1 if output > 0 else -1)
        
        # 更新历史
        self.last_error = error
        self.last_time = current_time
        
        return output
    def reset(self):
        """重置PID状态"""
        self.last_error = 0
        self.integral = 0
        self.last_time = time.time()
    
    def update_parameters(self, kp=None, ki=None, kd=None):
        """实时更新PID参数"""
        if kp is not None:
            self.kp = kp
        if ki is not None:
            self.ki = ki
        if kd is not None:
            self.kd = kd

class SimpleTarget:
    """简化的目标跟踪"""
    def __init__(self, target_id, bbox, confidence, class_id):
        self.id = target_id
        self.bbox = bbox
        self.confidence = confidence
        self.class_id = class_id
        
        # 计算中心点
        x1, y1, x2, y2 = bbox
        self.center = ((x1 + x2) / 2, (y1 + y2) / 2)
        self.area = (x2 - x1) * (y2 - y1)
        
        # 跟踪状态
        self.hits = 1
        self.time_since_update = 0
        self.age = 1
        self.last_update_time = time.time()
        
        # 位置历史（用于简单平滑）
        self.position_history = [self.center]
        
    def update(self, bbox, confidence):
        """更新目标"""
        self.bbox = bbox
        self.confidence = confidence
        
        # 更新中心点
        x1, y1, x2, y2 = bbox
        self.center = ((x1 + x2) / 2, (y1 + y2) / 2)
        self.area = (x2 - x1) * (y2 - y1)
        
        # 更新状态
        self.hits += 1
        self.time_since_update = 0
        self.age += 1
        self.last_update_time = time.time()
        
        # 添加到历史
        self.position_history.append(self.center)
        if len(self.position_history) > 5:  # 只保留最近5个位置
            self.position_history.pop(0)
    
    def get_smoothed_center(self):
        """获取平滑的中心点"""
        if len(self.position_history) < 2:
            return self.center
        
        # 加权平均，最新的权重更大
        weights = [0.1, 0.2, 0.3, 0.4] if len(self.position_history) >= 4 else [1.0 / len(self.position_history)] * len(self.position_history)
        weights = weights[-len(self.position_history):]
        
        total_weight = sum(weights)
        x = sum(pos[0] * w for pos, w in zip(self.position_history, weights)) / total_weight
        y = sum(pos[1] * w for pos, w in zip(self.position_history, weights)) / total_weight
        
        return (x, y)

class SimpleTargetTracker:
    """简化的多目标跟踪器"""
    def __init__(self, max_age=5, min_hits=2, iou_threshold=0.4):
        self.max_age = max_age
        self.min_hits = min_hits
        self.iou_threshold = iou_threshold
        self.targets = []
        self.next_id = 1
    
    def calculate_iou(self, box1, box2):
        """计算IoU"""
        x1_1, y1_1, x2_1, y2_1 = box1
        x1_2, y1_2, x2_2, y2_2 = box2
        
        # 计算交集
        x1_i = max(x1_1, x1_2)
        y1_i = max(y1_1, y1_2)
        x2_i = min(x2_1, x2_2)
        y2_i = min(y2_1, y2_2)
        
        if x2_i <= x1_i or y2_i <= y1_i:
            return 0.0
        
        intersection = (x2_i - x1_i) * (y2_i - y1_i)
        area1 = (x2_1 - x1_1) * (y2_1 - y1_1)
        area2 = (x2_2 - x1_2) * (y2_2 - y1_2)
        union = area1 + area2 - intersection
        
        return intersection / union if union > 0 else 0.0
    
    def update(self, detections):
        """更新跟踪器"""
        # 更新现有目标的年龄
        for target in self.targets:
            target.time_since_update += 1
        
        # 匹配检测结果和现有目标
        matched_targets = set()
        matched_detections = set()
        
        for i, detection in enumerate(detections):
            bbox, confidence, class_id = detection
            best_iou = 0
            best_target_idx = -1
            
            for j, target in enumerate(self.targets):
                if j in matched_targets:
                    continue
                
                iou = self.calculate_iou(bbox, target.bbox)
                if iou > self.iou_threshold and iou > best_iou:
                    best_iou = iou
                    best_target_idx = j
            
            if best_target_idx >= 0:
                # 更新现有目标
                self.targets[best_target_idx].update(bbox, confidence)
                matched_targets.add(best_target_idx)
                matched_detections.add(i)
        
        # 创建新目标
        for i, detection in enumerate(detections):
            if i not in matched_detections:
                bbox, confidence, class_id = detection
                new_target = SimpleTarget(self.next_id, bbox, confidence, class_id)
                self.targets.append(new_target)
                self.next_id += 1
        
        # 移除过时的目标
        self.targets = [t for t in self.targets if t.time_since_update <= self.max_age]
        
        # 返回有效目标
        valid_targets = [t for t in self.targets if t.hits >= self.min_hits]
        return valid_targets

class EnhancedAimDriver:
    """增强版简化瞄准驱动程序"""
    def __init__(self):
        self.config = self.load_config()
        self.running = False
        self.servo_available = False  # 舵机可用性标志
        self.degraded_mode = False    # 降级模式标志
        
        # 初始化基础属性
        self.cur_pan = 0.0
        self.cur_tilt = 0.0
        self.frame_width = 640
        self.frame_height = 480
        
        # 初始化硬件连接（包含降级模式处理）
        self.cap = None
        self.uart = None
        self.servo_mgr = None
        self.model = None
        
        # 初始化硬件（包含降级模式处理）
        self.init_hardware()
          # 初始化可选的高级功能
        self.init_advanced_features()
        
        # 初始化实时调节器
        self.init_realtime_tuner()
        
        if self.degraded_mode:
            logger.warning("系统以降级模式启动 - 仅摄像头视觉识别功能可用")
        else:
            logger.info("增强版瞄准系统初始化完成")
    def load_config(self):
        """载入配置"""
        config_file = "launcher_config.json"        
        default_config = {
            "camera_id": 0,
            "serial_port": get_default_serial_port(),
            "model_path": "yolov8n.pt",
            "target_class_id": 67,
            "enable_pid_control": False,
            "enable_target_tracking": False,
            "enable_motion_prediction": False,
            "enable_detection_monitor": False,
            "enable_servo_safety": False,
            "enable_auto_tuning": False,
            "pid_params": {
                "pan_kp": 1.0, "pan_ki": 0.1, "pan_kd": 0.05,
                "tilt_kp": 1.0, "tilt_ki": 0.1, "tilt_kd": 0.05
            },
            "servo_params": {
                "pan_min": -90, "pan_max": 90,
                "tilt_min": -45, "tilt_max": 45,
                "max_speed": 200, "min_speed": 50
            },
            "tracking_params": {
                "max_age": 5, "min_hits": 2, "iou_threshold": 0.4,
                "confidence_threshold": 0.5
            }
        }
        
        if Path(config_file).exists():
            try:
                with open(config_file, 'r', encoding='utf-8') as f:
                    loaded_config = json.load(f)
                    default_config.update(loaded_config)
                    logger.info("已载入配置文件")
            except Exception as e:
                logger.warning(f"载入配置失败: {e}")
        
        return default_config
    def init_hardware(self):
        """初始化硬件（支持降级模式）"""
        # 初始化串口和舵机（可选）
        try:
            self.uart = serial.Serial(
                self.config["serial_port"], 
                baudrate=115200, 
                timeout=0.05
            )
            self.servo_mgr = UartServoManager(self.uart, is_scan_servo=False)
            
            # 测试舵机连接
            try:
                # 尝试ping舵机以验证连接
                servo_test_success = False
                for servo_id in [0, 1]:
                    if self.servo_mgr.ping(servo_id):
                        servo_test_success = True
                        break
                
                if servo_test_success:
                    # 设置舵机信息
                    self.servo_mgr.servos[0] = UartServoInfo(0)  # 水平舵机
                    self.servo_mgr.servos[0].cur_angle = 0.0
                    self.servo_mgr.servos[1] = UartServoInfo(1)  # 俯仰舵机
                    self.servo_mgr.servos[1].cur_angle = 0.0
                    
                    # 当前舵机角度                    self.cur_pan = 0.0
                    self.cur_tilt = 0.0
                    
                    # 设置舵机到初始位置（仅在舵机可用时）
                    if self.servo_available:
                        self.servo_mgr.set_servo_angle(0, self.cur_pan)
                        self.servo_mgr.set_servo_angle(1, self.cur_tilt)
                    
                    self.servo_available = True
                    logger.info(f"舵机初始化完成 - 串口: {self.config['serial_port']}")
                else:
                    raise Exception("舵机ping测试失败，可能未连接舵机")
                    
            except Exception as servo_error:
                logger.warning(f"舵机连接失败: {servo_error}")
                logger.warning("系统将以降级模式运行（仅摄像头功能）")
                self.degraded_mode = True
                self.servo_available = False
                
                # 关闭串口以释放资源
                if hasattr(self, 'uart') and self.uart.is_open:
                    self.uart.close()
                self.uart = None
                self.servo_mgr = None
                
        except Exception as e:
            logger.warning(f"串口初始化失败: {e}")
            logger.warning("系统将以降级模式运行（仅摄像头功能）")
            self.degraded_mode = True
            self.servo_available = False
            self.uart = None
            self.servo_mgr = None
        
        # 初始化坐标转换器（即使在降级模式下也可用于显示信息）
        self.converter = CoordinateConverter(
            fov_horizontal=60.0,
            fov_vertical=45.0,
            pan_sensitivity=1.0,
            tilt_sensitivity=1.0
        )
        
        # 初始化YOLO模型（必需，即使在降级模式下）
        try:
            self.model = YOLO(self.config["model_path"])
            logger.info(f"YOLO模型加载完成: {self.config['model_path']}")
        except Exception as e:
            logger.error(f"YOLO模型加载失败: {e}")
            raise  # YOLO模型加载失败时必须退出
        
        # 初始化摄像头（必需，即使在降级模式下）
        try:
            self.cap = cv2.VideoCapture(self.config["camera_id"])
            if not self.cap.isOpened():
                raise Exception("无法打开摄像头")
            
            self.frame_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            self.frame_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            logger.info(f"摄像头初始化完成 - 分辨率: {self.frame_width}x{self.frame_height}")
        except Exception as e:
            logger.error(f"摄像头初始化失败: {e}")
            raise  # 摄像头初始化失败时必须退出
    def init_advanced_features(self):
        """初始化高级功能"""
        # PID控制器
        if self.config["enable_pid_control"]:
            pid_params = self.config["pid_params"]
            
            if self.config["enable_auto_tuning"]:
                # 使用自适应PID控制器（支持自动调优）
                self.pan_pid = AdaptivePIDController(
                    kp=pid_params["pan_kp"],
                    ki=pid_params["pan_ki"],
                    kd=pid_params["pan_kd"],
                    output_limit=15.0
                )
                self.tilt_pid = AdaptivePIDController(
                    kp=pid_params["tilt_kp"],
                    ki=pid_params["tilt_ki"],
                    kd=pid_params["tilt_kd"],
                    output_limit=10.0
                )
                
                # 初始化自动调优器
                self.auto_tuner = SimpleAutoTuner(self.config)
                self.auto_tuner.enable()
                logger.info("自适应PID控制器已启用（带自动调优）")
            else:
                # 使用普通PID控制器
                self.pan_pid = SimplePID(
                    kp=pid_params["pan_kp"],
                    ki=pid_params["pan_ki"],
                    kd=pid_params["pan_kd"],
                    output_limit=15.0
                )
                self.tilt_pid = SimplePID(
                    kp=pid_params["tilt_kp"],
                    ki=pid_params["tilt_ki"],
                    kd=pid_params["tilt_kd"],
                    output_limit=10.0
                )
                self.auto_tuner = None
                logger.info("基础PID控制器已启用")
        else:
            self.pan_pid = None
            self.tilt_pid = None
            self.auto_tuner = None
        
        # 目标跟踪器
        if self.config["enable_target_tracking"]:
            tracking_params = self.config["tracking_params"]
            self.target_tracker = SimpleTargetTracker(
                max_age=tracking_params["max_age"],
                min_hits=tracking_params["min_hits"],
                iou_threshold=tracking_params["iou_threshold"]
            )
            self.current_target = None
            logger.info("多目标跟踪已启用")
        else:
            self.target_tracker = None
            self.current_target = None
          # 检测监控器
        if self.config["enable_detection_monitor"]:
            self.detection_monitor = DetectionMonitor(
                detection_timeout=1.0, 
                stability_threshold=3,
                min_confidence=0.3
            )
            logger.info("检测监控器已启用")
        else:
            self.detection_monitor = None
        
        # 运动预测（简化的平滑滤波）
        if self.config["enable_motion_prediction"]:
            self.motion_smoother = {"pan": [], "tilt": []}
            logger.info("运动预测已启用")
        else:
            self.motion_smoother = None
        
        # 统计信息
        self.stats = {
            "frames_processed": 0,
            "targets_detected": 0,
            "successful_tracks": 0,
            "start_time": time.time()
        }
    
    def process_detections(self, frame):
        """处理检测结果"""
        # YOLO推理
        results = self.model(frame, verbose=False)
        
        detections = []
        if hasattr(results[0], 'boxes') and results[0].boxes is not None:
            boxes = results[0].boxes.xyxy.cpu().numpy()
            confs = results[0].boxes.conf.cpu().numpy()
            clses = results[0].boxes.cls.cpu().numpy()
            
            # 筛选目标类别
            target_class = self.config["target_class_id"]
            confidence_threshold = self.config["tracking_params"]["confidence_threshold"]
            
            for box, conf, cls in zip(boxes, confs, clses):
                if int(cls) == target_class and conf >= confidence_threshold:
                    detections.append((box, conf, int(cls)))
        
        self.stats["frames_processed"] += 1
        if detections:
            self.stats["targets_detected"] += 1
        
        return detections
    
    def select_target(self, targets):
        """选择跟踪目标"""
        if not targets:
            return None
        
        # 策略1：选择最接近画面中心的目标
        frame_center = (self.frame_width / 2, self.frame_height / 2)
        best_target = None
        min_distance = float('inf')
        
        for target in targets:
            if hasattr(target, 'get_smoothed_center'):
                center = target.get_smoothed_center()
            else:
                center = target.center if hasattr(target, 'center') else ((target[0][0] + target[0][2]) / 2, (target[0][1] + target[0][3]) / 2)
            
            distance = ((center[0] - frame_center[0]) ** 2 + (center[1] - frame_center[1]) ** 2) ** 0.5
            
            if distance < min_distance:
                min_distance = distance
                best_target = target
        
        return best_target
    
    def calculate_servo_angles(self, target_center):
        """计算舵机目标角度"""
        cx, cy = target_center
        
        # 归一化像素坐标
        rel_x = (cx - self.frame_width / 2) / (self.frame_width / 2)
        rel_y = (cy - self.frame_height / 2) / (self.frame_height / 2)
        if self.pan_pid and self.tilt_pid:
            # PID控制模式
            pan_error = rel_x * 30  # 最大误差角度
            tilt_error = rel_y * 30 
            
            pan_control = self.pan_pid.update(pan_error)
            tilt_control = self.tilt_pid.update(tilt_error)
            
            target_pan = self.cur_pan + pan_control
            target_tilt = self.cur_tilt + tilt_control
              # 自动调优功能 - 记录性能数据
            if self.auto_tuner:
                frame_center = (self.frame_width/2, self.frame_height/2)
                response_time = time.time() - self.pan_pid.last_time if hasattr(self.pan_pid, 'last_time') else 0.0
                self.auto_tuner.record_performance(
                    target_center=target_center,
                    servo_angles=(self.cur_pan, self.cur_tilt),
                    frame_center=frame_center,
                    response_time=response_time
                )
        else:
            # 直接控制模式
            target_pan, target_tilt = self.converter.relative_to_servo_angles(
                rel_x, rel_y, self.cur_pan, self.cur_tilt
            )
        
        # 限制角度范围
        servo_params = self.config["servo_params"]
        target_pan = max(servo_params["pan_min"], min(servo_params["pan_max"], target_pan))
        target_tilt = max(servo_params["tilt_min"], min(servo_params["tilt_max"], target_tilt))
        
        return target_pan, target_tilt, rel_x, rel_y
    
    def smooth_movement(self, target_pan, target_tilt):
        """平滑运动（如果启用运动预测）"""
        if not self.motion_smoother:
            return target_pan, target_tilt
        
        # 添加到历史
        self.motion_smoother["pan"].append(target_pan)
        self.motion_smoother["tilt"].append(target_tilt)
        
        # 保持历史长度
        max_history = 3
        if len(self.motion_smoother["pan"]) > max_history:
            self.motion_smoother["pan"].pop(0)
            self.motion_smoother["tilt"].pop(0)
        
        # 计算加权平均
        weights = [0.3, 0.3, 0.4] if len(self.motion_smoother["pan"]) >= 3 else [1.0 / len(self.motion_smoother["pan"])] * len(self.motion_smoother["pan"])
        weights = weights[-len(self.motion_smoother["pan"]):]
        
        smooth_pan = sum(p * w for p, w in zip(self.motion_smoother["pan"], weights))
        smooth_tilt = sum(t * w for t, w in zip(self.motion_smoother["tilt"], weights))
        
        return smooth_pan, smooth_tilt
    
    def control_servos(self, target_pan, target_tilt):
        """控制舵机运动"""
        # 计算移动距离
        pan_diff = abs(target_pan - self.cur_pan)
        tilt_diff = abs(target_tilt - self.cur_tilt)
        
        # 根据移动距离调整速度
        servo_params = self.config["servo_params"]
        max_diff = max(pan_diff, tilt_diff)
        
        if max_diff > 10:
            speed = servo_params["max_speed"]
        elif max_diff > 3:
            speed = int(servo_params["min_speed"] + (servo_params["max_speed"] - servo_params["min_speed"]) * 0.7)
        else:
            speed = servo_params["min_speed"]
        
        # 舵机安全检查（如果启用）
        if self.config["enable_servo_safety"]:
            # 限制单次移动幅度
            max_step = 20.0
            if pan_diff > max_step:
                target_pan = self.cur_pan + max_step * (1 if target_pan > self.cur_pan else -1)
            if tilt_diff > max_step:
                target_tilt = self.cur_tilt + max_step * (1 if target_tilt > self.cur_tilt else -1)          # 执行移动
        # 检查舵机是否可用
        if not self.servo_available:
            # 降级模式：仅更新虚拟位置，不实际控制舵机
            self.cur_pan = target_pan
            self.cur_tilt = target_tilt
            return True
            
        try:
            self.servo_mgr.set_servo_angle(0, target_pan, velocity=speed)
            self.servo_mgr.set_servo_angle(1, target_tilt, velocity=speed)
            
            self.cur_pan = target_pan
            self.cur_tilt = target_tilt
            
            return True
        except Exception as e:
            logger.error(f"舵机控制失败: {e}")
            return False
    
    def draw_info(self, frame, target_info=None, detection_status=None):
        """绘制信息"""
        # 绘制中心十字
        cv2.line(frame, (self.frame_width//2 - 20, self.frame_height//2), 
                (self.frame_width//2 + 20, self.frame_height//2), (0, 255, 0), 2)
        cv2.line(frame, (self.frame_width//2, self.frame_height//2 - 20), 
                (self.frame_width//2, self.frame_height//2 + 20), (0, 255, 0), 2)
        
        # 绘制目标信息
        if target_info:
            bbox, rel_x, rel_y, target_id = target_info
            x1, y1, x2, y2 = map(int, bbox)
            cx, cy = int((x1 + x2) / 2), int((y1 + y2) / 2)
            
            # 绘制边界框
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
            
            # 绘制目标信息
            info_text = f"ID:{target_id} ({rel_x:.2f},{rel_y:.2f})"
            cv2.putText(frame, info_text, (cx - 50, cy - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        
        # 绘制状态信息
        y_offset = 30
          # 系统状态
        status_text = f"舵机: ({self.cur_pan:.1f}, {self.cur_tilt:.1f})"
        cv2.putText(frame, status_text, (10, y_offset), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)        
        y_offset += 25
        
        # 降级模式警告
        if self.degraded_mode:
            warning_text = "警告: 降级模式 - 仅视觉识别"
            cv2.putText(frame, warning_text, (10, y_offset), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            y_offset += 25
            
            servo_status_text = "舵机状态: 未连接"
            cv2.putText(frame, servo_status_text, (10, y_offset), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)
            y_offset += 25
        
        # 启用的功能
        features = []
        if self.config["enable_pid_control"]:
            features.append("PID")
        if self.config["enable_target_tracking"]:
            features.append("跟踪")
        if self.config["enable_motion_prediction"]:
            features.append("预测")
        if self.config["enable_detection_monitor"]:
            features.append("监控")
        if self.config["enable_servo_safety"]:
            features.append("安全")
        if self.config.get("enable_auto_tuning", False):
            features.append("自动调优")
        
        if features:
            feature_text = f"功能: {', '.join(features)}"
            cv2.putText(frame, feature_text, (10, y_offset), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            y_offset += 20
        
        # 自动调优状态
        if self.config.get("enable_auto_tuning", False) and hasattr(self, 'auto_tuner') and self.auto_tuner:
            tuning_status = self.auto_tuner.get_status()
            status_color = (0, 255, 0) if tuning_status['converged'] else (0, 255, 255)
            if tuning_status['converged']:
                tuning_text = "调优: 已收敛"
            else:
                tuning_text = f"调优: {tuning_status['iterations']}/50"
            cv2.putText(frame, tuning_text, (10, y_offset), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, status_color, 1)
            y_offset += 20
            
            # PID参数显示
            if hasattr(self, 'pan_pid') and hasattr(self.pan_pid, 'tuned_params'):
                pid_text = f"PID: P={self.pan_pid.tuned_params[0]:.3f} I={self.pan_pid.tuned_params[1]:.3f} D={self.pan_pid.tuned_params[2]:.3f}"
                cv2.putText(frame, pid_text, (10, y_offset), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1)
                y_offset += 20
        
        # 检测状态
        if detection_status and self.detection_monitor:
            status_color = (0, 255, 0) if detection_status['is_stable'] else (0, 0, 255)
            status_text = f"检测: {'稳定' if detection_status['is_stable'] else '不稳定'}"
            cv2.putText(frame, status_text, (10, y_offset), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, status_color, 1)
            y_offset += 20
        
        # 统计信息
        runtime = time.time() - self.stats["start_time"]
        fps = self.stats["frames_processed"] / runtime if runtime > 0 else 0        
        stats_text = f"FPS: {fps:.1f} | 检测: {self.stats['targets_detected']}"
        cv2.putText(frame, stats_text, (10, y_offset), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    
    def run(self):
        """运行主循环"""
        self.running = True
        logger.info("开始运行瞄准系统...")
        if self.config.get("enable_auto_tuning", False):
            logger.info("按 'q' 退出, 'r' 重置PID, 'c' 舵机居中, 't' 手动触发调优")
        else:
            logger.info("按 'q' 退出, 'r' 重置PID, 'c' 舵机居中")
        
        try:
            while self.running:
                ret, frame = self.cap.read()
                if not ret:
                    logger.error("无法获取画面")
                    break
                
                # 处理检测
                detections = self.process_detections(frame)
                  # 检测监控
                detection_status = None
                if self.detection_monitor:
                    # 将检测结果转换为监控器期望的格式
                    detection_data = []
                    for bbox, conf, cls in detections:
                        detection_data.append({
                            'bbox': bbox,
                            'confidence': conf,
                            'class_id': cls
                        })
                    
                    detection_status = self.detection_monitor.update(detection_data)
                    # 如果检测不稳定，跳过控制
                    if not detection_status['is_stable'] and len(detections) > 0:
                        detections = []  # 忽略不稳定的检测
                
                target_info = None
                
                if detections:
                    if self.target_tracker:
                        # 使用目标跟踪器
                        targets = self.target_tracker.update(detections)
                        
                        # 选择目标
                        if targets:
                            # 优先保持当前目标
                            if self.current_target:
                                # 查找当前目标是否还存在
                                current_exists = any(t.id == self.current_target.id for t in targets)
                                if not current_exists:
                                    # 当前目标丢失，选择新目标
                                    self.current_target = self.select_target(targets)
                            else:
                                # 没有当前目标，选择新目标
                                self.current_target = self.select_target(targets)
                            
                            if self.current_target:
                                center = self.current_target.get_smoothed_center()
                                target_pan, target_tilt, rel_x, rel_y = self.calculate_servo_angles(center)
                                
                                # 运动平滑
                                if self.motion_smoother:
                                    target_pan, target_tilt = self.smooth_movement(target_pan, target_tilt)
                                
                                # 控制舵机
                                if self.control_servos(target_pan, target_tilt):
                                    self.stats["successful_tracks"] += 1
                                
                                target_info = (self.current_target.bbox, rel_x, rel_y, self.current_target.id)
                    else:
                        # 简单模式：选择最佳检测
                        best_detection = self.select_target(detections)
                        if best_detection:
                            bbox = best_detection[0]
                            center = ((bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2)
                            target_pan, target_tilt, rel_x, rel_y = self.calculate_servo_angles(center)
                            
                            # 运动平滑
                            if self.motion_smoother:
                                target_pan, target_tilt = self.smooth_movement(target_pan, target_tilt)
                            
                            # 控制舵机
                            if self.control_servos(target_pan, target_tilt):
                                self.stats["successful_tracks"] += 1
                            
                            target_info = (bbox, rel_x, rel_y, 0)
                else:
                    # 没有检测到目标                    if self.target_tracker:
                        self.current_target = None
                
                # 自动调优参数更新（每100帧检查一次）
                if self.auto_tuner and self.stats["frames_processed"] % 100 == 0:
                    adjustments = self.auto_tuner.update_parameters()
                    if adjustments:
                        # 应用参数调整到PID控制器
                        if hasattr(self.pan_pid, 'update_parameters'):
                            self.pan_pid.update_parameters(
                                adjustments.get('pan_kp', self.pan_pid.kp),
                                adjustments.get('pan_ki', self.pan_pid.ki),
                                adjustments.get('pan_kd', self.pan_pid.kd)
                            )
                        if hasattr(self.tilt_pid, 'update_parameters'):
                            self.tilt_pid.update_parameters(
                                adjustments.get('tilt_kp', self.tilt_pid.kp),
                                adjustments.get('tilt_ki', self.tilt_pid.ki),
                                adjustments.get('tilt_kd', self.tilt_pid.kd)
                            )
                        logger.info(f"自动调优更新参数: {adjustments}")
                
                # 绘制信息
                self.draw_info(frame, target_info, detection_status)
                
                # 显示画面
                cv2.imshow('Enhanced Aim System', frame)
                  # 处理按键
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                elif key == ord('r'):
                    # 重置PID
                    if self.pan_pid:
                        self.pan_pid.reset()
                    if self.tilt_pid:
                        self.tilt_pid.reset()
                    logger.info("PID控制器已重置")                
                elif key == ord('c'):
                    # 舵机居中
                    self.control_servos(0.0, 0.0)
                    logger.info("舵机已居中")
                elif key == ord('t'):
                    # 手动触发自动调优
                    if self.auto_tuner:
                        adjustments = self.auto_tuner.update_parameters(force_update=True)
                        if adjustments:
                            # 应用参数调整
                            if hasattr(self.pan_pid, 'update_parameters'):
                                self.pan_pid.update_parameters(
                                    adjustments.get('pan_kp', self.pan_pid.kp),
                                    adjustments.get('pan_ki', self.pan_pid.ki),
                                    adjustments.get('pan_kd', self.pan_pid.kd)
                                )
                            if hasattr(self.tilt_pid, 'update_parameters'):
                                self.tilt_pid.update_parameters(
                                    adjustments.get('tilt_kp', self.tilt_pid.kp),
                                    adjustments.get('tilt_ki', self.tilt_pid.ki),
                                    adjustments.get('tilt_kd', self.tilt_pid.kd)
                                )
                            logger.info(f"手动触发自动调优: {adjustments}")
                        else:
                            logger.info("自动调优：数据不足，无法更新参数")
                    else:
                        logger.info("自动调优功能未启用")
                elif key == ord('p'):
                    # 打开实时参数调谐器
                    if hasattr(self, 'realtime_tuner') and self.realtime_tuner:
                        try:
                            self.open_realtime_tuner()
                            logger.info("实时参数调谐器已打开")
                        except Exception as e:
                            logger.error(f"打开实时参数调谐器失败: {e}")
                    else:
                        logger.warning("实时参数调谐器未初始化")
                
        except KeyboardInterrupt:
            logger.info("收到中断信号")
        except Exception as e:
            logger.error(f"运行时错误: {e}")
        finally:
            self.cleanup()
    def cleanup(self):
        """清理资源"""
        self.running = False
        
        # 安全地释放摄像头资源
        if hasattr(self, 'cap') and self.cap is not None:
            try:
                self.cap.release()
                logger.info("摄像头资源已释放")
            except Exception as e:
                logger.error(f"释放摄像头资源时出错: {e}")
        
        cv2.destroyAllWindows()
        
        # 安全地关闭串口连接
        if hasattr(self, 'uart') and self.uart is not None:
            try:
                self.uart.close()
                logger.info("串口连接已关闭")
            except Exception as e:
                logger.error(f"关闭串口连接时出错: {e}")
        
        # 安全地清理舵机管理器
        if hasattr(self, 'servo_mgr') and self.servo_mgr is not None:
            try:
                # 如果舵机管理器有特定的清理方法，可以在这里调用
                logger.info("舵机管理器已清理")
            except Exception as e:
                logger.error(f"清理舵机管理器时出错: {e}")
          # 保存自动调优结果
        if self.config.get("enable_auto_tuning", False) and hasattr(self, 'auto_tuner') and self.auto_tuner:
            try:
                tuning_results = self.auto_tuner.get_final_results()
                results_file = "auto_tuning_results.json"
                
                import json
                with open(results_file, 'w', encoding='utf-8') as f:
                    json.dump(tuning_results, f, indent=2, ensure_ascii=False)
                
                logger.info(f"自动调优结果已保存到: {results_file}")
                logger.info(f"最终PID参数 - P: {tuning_results['final_params'][0]:.4f}, "
                           f"I: {tuning_results['final_params'][1]:.4f}, "
                           f"D: {tuning_results['final_params'][2]:.4f}")
                logger.info(f"调优迭代次数: {tuning_results['iterations']}")
                logger.info(f"是否收敛: {tuning_results['converged']}")
            except Exception as e:
                logger.error(f"保存自动调优结果失败: {e}")
        
        # 打印统计信息
        runtime = time.time() - self.stats["start_time"]
        logger.info(f"运行统计:")
        logger.info(f"  运行时间: {runtime:.1f}秒")
        logger.info(f"  处理帧数: {self.stats['frames_processed']}")
        logger.info(f"  平均FPS: {self.stats['frames_processed'] / runtime:.1f}")
        logger.info(f"  目标检测: {self.stats['targets_detected']}")
        logger.info(f"  成功跟踪: {self.stats['successful_tracks']}")
    def init_realtime_tuner(self):
        """初始化实时参数调节器"""
        try:
            self.realtime_tuner = RealtimeTuner(update_callback=self.on_parameter_update)
            # 设置初始参数值
            if self.pan_pid and hasattr(self.pan_pid, 'kp'):
                self.realtime_tuner.params['pan_kp'].set(self.pan_pid.kp)
                self.realtime_tuner.params['pan_ki'].set(self.pan_pid.ki)
                self.realtime_tuner.params['pan_kd'].set(self.pan_pid.kd)            
            if self.tilt_pid and hasattr(self.tilt_pid, 'kp'):
                self.realtime_tuner.params['tilt_kp'].set(self.tilt_pid.kp)
                self.realtime_tuner.params['tilt_ki'].set(self.tilt_pid.ki)
                self.realtime_tuner.params['tilt_kd'].set(self.tilt_pid.kd)
            if self.detection_monitor:
                self.realtime_tuner.params['detection_timeout'].set(self.detection_monitor.detection_timeout)
                self.realtime_tuner.params['min_confidence'].set(self.detection_monitor.min_confidence)
            # 其他参数可根据需要补充
        except Exception as e:
            self.realtime_tuner = None

    def on_parameter_update(self, parameter_name: str, value: float):
        """参数更新回调函数"""
        try:
            # 更新PID参数
            if parameter_name == 'pan_kp' and self.pan_pid:
                if hasattr(self.pan_pid, 'update_parameters'):
                    self.pan_pid.update_parameters(kp=value)
                else:
                    self.pan_pid.kp = value
            elif parameter_name == 'pan_ki' and self.pan_pid:
                if hasattr(self.pan_pid, 'update_parameters'):
                    self.pan_pid.update_parameters(ki=value)
                else:
                    self.pan_pid.ki = value
            elif parameter_name == 'pan_kd' and self.pan_pid:
                if hasattr(self.pan_pid, 'update_parameters'):
                    self.pan_pid.update_parameters(kd=value)
                else:
                    self.pan_pid.kd = value
            elif parameter_name == 'tilt_kp' and self.tilt_pid:
                if hasattr(self.tilt_pid, 'update_parameters'):
                    self.tilt_pid.update_parameters(kp=value)
                else:
                    self.tilt_pid.kp = value
            elif parameter_name == 'tilt_ki' and self.tilt_pid:
                if hasattr(self.tilt_pid, 'update_parameters'):
                    self.tilt_pid.update_parameters(ki=value)
                else:
                    self.tilt_pid.ki = value            
            elif parameter_name == 'tilt_kd' and self.tilt_pid:
                if hasattr(self.tilt_pid, 'update_parameters'):
                    self.tilt_pid.update_parameters(kd=value)
                else:
                    self.tilt_pid.kd = value
            elif parameter_name == 'detection_timeout' and self.detection_monitor:
                self.detection_monitor.update_detection_timeout(value)
            elif parameter_name == 'min_confidence' and self.detection_monitor:
                self.detection_monitor.update_confidence_threshold(value)
            elif parameter_name == 'confidence_threshold':
                if 'tracking_params' in self.config:
                    self.config['tracking_params']['confidence_threshold'] = value
            elif parameter_name == 'max_speed':
                if 'servo_params' in self.config:
                    self.config['servo_params']['max_speed'] = value
        except Exception as e:
            pass

    def open_realtime_tuner(self):
        """打开实时调节器界面"""
        if self.realtime_tuner:
            try:
                self.realtime_tuner.show()
            except Exception as e:
                pass
        else:
            pass

def main(return_instance=False):
    """主函数"""
    global global_driver
    driver = None
    try:
        driver = EnhancedAimDriver()
        global_driver = driver  # 注册全局驱动实例
        
        # 如果需要返回实例而不是运行，则直接返回
        if return_instance:
            return driver
            
        driver.run()
    except KeyboardInterrupt:
        logger.info("收到中断信号，正在退出...")
    except Exception as e:
        logger.error(f"系统启动失败: {e}")
    finally:
        # 只有在不返回实例的模式下才清理资源
        if not return_instance and driver is not None:
            try:
                driver.cleanup()
                logger.info("资源清理完成")
            except Exception as e:
                logger.error(f"资源清理时出错: {e}")
        
        if not return_instance:
            global_driver = None  # 清空全局引用

if __name__ == "__main__":
    main()
