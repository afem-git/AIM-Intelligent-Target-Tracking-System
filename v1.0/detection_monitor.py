"""
YOLO检测断续监控模块
用于检测YOLO输出中断并采取相应保护措施
"""
import time
import logging
from collections import deque
from typing import Optional, Dict, Any

logger = logging.getLogger("DetectionMonitor")

class DetectionMonitor:
    """YOLO检测断续监控器"""
    
    def __init__(self, 
                 detection_timeout: float = 1.0,
                 min_confidence: float = 0.3,
                 stability_threshold: int = 3,
                 history_size: int = 10):
        """
        初始化检测监控器
        
        参数:
            detection_timeout: 检测超时时间(秒)
            min_confidence: 最小置信度阈值
            stability_threshold: 稳定检测所需的连续帧数
            history_size: 检测历史记录大小
        """
        self.detection_timeout = detection_timeout
        self.min_confidence = min_confidence
        self.stability_threshold = stability_threshold
        
        # 检测状态
        self.last_detection_time = None
        self.last_valid_detection = None
        self.detection_history = deque(maxlen=history_size)
        self.stable_detection_count = 0
        self.is_detection_stable = False
        
        # 统计信息
        self.total_detections = 0
        self.valid_detections = 0
        self.timeout_count = 0
        self.gap_durations = []
        
        logger.info(f"检测监控器初始化完成 - 超时阈值: {detection_timeout}s")
    
    def update(self, detections: list, timestamp: Optional[float] = None) -> Dict[str, Any]:
        """
        更新检测状态
        
        参数:
            detections: 当前帧的检测结果
            timestamp: 检测时间戳
            
        返回:
            检测状态字典
        """
        current_time = timestamp or time.time()
        
        # 过滤有效检测
        valid_detections = [
            det for det in detections 
            if det.get('confidence', 0) >= self.min_confidence
        ]
        
        # 更新统计
        self.total_detections += 1
        if valid_detections:
            self.valid_detections += 1
        
        # 记录检测历史
        detection_record = {
            'timestamp': current_time,
            'count': len(valid_detections),
            'max_confidence': max([det.get('confidence', 0) for det in valid_detections]) if valid_detections else 0,
            'has_valid': len(valid_detections) > 0
        }
        self.detection_history.append(detection_record)
        
        # 更新检测状态
        detection_status = self._analyze_detection_status(valid_detections, current_time)
        
        return detection_status
    
    def _analyze_detection_status(self, valid_detections: list, current_time: float) -> Dict[str, Any]:
        """分析检测状态"""
        # 检查是否有有效检测
        has_detection = len(valid_detections) > 0
        
        # 检测超时检查
        is_timeout = False
        gap_duration = 0
        
        if self.last_detection_time is not None:
            gap_duration = current_time - self.last_detection_time
            is_timeout = gap_duration > self.detection_timeout
            
        # 更新检测时间
        if has_detection:
            if self.last_detection_time is not None and is_timeout:
                # 记录检测间隔
                self.gap_durations.append(gap_duration)
                self.timeout_count += 1
                logger.warning(f"检测恢复，间隔: {gap_duration:.2f}s")
            
            self.last_detection_time = current_time
            self.last_valid_detection = valid_detections
            self.stable_detection_count += 1
        else:
            self.stable_detection_count = 0
        
        # 判断检测稳定性
        self.is_detection_stable = self.stable_detection_count >= self.stability_threshold
        
        # 构建状态字典
        status = {
            'has_detection': has_detection,
            'is_timeout': is_timeout,
            'is_stable': self.is_detection_stable,
            'gap_duration': gap_duration,
            'detection_count': len(valid_detections),
            'stable_frames': self.stable_detection_count,
            'last_detection_time': self.last_detection_time,
            'current_time': current_time,
            'should_stop_servo': is_timeout or not has_detection,
            'detections': valid_detections if has_detection else []
        }
        
        # 记录异常状态
        if is_timeout:
            logger.warning(f"检测超时 - 间隔: {gap_duration:.2f}s, 阈值: {self.detection_timeout}s")
        elif not has_detection and self.last_detection_time is not None:
            logger.debug(f"当前帧无检测结果，距上次检测: {gap_duration:.2f}s")
        
        return status
    
    def get_statistics(self) -> Dict[str, Any]:
        """获取检测统计信息"""
        avg_gap = sum(self.gap_durations) / max(1, len(self.gap_durations))
        max_gap = max(self.gap_durations) if self.gap_durations else 0
        
        detection_rate = self.valid_detections / max(1, self.total_detections)
        
        recent_detections = list(self.detection_history)[-5:] if self.detection_history else []
        recent_rate = sum(1 for d in recent_detections if d['has_valid']) / max(1, len(recent_detections))
        
        return {
            'total_detections': self.total_detections,
            'valid_detections': self.valid_detections,
            'detection_rate': detection_rate,
            'recent_detection_rate': recent_rate,
            'timeout_count': self.timeout_count,
            'avg_gap_duration': avg_gap,
            'max_gap_duration': max_gap,
            'is_stable': self.is_detection_stable,
            'stable_frames': self.stable_detection_count
        }
    
    def reset(self):
        """重置监控器状态"""
        self.last_detection_time = None
        self.last_valid_detection = None
        self.detection_history.clear()
        self.stable_detection_count = 0
        self.is_detection_stable = False
        
        logger.info("检测监控器已重置")
    
    def is_detection_reliable(self) -> bool:
        """判断当前检测是否可靠"""
        return self.is_detection_stable and self.last_detection_time is not None
    
    def should_trust_detection(self, max_age: float = 0.5) -> bool:
        """判断是否应该信任当前检测结果"""
        if not self.last_detection_time:
            return False
        
        age = time.time() - self.last_detection_time
        return age <= max_age and self.is_detection_stable

    def update_detection_timeout(self, new_timeout: float):
        """更新检测超时阈值"""
        if new_timeout > 0:
            self.detection_timeout = new_timeout
            logger.info(f"检测超时阈值已更新为: {new_timeout}s")
        else:
            logger.warning(f"无效的超时值: {new_timeout}，必须大于0")

    def update_confidence_threshold(self, new_threshold: float):
        """更新置信度阈值"""
        if 0 <= new_threshold <= 1:
            self.min_confidence = new_threshold
            logger.info(f"置信度阈值已更新为: {new_threshold}")
        else:
            logger.warning(f"无效的置信度阈值: {new_threshold}，必须在0-1之间")

    def get_current_parameters(self) -> Dict[str, float]:
        """获取当前参数值"""
        return {
            'detection_timeout': self.detection_timeout,
            'confidence_threshold': self.min_confidence
        }
