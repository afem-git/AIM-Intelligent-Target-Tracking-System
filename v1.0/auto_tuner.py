"""
自动参数调优模块
为V1.0版本提供简化但实用的自动调优功能
"""
import time
import numpy as np
import logging
from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Tuple, Optional

logger = logging.getLogger("AutoTuner")

@dataclass
class PerformanceMetrics:
    """性能指标数据类"""
    tracking_accuracy: float = 0.0  # 跟踪精度 (0-1)
    response_time: float = 0.0      # 响应时间 (秒)
    stability_score: float = 0.0    # 稳定性分数 (0-1)
    overshoot_ratio: float = 0.0    # 超调比例 (0-1)
    timestamp: float = 0.0

class SimpleAutoTuner:
    """
    简化的自动调优器
    基于性能反馈自动调整PID参数
    """
    
    def __init__(self, config: Dict):
        """
        初始化自动调优器
        
        参数:
            config: 配置字典
        """
        self.config = config
        self.enabled = False
        
        # 性能历史记录
        self.performance_history = deque(maxlen=50)  # 保存最近50个数据点
        self.error_history = deque(maxlen=20)        # 误差历史
        
        # 当前PID参数
        self.current_params = {
            'pan_kp': config.get('pid_params', {}).get('pan_kp', 1.0),
            'pan_ki': config.get('pid_params', {}).get('pan_ki', 0.1),
            'pan_kd': config.get('pid_params', {}).get('pan_kd', 0.05),
            'tilt_kp': config.get('pid_params', {}).get('tilt_kp', 1.0),
            'tilt_ki': config.get('pid_params', {}).get('tilt_ki', 0.1),
            'tilt_kd': config.get('pid_params', {}).get('tilt_kd', 0.05),
        }
        
        # 参数调整范围
        self.param_ranges = {
            'pan_kp': (0.2, 3.0),
            'pan_ki': (0.0, 0.5),
            'pan_kd': (0.0, 0.3),
            'tilt_kp': (0.2, 3.0),
            'tilt_ki': (0.0, 0.5),
            'tilt_kd': (0.0, 0.3),
        }
        
        # 调优状态
        self.tuning_start_time = 0.0
        self.last_adjustment_time = 0.0
        self.adjustment_interval = 5.0  # 调整间隔(秒)
        self.min_data_points = 10       # 最少数据点数
        
        # 性能阈值
        self.performance_thresholds = {
            'good_tracking': 0.8,      # 良好跟踪精度阈值
            'max_overshoot': 0.3,      # 最大超调阈值
            'min_stability': 0.7,      # 最小稳定性阈值
        }
        
        logger.info("自动调优器初始化完成")
    
    def enable(self):
        """启用自动调优"""
        self.enabled = True
        self.tuning_start_time = time.time()
        logger.info("自动调优已启用")
    
    def disable(self):
        """禁用自动调优"""
        self.enabled = False
        logger.info("自动调优已禁用")
    
    def record_performance(self, target_center: Tuple[float, float], 
                          servo_angles: Tuple[float, float],
                          frame_center: Tuple[float, float],
                          response_time: float):
        """
        记录性能数据
        
        参数:
            target_center: 目标中心位置
            servo_angles: 当前舵机角度
            frame_center: 画面中心
            response_time: 响应时间
        """
        if not self.enabled:
            return
        
        # 计算跟踪精度 (基于目标离画面中心的距离)
        target_x, target_y = target_center
        center_x, center_y = frame_center
        
        distance = np.sqrt((target_x - center_x)**2 + (target_y - center_y)**2)
        max_distance = np.sqrt(center_x**2 + center_y**2)  # 最大可能距离
        tracking_accuracy = max(0.0, 1.0 - distance / max_distance)
        
        # 计算稳定性 (基于最近几次的误差变化)
        stability_score = self._calculate_stability(distance)
        
        # 计算超调 (基于误差历史的振荡)
        overshoot_ratio = self._calculate_overshoot()
        
        # 创建性能指标
        metrics = PerformanceMetrics(
            tracking_accuracy=tracking_accuracy,
            response_time=response_time,
            stability_score=stability_score,
            overshoot_ratio=overshoot_ratio,
            timestamp=time.time()
        )
        
        # 记录误差历史
        self.error_history.append(distance)
        
        # 记录性能历史
        self.performance_history.append(metrics)
        
        # 检查是否需要调整参数
        self._check_and_adjust()
    
    def _calculate_stability(self, current_error: float) -> float:
        """计算稳定性分数"""
        if len(self.error_history) < 5:
            return 0.5  # 数据不足，返回中等分数
        
        # 计算误差变化的标准差
        error_changes = np.diff(list(self.error_history)[-10:])
        if len(error_changes) == 0:
            return 1.0
        
        error_std = np.std(error_changes)
        # 标准差越小，稳定性越高
        stability = max(0.0, 1.0 - error_std / 50.0)  # 归一化
        return min(1.0, stability)
    
    def _calculate_overshoot(self) -> float:
        """计算超调比例"""
        if len(self.error_history) < 10:
            return 0.0
        
        errors = list(self.error_history)
        
        # 检查符号变化次数 (震荡指标)
        sign_changes = 0
        for i in range(1, len(errors)):
            if len(errors) > i and ((errors[i-1] > 0) != (errors[i] > 0)):
                sign_changes += 1
        
        # 超调比例基于震荡频率
        overshoot_ratio = min(1.0, sign_changes / (len(errors) - 1))
        return overshoot_ratio
    
    def _check_and_adjust(self):
        """检查并调整PID参数"""
        current_time = time.time()
        
        # 检查调整间隔
        if current_time - self.last_adjustment_time < self.adjustment_interval:
            return
        
        # 检查数据点数量
        if len(self.performance_history) < self.min_data_points:
            return
        
        # 分析最近的性能
        recent_metrics = list(self.performance_history)[-self.min_data_points:]
        avg_accuracy = np.mean([m.tracking_accuracy for m in recent_metrics])
        avg_stability = np.mean([m.stability_score for m in recent_metrics])
        avg_overshoot = np.mean([m.overshoot_ratio for m in recent_metrics])
        
        logger.debug(f"性能分析: 精度={avg_accuracy:.3f}, 稳定性={avg_stability:.3f}, 超调={avg_overshoot:.3f}")
        
        # 决定调整策略
        adjustments = self._determine_adjustments(avg_accuracy, avg_stability, avg_overshoot)
        
        if adjustments:
            self._apply_adjustments(adjustments)
            self.last_adjustment_time = current_time
    
    def _determine_adjustments(self, accuracy: float, stability: float, overshoot: float) -> Dict[str, float]:
        """
        确定需要的参数调整
        
        返回:
            参数调整字典
        """
        adjustments = {}
        
        # 调整幅度
        small_adjustment = 0.05  # 5%
        medium_adjustment = 0.10  # 10%
        
        # 精度不足的处理
        if accuracy < self.performance_thresholds['good_tracking']:
            if stability > self.performance_thresholds['min_stability']:
                # 稳定但精度不足 -> 增加Kp
                adjustments['pan_kp'] = small_adjustment
                adjustments['tilt_kp'] = small_adjustment
                logger.info("精度不足，增加比例增益")
            else:
                # 不稳定且精度不足 -> 增加Kd
                adjustments['pan_kd'] = small_adjustment
                adjustments['tilt_kd'] = small_adjustment
                logger.info("系统不稳定，增加微分增益")
        
        # 超调过多的处理
        if overshoot > self.performance_thresholds['max_overshoot']:
            # 减少Kp，增加Kd
            adjustments['pan_kp'] = -medium_adjustment
            adjustments['tilt_kp'] = -medium_adjustment
            adjustments['pan_kd'] = small_adjustment
            adjustments['tilt_kd'] = small_adjustment
            logger.info("超调过多，降低比例增益，增加微分增益")
        
        # 稳态误差的处理 (如果精度持续偏低)
        if accuracy < 0.6 and stability > 0.8:
            # 增加Ki
            adjustments['pan_ki'] = small_adjustment
            adjustments['tilt_ki'] = small_adjustment
            logger.info("存在稳态误差，增加积分增益")
        
        return adjustments
    
    def _apply_adjustments(self, adjustments: Dict[str, float]):
        """
        应用参数调整
        
        参数:
            adjustments: 调整字典 {参数名: 调整比例}
        """
        applied_changes = []
        
        for param, ratio in adjustments.items():
            if param in self.current_params:
                old_value = self.current_params[param]
                new_value = old_value * (1.0 + ratio)
                
                # 限制在合理范围内
                min_val, max_val = self.param_ranges[param]
                new_value = max(min_val, min(max_val, new_value))
                
                # 应用调整
                self.current_params[param] = new_value
                applied_changes.append(f"{param}: {old_value:.3f} -> {new_value:.3f}")
        
        if applied_changes:
            logger.info(f"参数调整: {', '.join(applied_changes)}")
    
    def get_current_params(self) -> Dict[str, float]:
        """获取当前PID参数"""
        return self.current_params.copy()
    
    def get_performance_summary(self) -> Dict[str, float]:
        """获取性能摘要"""
        if not self.performance_history:
            return {
                'avg_accuracy': 0.0,
                'avg_stability': 0.0,
                'avg_overshoot': 0.0,
                'data_points': 0
            }
        
        recent_data = list(self.performance_history)[-20:]  # 最近20个数据点
        
        return {
            'avg_accuracy': np.mean([m.tracking_accuracy for m in recent_data]),
            'avg_stability': np.mean([m.stability_score for m in recent_data]),
            'avg_overshoot': np.mean([m.overshoot_ratio for m in recent_data]),
            'data_points': len(self.performance_history)
        }
    
    def save_tuning_results(self, config_path: str):
        """
        保存调优结果到配置文件
        
        参数:
            config_path: 配置文件路径
        """
        if not self.enabled:
            return
        
        try:
            import json
            
            # 更新配置
            self.config['pid_params'].update(self.current_params)
            
            # 添加调优信息
            tuning_info = {
                'auto_tuned': True,
                'tuning_timestamp': time.time(),
                'performance_summary': self.get_performance_summary()
            }
            self.config['auto_tuning_info'] = tuning_info
              # 保存到文件
            with open(config_path, 'w', encoding='utf-8') as f:
                json.dump(self.config, f, indent=4, ensure_ascii=False)
            logger.info(f"调优结果已保存到: {config_path}")
        except Exception as e:
            logger.error(f"保存调优结果失败: {e}")
    
    def update_parameters(self, force_update: bool = False) -> Dict[str, float]:
        """
        更新PID参数（基于收集的性能数据）
        
        参数:
            force_update: 是否强制更新（忽略最小样本数要求）
        
        返回:
            如果进行了参数调整，返回调整的参数字典；否则返回None
        """
        try:
            # 检查是否有足够的数据
            if not force_update and len(self.performance_history) < self.min_data_points:
                return None
            
            # 检查时间间隔
            current_time = time.time()
            if not force_update and hasattr(self, 'last_adjustment_time'):
                if current_time - self.last_adjustment_time < self.adjustment_interval:
                    return None
            
            # 执行参数检查和调整
            self._check_and_adjust()
            
            # 更新最后调整时间
            self.last_adjustment_time = current_time
            
            # 返回当前参数
            return dict(self.current_params)
            
        except Exception as e:
            logger.error(f"参数更新失败: {e}")
            return None
    
    def get_tuning_status(self) -> Dict[str, any]:
        """
        获取当前调优状态信息
        
        返回:
            包含调优状态信息的字典
        """
        performance_summary = self.get_performance_summary()
        
        # 计算已收集的样本数
        samples = len(self.performance_history)
        
        # 获取最后更新时间
        last_update = None
        if hasattr(self, 'last_adjustment_time'):
            last_update_time = time.time() - self.last_adjustment_time
            if last_update_time < 60:
                last_update = f"{last_update_time:.0f}秒前"
            elif last_update_time < 3600:
                last_update = f"{last_update_time/60:.0f}分钟前"
            else:
                last_update = f"{last_update_time/3600:.1f}小时前"
        
        return {
            'samples': samples,
            'min_samples': self.min_data_points,
            'accuracy': performance_summary['avg_accuracy'],
            'stability': performance_summary['avg_stability'],
            'overshoot': performance_summary['avg_overshoot'],
            'last_update': last_update,
            'current_params': dict(self.current_params)
        }
    
    def get_status(self) -> Dict[str, any]:
        """
        获取当前调优状态（与get_tuning_status功能相同，为了兼容性）
        
        返回:
            包含调优状态信息的字典
        """
        status = self.get_tuning_status()
        
        # 添加收敛状态判断
        converged = False
        if status['samples'] >= self.min_data_points:
            # 如果精度和稳定性都达到阈值，认为已收敛
            if (status['accuracy'] >= self.performance_thresholds['good_tracking'] and 
                status['stability'] >= self.performance_thresholds['min_stability'] and
                status['overshoot'] <= self.performance_thresholds['max_overshoot']):
                converged = True
        
        # 添加迭代次数（用样本数模拟）
        iterations = min(status['samples'], 50)  # 最多50次迭代
        
        return {
            'converged': converged,
            'iterations': iterations,
            'samples': status['samples'],
            'accuracy': status['accuracy'],
            'stability': status['stability'],
            'overshoot': status['overshoot'],
            'current_params': status['current_params']
        }
    
    def get_final_results(self) -> Dict[str, any]:
        """
        获取最终调优结果
        
        返回:
            包含最终调优结果的字典
        """
        performance_summary = self.get_performance_summary()
        
        # 准备最终参数（按照调用代码期望的格式）
        final_params = [
            (self.current_params['pan_kp'] + self.current_params['tilt_kp']) / 2,   # P
            (self.current_params['pan_ki'] + self.current_params['tilt_ki']) / 2,   # I
            (self.current_params['pan_kd'] + self.current_params['tilt_kd']) / 2    # D
        ]
        
        return {
            'final_params': final_params,
            'detailed_params': dict(self.current_params),
            'performance_metrics': performance_summary,
            'tuning_duration': time.time() - self.tuning_start_time if self.tuning_start_time > 0 else 0,
            'total_adjustments': len(self.performance_history),
            'converged': self.get_status()['converged']
        }

class AdaptivePIDController:
    """
    自适应PID控制器
    结合自动调优功能的PID控制器
    """
    
    def __init__(self, kp: float, ki: float, kd: float, output_limit: float = 15.0):
        """
        初始化自适应PID控制器
        
        参数:
            kp, ki, kd: PID参数
            output_limit: 输出限制
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        
        # 控制器状态
        self.last_error = 0.0
        self.integral = 0.0
        self.last_time = time.time()
        
        # 积分限制
        self.integral_limit = output_limit * 0.5
        
        logger.debug(f"自适应PID控制器初始化: Kp={kp}, Ki={ki}, Kd={kd}")
    
    def update(self, error: float) -> float:
        """
        更新PID控制器
        
        参数:
            error: 当前误差
            
        返回:
            控制输出
        """
        current_time = time.time()
        dt = current_time - self.last_time
        
        if dt <= 0.0:
            dt = 0.01  # 防止除零
        
        # 比例项
        proportional = self.kp * error
        
        # 积分项
        self.integral += error * dt
        
        # 积分限制
        if self.integral > self.integral_limit:
            self.integral = self.integral_limit
        elif self.integral < -self.integral_limit:
            self.integral = -self.integral_limit
        
        integral_term = self.ki * self.integral
        
        # 微分项
        derivative = (error - self.last_error) / dt
        derivative_term = self.kd * derivative
        
        # 计算输出
        output = proportional + integral_term + derivative_term
        
        # 输出限制
        if output > self.output_limit:
            output = self.output_limit
        elif output < -self.output_limit:
            output = -self.output_limit
        
        # 更新状态
        self.last_error = error
        self.last_time = current_time
        
        return output
    
    def update_parameters(self, kp: float = None, ki: float = None, kd: float = None):
        """
        更新PID参数
        
        参数:
            kp, ki, kd: 新的PID参数 (None表示不更改)
        """
        if kp is not None:
            self.kp = kp
        if ki is not None:
            self.ki = ki
        if kd is not None:
            self.kd = kd
        
        logger.debug(f"PID参数更新: Kp={self.kp}, Ki={self.ki}, Kd={self.kd}")
    
    def reset(self):
        """重置控制器状态"""
        self.last_error = 0.0
        self.integral = 0.0
        self.last_time = time.time()
        logger.debug("PID控制器已重置")
