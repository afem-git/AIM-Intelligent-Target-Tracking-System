"""
水炮自动瞄准系统 - 坐标转换模块
将图像坐标转换为舵机角度
"""
import math
import logging
from typing import Tuple, Optional

# 配置日志
logger = logging.getLogger("CoordinateConverter")

class CoordinateConverter:
    """图像坐标到舵机角度的转换器，支持固定空间坐标系转换"""
    
    # 类常量
    DEFAULT_FOV_HORIZONTAL = 60.0
    DEFAULT_FOV_VERTICAL = 45.0
    DEFAULT_SENSITIVITY = 1.0
    COORDINATE_RANGE = (-1.0, 1.0)
    
    def __init__(self, 
                 fov_horizontal: float = DEFAULT_FOV_HORIZONTAL, 
                 fov_vertical: float = DEFAULT_FOV_VERTICAL, 
                 pan_sensitivity: float = DEFAULT_SENSITIVITY, 
                 tilt_sensitivity: float = DEFAULT_SENSITIVITY,
                 invert_pan: bool = False,
                 invert_tilt: bool = False) -> None:
        """初始化坐标转换器"""
        self._validate_parameters(fov_horizontal, fov_vertical, pan_sensitivity, tilt_sensitivity)
        
        # 预计算常用值
        self._fov_h_half = fov_horizontal / 2.0
        self._fov_v_half = fov_vertical / 2.0
        self.pan_sensitivity = pan_sensitivity
        self.tilt_sensitivity = tilt_sensitivity
        self.invert_pan = invert_pan
        self.invert_tilt = invert_tilt
        
        # 缓存属性访问
        self.fov_horizontal = fov_horizontal
        self.fov_vertical = fov_vertical
    
    def _validate_parameters(self, fov_h: float, fov_v: float, pan_sens: float, tilt_sens: float) -> None:
        """验证输入参数的有效性"""
        if not (0 < fov_h <= 180):
            raise ValueError(f"水平视场角必须在(0, 180]范围内，当前值: {fov_h}")
        if not (0 < fov_v <= 180):
            raise ValueError(f"垂直视场角必须在(0, 180]范围内，当前值: {fov_v}")
        if pan_sens <= 0 or tilt_sens <= 0:
            raise ValueError("灵敏度参数必须为正数")
    
    def _apply_inversion(self, pan_offset: float, tilt_offset: float) -> Tuple[float, float]:
        """应用方向反转设置"""
        return (
            -pan_offset if self.invert_pan else pan_offset,
            -tilt_offset if self.invert_tilt else tilt_offset
        )
    
    def _calculate_camera_offsets(self, rel_x: float, rel_y: float) -> Tuple[float, float]:
        """计算摄像头坐标系中的角度偏移"""
        # 注意：rel_y为负值表示目标在图像上方，需要反转为正角度向上仰
        camera_pan_offset = rel_x * self._fov_h_half
        camera_tilt_offset = -rel_y * self._fov_v_half
        return self._apply_inversion(camera_pan_offset, camera_tilt_offset)
    
    def camera_to_spatial_coordinates(self, rel_x: float, rel_y: float, 
                                    current_pan: float = 0.0, current_tilt: float = 0.0) -> Tuple[float, float]:
        """将摄像头相对坐标转换为固定空间坐标系的角度"""
        camera_pan_offset, camera_tilt_offset = self._calculate_camera_offsets(rel_x, rel_y)
        
        # 目标的空间角度 = 当前转台角度 + 摄像头相对角度
        spatial_pan = current_pan + camera_pan_offset
        spatial_tilt = current_tilt + camera_tilt_offset
        
        if logger.isEnabledFor(logging.DEBUG):
            logger.debug(f"空间坐标转换: 摄像头偏移=({camera_pan_offset:.2f}°, {camera_tilt_offset:.2f}°), "
                        f"当前角度=({current_pan:.2f}°, {current_tilt:.2f}°), "
                        f"空间角度=({spatial_pan:.2f}°, {spatial_tilt:.2f}°)")
        
        return spatial_pan, spatial_tilt
    
    def spatial_to_servo_angles(self, spatial_pan: float, spatial_tilt: float, 
                               current_pan: float = 0.0, current_tilt: float = 0.0) -> Tuple[float, float]:
        """将空间坐标系的绝对角度转换为舵机目标角度"""
        target_pan = spatial_pan * self.pan_sensitivity
        target_tilt = spatial_tilt * self.tilt_sensitivity
        
        if logger.isEnabledFor(logging.DEBUG):
            logger.debug(f"舵机角度转换: 空间角度=({spatial_pan:.2f}°, {spatial_tilt:.2f}°), "
                        f"目标角度=({target_pan:.2f}°, {target_tilt:.2f}°)")
        
        return target_pan, target_tilt
    
    def relative_to_servo_angles(self, rel_x: float, rel_y: float, 
                                current_pan: float = 0.0, current_tilt: float = 0.0) -> Tuple[float, float]:
        """将相对坐标转换为舵机角度增量"""
        # 计算角度增量并应用灵敏度
        pan_increment, tilt_increment = self._calculate_camera_offsets(rel_x, rel_y)
        pan_increment *= self.pan_sensitivity
        tilt_increment *= self.tilt_sensitivity
        
        # 计算目标角度
        target_pan = current_pan + pan_increment
        target_tilt = current_tilt + tilt_increment
        
        if logger.isEnabledFor(logging.DEBUG):
            logger.debug(f"坐标转换: rel_x={rel_x:.3f}, rel_y={rel_y:.3f} -> "
                        f"增量: pan={pan_increment:.2f}°, tilt={tilt_increment:.2f}° -> "
                        f"目标: pan={target_pan:.2f}°, tilt={target_tilt:.2f}°")
        
        return target_pan, target_tilt
    
    def pixel_to_servo_angles(self, pixel_x: float, pixel_y: float, 
                             image_width: int, image_height: int, 
                             current_pan: float = 0.0, current_tilt: float = 0.0) -> Tuple[float, float]:
        """将像素坐标转换为舵机角度"""
        if image_width <= 0 or image_height <= 0:
            raise ValueError("图像尺寸必须为正数")
        
        # 计算相对坐标，使用更高效的计算方式
        center_x, center_y = image_width * 0.5, image_height * 0.5
        rel_x = (pixel_x - center_x) / center_x
        rel_y = (pixel_y - center_y) / center_y
        
        return self.relative_to_servo_angles(rel_x, rel_y, current_pan, current_tilt)
    
    def calculate_angular_error(self, rel_x: float, rel_y: float) -> Tuple[float, float]:
        """计算目标相对于中心的角度误差"""
        pan_error, tilt_error = self._calculate_camera_offsets(rel_x, rel_y)
        pan_error *= self.pan_sensitivity
        tilt_error *= self.tilt_sensitivity
        
        if logger.isEnabledFor(logging.DEBUG):
            logger.debug(f"角度误差计算: rel_x={rel_x:.3f}, rel_y={rel_y:.3f} -> "
                        f"pan_error={pan_error:.2f}°, tilt_error={tilt_error:.2f}°")
        
        return pan_error, tilt_error
    
    def calculate_distance(self, object_size_pixels: float, object_real_size: float, 
                          image_width: int, focal_length: Optional[float] = None) -> float:
        """简单估计目标距离"""
        if object_size_pixels <= 0 or object_real_size <= 0:
            raise ValueError("目标尺寸参数必须为正数")
        
        # 如果未指定焦距，根据FOV估计
        if focal_length is None:
            focal_length = (image_width * 0.5) / math.tan(math.radians(self._fov_h_half))
        
        # 使用相似三角形计算距离
        return object_real_size * focal_length / object_size_pixels
    
    def set_sensitivity(self, pan_sensitivity: float, tilt_sensitivity: float) -> None:
        """设置舵机旋转灵敏度"""
        if pan_sensitivity <= 0 or tilt_sensitivity <= 0:
            raise ValueError("灵敏度参数必须为正数")
        
        self.pan_sensitivity = pan_sensitivity
        self.tilt_sensitivity = tilt_sensitivity
        logger.info(f"已设置灵敏度: 水平={pan_sensitivity}, 垂直={tilt_sensitivity}")
    
    def set_inversion(self, invert_pan: bool, invert_tilt: bool) -> None:
        """设置舵机方向反转"""
        self.invert_pan = invert_pan
        self.invert_tilt = invert_tilt
        logger.info(f"已设置方向反转: 水平={invert_pan}, 垂直={invert_tilt}")
    
    def error_to_target_angles(self, rel_x: float, rel_y: float,
                          current_pan: float = 0.0, current_tilt: float = 0.0) -> Tuple[float, float]:
        """将图像中的目标位置转换为舵机目标角度
        
        与calculate_angular_error不同，本方法直接返回目标角度，等效于relative_to_servo_angles
        
        参数:
            rel_x, rel_y: 归一化图像坐标 (-1.0 到 1.0)
            current_pan, current_tilt: 当前舵机角度
        
        返回:
            (目标水平角度, 目标垂直角度)
        """
        pan_error, tilt_error = self.calculate_angular_error(rel_x, rel_y)
        return current_pan + pan_error, current_tilt + tilt_error


# 下面是测试代码，应该放在if __name__ == "__main__"块中
if __name__ == "__main__":
    # 创建测试数据
    test_data = [(-0.5, -0.5), (0.0, 0.0), (0.5, 0.5), (1.0, 1.0)]
    converter = CoordinateConverter()
    
    for rel_x, rel_y in test_data:
        pan, tilt = converter.relative_to_servo_angles(rel_x, rel_y)
        print(f"相对坐标 ({rel_x:.1f}, {rel_y:.1f}) -> 舵机角度 (水平: {pan:.1f}°, 垂直: {tilt:.1f}°)")
