"""
实时参数调节器
用于在运行时动态调整PID参数和检测阈值
"""
import tkinter as tk
from tkinter import ttk
import threading
import time
import json
import os
from typing import Dict, Callable, Optional

class RealtimeTuner:
    """实时参数调节界面"""
    
    def __init__(self, update_callback: Callable = None):
        """
        初始化实时调节器
        
        参数:
            update_callback: 参数更新回调函数
        """
        self.update_callback = update_callback
        self.window = None
        self.is_active = False
        self.update_thread = None
        
        # 参数变量
        self.params = {
            # PID参数
            'pan_kp': tk.DoubleVar(value=1.0),
            'pan_ki': tk.DoubleVar(value=0.1),
            'pan_kd': tk.DoubleVar(value=0.05),
            'tilt_kp': tk.DoubleVar(value=1.0),
            'tilt_ki': tk.DoubleVar(value=0.1),
            'tilt_kd': tk.DoubleVar(value=0.05),
            
            # 检测参数
            'confidence_threshold': tk.DoubleVar(value=0.5),
            'detection_timeout': tk.DoubleVar(value=1.0),
            'min_confidence': tk.DoubleVar(value=0.3),
            
            # 舵机参数
            'max_speed': tk.DoubleVar(value=200.0),
            'smoothing': tk.DoubleVar(value=0.8),
        }
        
        # 滑块控件引用
        self.sliders = {}
        self.value_labels = {}
        
    def show(self):
        """显示调节窗口"""
        if self.window is not None:
            self.window.lift()
            return
            
        self.window = tk.Toplevel()
        self.window.title("实时参数调节器")
        self.window.geometry("500x700")
        self.window.resizable(True, True)
        
        # 设置窗口图标和属性
        self.window.attributes('-topmost', True)  # 保持在最前
        
        self.setup_ui()
        self.is_active = True
        
        # 启动参数更新线程
        self.start_update_thread()
        
        # 绑定关闭事件
        self.window.protocol("WM_DELETE_WINDOW", self.hide)
        
    def hide(self):
        """隐藏调节窗口"""
        if self.window is not None:
            self.is_active = False
            self.window.withdraw()
            
    def close(self):
        """关闭调节窗口"""
        self.is_active = False
        if self.window is not None:
            self.window.destroy()
            self.window = None
            
    def setup_ui(self):
        """设置用户界面"""
        # 主框架
        main_frame = ttk.Frame(self.window, padding="10")
        main_frame.pack(fill=tk.BOTH, expand=True)
        
        # 创建滚动画布
        canvas = tk.Canvas(main_frame)
        scrollbar = ttk.Scrollbar(main_frame, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)
        
        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )
        
        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        
        # 标题
        title_label = ttk.Label(scrollable_frame, text="实时参数调节器", 
                               font=('Arial', 14, 'bold'))
        title_label.pack(pady=(0, 20))
        
        # PID参数组
        self.create_pid_group(scrollable_frame)
        
        # 检测参数组
        self.create_detection_group(scrollable_frame)
        
        # 舵机参数组
        self.create_servo_group(scrollable_frame)
        
        # 控制按钮组
        self.create_control_group(scrollable_frame)
        
        # 打包滚动组件
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        
        # 绑定鼠标滚轮
        def _on_mousewheel(event):
            canvas.yview_scroll(int(-1*(event.delta/120)), "units")
        canvas.bind_all("<MouseWheel>", _on_mousewheel)
        
    def create_pid_group(self, parent):
        """创建PID参数组"""
        pid_frame = ttk.LabelFrame(parent, text="PID控制参数", padding="10")
        pid_frame.pack(fill=tk.X, pady=(0, 10))
        
        # 水平轴PID
        pan_frame = ttk.LabelFrame(pid_frame, text="水平轴 (Pan)", padding="5")
        pan_frame.pack(fill=tk.X, pady=(0, 5))
        
        self.create_slider_group(pan_frame, [
            ('pan_kp', 'Kp (比例)', 0.0, 5.0, 0.1),
            ('pan_ki', 'Ki (积分)', 0.0, 2.0, 0.01),
            ('pan_kd', 'Kd (微分)', 0.0, 1.0, 0.01),
        ])
        
        # 垂直轴PID
        tilt_frame = ttk.LabelFrame(pid_frame, text="垂直轴 (Tilt)", padding="5")
        tilt_frame.pack(fill=tk.X, pady=(5, 0))
        
        self.create_slider_group(tilt_frame, [
            ('tilt_kp', 'Kp (比例)', 0.0, 5.0, 0.1),
            ('tilt_ki', 'Ki (积分)', 0.0, 2.0, 0.01),
            ('tilt_kd', 'Kd (微分)', 0.0, 1.0, 0.01),
        ])
        
    def create_detection_group(self, parent):
        """创建检测参数组"""
        detection_frame = ttk.LabelFrame(parent, text="检测参数", padding="10")
        detection_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.create_slider_group(detection_frame, [
            ('confidence_threshold', '置信度阈值', 0.1, 1.0, 0.01),
            ('detection_timeout', '检测超时(秒)', 0.1, 5.0, 0.1),
            ('min_confidence', '最小置信度', 0.1, 1.0, 0.01),
        ])
        
    def create_servo_group(self, parent):
        """创建舵机参数组"""
        servo_frame = ttk.LabelFrame(parent, text="舵机控制参数", padding="10")
        servo_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.create_slider_group(servo_frame, [
            ('max_speed', '最大速度', 50, 500, 10),
            ('smoothing', '平滑系数', 0.1, 1.0, 0.1),
        ])
        
    def create_control_group(self, parent):
        """创建控制按钮组"""
        control_frame = ttk.Frame(parent)
        control_frame.pack(fill=tk.X, pady=(10, 0))
        
        # 预设按钮
        preset_frame = ttk.LabelFrame(control_frame, text="快速预设", padding="5")
        preset_frame.pack(fill=tk.X, pady=(0, 10))
        
        button_frame = ttk.Frame(preset_frame)
        button_frame.pack()
        
        ttk.Button(button_frame, text="快速响应", 
                  command=lambda: self.apply_preset("fast")).pack(side=tk.LEFT, padx=2)
        ttk.Button(button_frame, text="平滑跟踪", 
                  command=lambda: self.apply_preset("smooth")).pack(side=tk.LEFT, padx=2)
        ttk.Button(button_frame, text="高精度", 
                  command=lambda: self.apply_preset("precise")).pack(side=tk.LEFT, padx=2)
        ttk.Button(button_frame, text="重置", 
                  command=self.reset_to_defaults).pack(side=tk.LEFT, padx=2)
        
        # 保存/载入按钮
        file_frame = ttk.Frame(control_frame)
        file_frame.pack(fill=tk.X)
        
        ttk.Button(file_frame, text="保存参数", 
                  command=self.save_parameters).pack(side=tk.LEFT, padx=2)
        ttk.Button(file_frame, text="载入参数", 
                  command=self.load_parameters).pack(side=tk.LEFT, padx=2)
        ttk.Button(file_frame, text="关闭窗口", 
                  command=self.hide).pack(side=tk.RIGHT, padx=2)
        
    def create_slider_group(self, parent, params):
        """创建滑块组"""
        for param_name, label, min_val, max_val, resolution in params:
            self.create_slider(parent, param_name, label, min_val, max_val, resolution)
            
    def create_slider(self, parent, param_name, label, min_val, max_val, resolution):
        """创建单个滑块"""
        frame = ttk.Frame(parent)
        frame.pack(fill=tk.X, pady=2)
        
        # 标签
        label_widget = ttk.Label(frame, text=label, width=15)
        label_widget.pack(side=tk.LEFT)
        
        # 滑块
        slider = ttk.Scale(frame, from_=min_val, to=max_val, 
                          variable=self.params[param_name],
                          orient=tk.HORIZONTAL, length=200)
        slider.pack(side=tk.LEFT, padx=(5, 5), fill=tk.X, expand=True)
        
        # 数值标签
        value_label = ttk.Label(frame, text=f"{self.params[param_name].get():.3f}", width=8)
        value_label.pack(side=tk.RIGHT)
        
        # 保存引用
        self.sliders[param_name] = slider
        self.value_labels[param_name] = value_label
        
        # 绑定更新事件
        self.params[param_name].trace_add('write', 
                                         lambda *args, pname=param_name: self.on_parameter_changed(pname))
        
    def on_parameter_changed(self, param_name):
        """参数变化时的回调"""
        # 更新数值标签
        value = self.params[param_name].get()
        self.value_labels[param_name].config(text=f"{value:.3f}")
        
        # 调用更新回调
        if self.update_callback:
            self.update_callback(param_name, value)
            
    def apply_preset(self, preset_name):
        """应用预设参数"""
        presets = {
            "fast": {
                'pan_kp': 2.0, 'pan_ki': 0.5, 'pan_kd': 0.2,
                'tilt_kp': 2.0, 'tilt_ki': 0.5, 'tilt_kd': 0.2,
            },
            "smooth": {
                'pan_kp': 0.8, 'pan_ki': 0.1, 'pan_kd': 0.3,
                'tilt_kp': 0.8, 'tilt_ki': 0.1, 'tilt_kd': 0.3,
            },
            "precise": {
                'pan_kp': 1.2, 'pan_ki': 0.3, 'pan_kd': 0.15,
                'tilt_kp': 1.2, 'tilt_ki': 0.3, 'tilt_kd': 0.15,
            }
        }
        
        if preset_name in presets:
            for param, value in presets[preset_name].items():
                if param in self.params:
                    self.params[param].set(value)
                    
    def reset_to_defaults(self):
        """重置为默认参数"""
        defaults = {
            'pan_kp': 1.0, 'pan_ki': 0.1, 'pan_kd': 0.05,
            'tilt_kp': 1.0, 'tilt_ki': 0.1, 'tilt_kd': 0.05,
            'confidence_threshold': 0.5, 'detection_timeout': 1.0,
            'min_confidence': 0.3, 'max_speed': 200.0,
            'smoothing': 0.8,
        }
        
        for param, value in defaults.items():
            if param in self.params:
                self.params[param].set(value)
                
    def save_parameters(self):
        """保存参数到文件"""
        params_dict = {name: var.get() for name, var in self.params.items()}
        
        try:
            with open("realtime_tuner_params.json", "w", encoding="utf-8") as f:
                json.dump(params_dict, f, indent=2, ensure_ascii=False)
            print("参数已保存到 realtime_tuner_params.json")
        except Exception as e:
            print(f"保存参数失败: {e}")
            
    def load_parameters(self):
        """从文件载入参数"""
        try:
            if os.path.exists("realtime_tuner_params.json"):
                with open("realtime_tuner_params.json", "r", encoding="utf-8") as f:
                    params_dict = json.load(f)
                
                for name, value in params_dict.items():
                    if name in self.params:
                        self.params[name].set(value)
                        
                print("参数已从 realtime_tuner_params.json 载入")
            else:
                print("参数文件不存在")
        except Exception as e:
            print(f"载入参数失败: {e}")
            
    def get_current_parameters(self) -> Dict:
        """获取当前所有参数值"""
        return {name: var.get() for name, var in self.params.items()}
        
    def set_parameters(self, params_dict: Dict):
        """设置参数值"""
        for name, value in params_dict.items():
            if name in self.params:
                self.params[name].set(value)
                
    def start_update_thread(self):
        """启动参数更新线程"""
        if self.update_thread is None or not self.update_thread.is_alive():
            self.update_thread = threading.Thread(target=self.update_loop, daemon=True)
            self.update_thread.start()
            
    def update_loop(self):
        """参数更新循环"""
        while self.is_active:
            try:
                # 可以在这里添加实时状态显示等功能
                time.sleep(0.1)
            except Exception as e:
                print(f"参数更新线程错误: {e}")
                break

# 测试代码
if __name__ == "__main__":
    def test_callback(param_name, value):
        print(f"参数更新: {param_name} = {value}")
    
    root = tk.Tk()
    root.withdraw()  # 隐藏主窗口
    
    tuner = RealtimeTuner(update_callback=test_callback)
    tuner.show()
    
    root.mainloop()
