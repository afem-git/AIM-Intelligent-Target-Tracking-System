"""
简化瞄准系统 - 可视化启动界面
提供高级功能选择和系统配置
"""
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import json
import os
import subprocess
import sys
import platform
from pathlib import Path
from datetime import datetime
import threading
import importlib.util
import time

class AimSystemLauncher:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("自动瞄准系统 - 启动器")
        self.root.geometry("800x600")
        self.root.resizable(True, True)
          # 配置参数
        self.config = {
            # 基础配置
            "camera_id": 0,
            "serial_port": self.get_default_serial_port(),
            "model_path": "yolov8n.pt",
            "target_class_id": 67,  # cell phone
            
            # 高级功能开关
            "enable_pid_control": False,
            "enable_target_tracking": False,
            "enable_motion_prediction": False,
            "enable_detection_monitor": False,
            "enable_servo_safety": False,
            "enable_auto_tuning": False,
            
            # PID参数
            "pid_params": {
                "pan_kp": 1.0,
                "pan_ki": 0.1,
                "pan_kd": 0.05,
                "tilt_kp": 1.0,
                "tilt_ki": 0.1,
                "tilt_kd": 0.05
            },
            
            # 跟踪参数
            "tracking_params": {
                "max_age": 5,
                "min_hits": 2,
                "iou_threshold": 0.4,
                "confidence_threshold": 0.5
            },
            
            # 舵机参数
            "servo_params": {
                "pan_min": -90,
                "pan_max": 90,
                "tilt_min": -45,
                "tilt_max": 45,
                "max_speed": 200,
                "min_speed": 50
            }
        }
        self.setup_ui()
        self.load_config()
          # 额外初始化
        self.driver_instance = None  # 存储运行中的驱动实例
        self.driver_thread = None    # 存储驱动线程
        self.is_running = False      # 系统运行状态
        self.standalone_tuner = None # 独立的参数调节器实例
    
    def get_default_serial_port(self):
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
        
    def setup_ui(self):
        """设置用户界面"""
        # 主框架
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        
        # 标题
        title_label = ttk.Label(main_frame, text="自动瞄准系统启动器", 
                               font=('Arial', 16, 'bold'))
        title_label.grid(row=0, column=0, columnspan=2, pady=(0, 20))
        
        # 创建左右分栏
        left_frame = ttk.Frame(main_frame)
        left_frame.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(0, 10))
        
        right_frame = ttk.Frame(main_frame)
        right_frame.grid(row=1, column=1, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(10, 0))
        
        main_frame.columnconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(1, weight=1)
        
        # 左侧：基础配置
        self.setup_basic_config(left_frame)
        
        # 右侧：高级功能
        self.setup_advanced_features(right_frame)
          # 底部按钮
        button_frame = ttk.Frame(main_frame)
        button_frame.grid(row=2, column=0, columnspan=2, pady=(20, 0), sticky=(tk.W, tk.E))
        
        # 启动模式选择
        launch_mode_frame = ttk.LabelFrame(button_frame, text="启动模式", padding="5")
        launch_mode_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.launch_mode_var = tk.StringVar(value="current")
        ttk.Radiobutton(launch_mode_frame, text="在当前终端运行（推荐IDE调试）", 
                       variable=self.launch_mode_var, value="current").pack(anchor=tk.W)
        ttk.Radiobutton(launch_mode_frame, text="在新窗口运行（独立运行）", 
                       variable=self.launch_mode_var, value="new_window").pack(anchor=tk.W)
        
        # 控制按钮
        control_frame = ttk.Frame(button_frame)
        control_frame.pack(fill=tk.X)
        ttk.Button(control_frame, text="启动系统", 
                  command=self.launch_system, width=15).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(control_frame, text="参数调节器", 
                  command=self.open_realtime_tuner, width=15).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(control_frame, text="保存配置", 
                  command=self.save_config, width=15).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(control_frame, text="载入配置", 
                  command=self.load_config_file, width=15).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(control_frame, text="退出", 
                  command=self.root.quit, width=15).pack(side=tk.RIGHT)
    
    def setup_basic_config(self, parent):
        """设置基础配置界面"""
        # 基础配置分组
        basic_group = ttk.LabelFrame(parent, text="基础配置", padding="10")
        basic_group.pack(fill=tk.BOTH, expand=True, pady=(0, 10))
        
        # 摄像头ID
        ttk.Label(basic_group, text="摄像头ID:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.camera_var = tk.StringVar(value=str(self.config["camera_id"]))
        ttk.Entry(basic_group, textvariable=self.camera_var, width=15).grid(row=0, column=1, pady=2)
        
        # 串口
        ttk.Label(basic_group, text="串口:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.port_var = tk.StringVar(value=self.config["serial_port"])
        ttk.Entry(basic_group, textvariable=self.port_var, width=15).grid(row=1, column=1, pady=2)
        
        # 模型路径
        ttk.Label(basic_group, text="模型路径:").grid(row=2, column=0, sticky=tk.W, pady=2)
        model_frame = ttk.Frame(basic_group)
        model_frame.grid(row=2, column=1, sticky=(tk.W, tk.E), pady=2)
        self.model_var = tk.StringVar(value=self.config["model_path"])
        ttk.Entry(model_frame, textvariable=self.model_var, width=12).pack(side=tk.LEFT)
        ttk.Button(model_frame, text="选择", width=6, 
                  command=self.select_model).pack(side=tk.RIGHT, padx=(5, 0))
        
        # 目标类别ID
        ttk.Label(basic_group, text="目标类别ID:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.target_var = tk.StringVar(value=str(self.config["target_class_id"]))
        target_frame = ttk.Frame(basic_group)
        target_frame.grid(row=3, column=1, sticky=(tk.W, tk.E), pady=2)
        ttk.Entry(target_frame, textvariable=self.target_var, width=8).pack(side=tk.LEFT)
        ttk.Label(target_frame, text="(67=手机)").pack(side=tk.LEFT, padx=(5, 0))
        
        # 舵机参数
        servo_group = ttk.LabelFrame(parent, text="舵机参数", padding="10")
        servo_group.pack(fill=tk.BOTH, expand=True)
        
        # 水平角度范围
        ttk.Label(servo_group, text="水平角度范围:").grid(row=0, column=0, sticky=tk.W, pady=2)
        pan_frame = ttk.Frame(servo_group)
        pan_frame.grid(row=0, column=1, sticky=(tk.W, tk.E), pady=2)
        self.pan_min_var = tk.StringVar(value=str(self.config["servo_params"]["pan_min"]))
        self.pan_max_var = tk.StringVar(value=str(self.config["servo_params"]["pan_max"]))
        ttk.Entry(pan_frame, textvariable=self.pan_min_var, width=6).pack(side=tk.LEFT)
        ttk.Label(pan_frame, text="到").pack(side=tk.LEFT, padx=5)
        ttk.Entry(pan_frame, textvariable=self.pan_max_var, width=6).pack(side=tk.LEFT)
        
        # 俯仰角度范围
        ttk.Label(servo_group, text="俯仰角度范围:").grid(row=1, column=0, sticky=tk.W, pady=2)
        tilt_frame = ttk.Frame(servo_group)
        tilt_frame.grid(row=1, column=1, sticky=(tk.W, tk.E), pady=2)
        self.tilt_min_var = tk.StringVar(value=str(self.config["servo_params"]["tilt_min"]))
        self.tilt_max_var = tk.StringVar(value=str(self.config["servo_params"]["tilt_max"]))
        ttk.Entry(tilt_frame, textvariable=self.tilt_min_var, width=6).pack(side=tk.LEFT)
        ttk.Label(tilt_frame, text="到").pack(side=tk.LEFT, padx=5)
        ttk.Entry(tilt_frame, textvariable=self.tilt_max_var, width=6).pack(side=tk.LEFT)
        
    def setup_advanced_features(self, parent):
        """设置高级功能界面"""
        # 高级功能分组
        advanced_group = ttk.LabelFrame(parent, text="高级功能", padding="10")
        advanced_group.pack(fill=tk.BOTH, expand=True, pady=(0, 10))
        
        # 功能开关
        self.pid_var = tk.BooleanVar(value=self.config["enable_pid_control"])
        ttk.Checkbutton(advanced_group, text="PID控制器（更平滑的追踪）", 
                       variable=self.pid_var, command=self.on_pid_changed).pack(anchor=tk.W, pady=2)
        
        self.tracking_var = tk.BooleanVar(value=self.config["enable_target_tracking"])
        ttk.Checkbutton(advanced_group, text="多目标跟踪（目标ID维护）", 
                       variable=self.tracking_var).pack(anchor=tk.W, pady=2)
        
        self.prediction_var = tk.BooleanVar(value=self.config["enable_motion_prediction"])
        ttk.Checkbutton(advanced_group, text="运动预测（卡尔曼滤波）", 
                       variable=self.prediction_var).pack(anchor=tk.W, pady=2)
        
        self.monitor_var = tk.BooleanVar(value=self.config["enable_detection_monitor"])
        ttk.Checkbutton(advanced_group, text="检测监控（断续保护）", 
                       variable=self.monitor_var).pack(anchor=tk.W, pady=2)
        
        self.safety_var = tk.BooleanVar(value=self.config["enable_servo_safety"])
        ttk.Checkbutton(advanced_group, text="舵机安全控制（防超调）", 
                       variable=self.safety_var).pack(anchor=tk.W, pady=2)
        
        self.tuning_var = tk.BooleanVar(value=self.config["enable_auto_tuning"])
        ttk.Checkbutton(advanced_group, text="自动参数调优", 
                       variable=self.tuning_var).pack(anchor=tk.W, pady=2)
        
        # PID参数设置
        self.pid_frame = ttk.LabelFrame(parent, text="PID参数", padding="10")
        self.pid_frame.pack(fill=tk.BOTH, expand=True)
        
        # 水平轴PID
        ttk.Label(self.pid_frame, text="水平轴PID:", font=('Arial', 10, 'bold')).grid(row=0, column=0, columnspan=3, sticky=tk.W, pady=(0, 5))
        
        ttk.Label(self.pid_frame, text="Kp:").grid(row=1, column=0, sticky=tk.W)
        self.pan_kp_var = tk.StringVar(value=str(self.config["pid_params"]["pan_kp"]))
        ttk.Entry(self.pid_frame, textvariable=self.pan_kp_var, width=8).grid(row=1, column=1, padx=5)
        
        ttk.Label(self.pid_frame, text="Ki:").grid(row=2, column=0, sticky=tk.W)
        self.pan_ki_var = tk.StringVar(value=str(self.config["pid_params"]["pan_ki"]))
        ttk.Entry(self.pid_frame, textvariable=self.pan_ki_var, width=8).grid(row=2, column=1, padx=5)
        
        ttk.Label(self.pid_frame, text="Kd:").grid(row=3, column=0, sticky=tk.W)
        self.pan_kd_var = tk.StringVar(value=str(self.config["pid_params"]["pan_kd"]))
        ttk.Entry(self.pid_frame, textvariable=self.pan_kd_var, width=8).grid(row=3, column=1, padx=5)
        
        # 垂直轴PID
        ttk.Label(self.pid_frame, text="垂直轴PID:", font=('Arial', 10, 'bold')).grid(row=0, column=3, columnspan=3, sticky=tk.W, pady=(0, 5), padx=(20, 0))
        
        ttk.Label(self.pid_frame, text="Kp:").grid(row=1, column=3, sticky=tk.W, padx=(20, 0))
        self.tilt_kp_var = tk.StringVar(value=str(self.config["pid_params"]["tilt_kp"]))
        ttk.Entry(self.pid_frame, textvariable=self.tilt_kp_var, width=8).grid(row=1, column=4, padx=5)
        
        ttk.Label(self.pid_frame, text="Ki:").grid(row=2, column=3, sticky=tk.W, padx=(20, 0))
        self.tilt_ki_var = tk.StringVar(value=str(self.config["pid_params"]["tilt_ki"]))
        ttk.Entry(self.pid_frame, textvariable=self.tilt_ki_var, width=8).grid(row=2, column=4, padx=5)
        
        ttk.Label(self.pid_frame, text="Kd:").grid(row=3, column=3, sticky=tk.W, padx=(20, 0))
        self.tilt_kd_var = tk.StringVar(value=str(self.config["pid_params"]["tilt_kd"]))
        ttk.Entry(self.pid_frame, textvariable=self.tilt_kd_var, width=8).grid(row=3, column=4, padx=5)
        
        # PID预设按钮
        preset_frame = ttk.Frame(self.pid_frame)
        preset_frame.grid(row=4, column=0, columnspan=6, pady=(10, 0))
        ttk.Button(preset_frame, text="快速响应", command=lambda: self.set_pid_preset("fast")).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="平滑跟踪", command=lambda: self.set_pid_preset("smooth")).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="高精度", command=lambda: self.set_pid_preset("precise")).pack(side=tk.LEFT, padx=2)
        
        self.update_pid_state()
    
    def on_pid_changed(self):
        """PID开关变化时调用"""
        self.update_pid_state()
    
    def update_pid_state(self):
        """更新PID参数界面状态"""
        state = tk.NORMAL if self.pid_var.get() else tk.DISABLED
        for widget in self.pid_frame.winfo_children():
            if isinstance(widget, (ttk.Entry, ttk.Button)):
                widget.configure(state=state)
            elif isinstance(widget, ttk.Frame):
                for child in widget.winfo_children():
                    if isinstance(child, ttk.Button):
                        child.configure(state=state)
    
    def set_pid_preset(self, preset):
        """设置PID预设参数"""
        presets = {
            "fast": {"kp": 2.0, "ki": 0.5, "kd": 0.2},
            "smooth": {"kp": 0.8, "ki": 0.1, "kd": 0.3},
            "precise": {"kp": 1.2, "ki": 0.3, "kd": 0.15}
        }
        
        if preset in presets:
            params = presets[preset]
            self.pan_kp_var.set(str(params["kp"]))
            self.pan_ki_var.set(str(params["ki"]))
            self.pan_kd_var.set(str(params["kd"]))
            self.tilt_kp_var.set(str(params["kp"]))
            self.tilt_ki_var.set(str(params["ki"]))
            self.tilt_kd_var.set(str(params["kd"]))
    
    def select_model(self):
        """选择模型文件"""
        filename = filedialog.askopenfilename(
            title="选择YOLO模型文件",
            filetypes=[("PyTorch模型", "*.pt"), ("所有文件", "*.*")]
        )
        if filename:
            self.model_var.set(filename)
    
    def get_current_config(self):
        """获取当前配置"""
        try:
            config = {
                "camera_id": int(self.camera_var.get()),
                "serial_port": self.port_var.get(),
                "model_path": self.model_var.get(),
                "target_class_id": int(self.target_var.get()),
                
                "enable_pid_control": self.pid_var.get(),
                "enable_target_tracking": self.tracking_var.get(),
                "enable_motion_prediction": self.prediction_var.get(),
                "enable_detection_monitor": self.monitor_var.get(),
                "enable_servo_safety": self.safety_var.get(),
                "enable_auto_tuning": self.tuning_var.get(),
                
                "pid_params": {
                    "pan_kp": float(self.pan_kp_var.get()),
                    "pan_ki": float(self.pan_ki_var.get()),
                    "pan_kd": float(self.pan_kd_var.get()),
                    "tilt_kp": float(self.tilt_kp_var.get()),
                    "tilt_ki": float(self.tilt_ki_var.get()),
                    "tilt_kd": float(self.tilt_kd_var.get())
                },
                
                "servo_params": {
                    "pan_min": float(self.pan_min_var.get()),
                    "pan_max": float(self.pan_max_var.get()),
                    "tilt_min": float(self.tilt_min_var.get()),
                    "tilt_max": float(self.tilt_max_var.get()),
                    "max_speed": self.config["servo_params"]["max_speed"],
                    "min_speed": self.config["servo_params"]["min_speed"]
                },
                
                "tracking_params": self.config["tracking_params"]
            }
            return config        
        except ValueError as e:
            messagebox.showerror("配置错误", f"参数格式错误: {e}")
            return None
    
    def save_config(self):
        """保存配置到文件"""
        config = self.get_current_config()
        if config:
            # 默认保存到当前工作目录的configs文件夹
            config_dir = Path(__file__).parent / "configs"
            config_dir.mkdir(exist_ok=True)
            
            # 设置默认文件名（包含时间戳）
            default_name = f"aim_config_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
            default_path = config_dir / default_name
            
            filename = filedialog.asksaveasfilename(
                title="保存配置文件",
                initialdir=str(config_dir),
                initialfile=default_name,
                defaultextension=".json",
                filetypes=[("JSON文件", "*.json"), ("所有文件", "*.*")]
            )
            if filename:
                try:
                    with open(filename, 'w', encoding='utf-8') as f:
                        json.dump(config, f, indent=4, ensure_ascii=False)
                    messagebox.showinfo("成功", f"配置已保存到:\n{filename}")
                except Exception as e:
                    messagebox.showerror("错误", f"保存失败: {e}")
    def load_config_file(self):
        """从文件载入配置"""
        # 默认打开configs文件夹
        config_dir = Path(__file__).parent / "configs"
        config_dir.mkdir(exist_ok=True)
        
        filename = filedialog.askopenfilename(
            title="载入配置文件",
            initialdir=str(config_dir),
            filetypes=[("JSON文件", "*.json"), ("所有文件", "*.*")]
        )
        if filename:
            try:
                with open(filename, 'r', encoding='utf-8') as f:
                    config = json.load(f)
                self.apply_config(config)
                messagebox.showinfo("成功", f"配置已载入:\n{filename}")
            except Exception as e:
                messagebox.showerror("错误", f"载入失败: {e}")
    def load_config(self):
        """载入默认配置"""
        # 首先尝试从当前目录加载默认配置
        config_file = Path(__file__).parent / "launcher_config.json"
        if config_file.exists():
            try:
                with open(config_file, 'r', encoding='utf-8') as f:
                    config = json.load(f)
                self.apply_config(config)
                return
            except Exception as e:
                print(f"载入默认配置失败: {e}")
        
        # 如果没有默认配置，尝试从configs文件夹加载最新的配置
        config_dir = Path(__file__).parent / "configs"
        if config_dir.exists():
            config_files = list(config_dir.glob("*.json"))
            if config_files:
                # 按修改时间排序，取最新的
                latest_config = max(config_files, key=lambda f: f.stat().st_mtime)
                try:
                    with open(latest_config, 'r', encoding='utf-8') as f:
                        config = json.load(f)
                    self.apply_config(config)
                    print(f"载入最新配置: {latest_config.name}")
                except Exception as e:
                    print(f"载入最新配置失败: {e}")
    def apply_config(self, config):
        """应用配置到界面"""
        self.camera_var.set(str(config.get("camera_id", 0)))
        self.port_var.set(config.get("serial_port", self.get_default_serial_port()))
        self.model_var.set(config.get("model_path", "yolov8n.pt"))
        self.target_var.set(str(config.get("target_class_id", 67)))
        
        self.pid_var.set(config.get("enable_pid_control", False))
        self.tracking_var.set(config.get("enable_target_tracking", False))
        self.prediction_var.set(config.get("enable_motion_prediction", False))
        self.monitor_var.set(config.get("enable_detection_monitor", False))
        self.safety_var.set(config.get("enable_servo_safety", False))
        self.tuning_var.set(config.get("enable_auto_tuning", False))
        
        pid_params = config.get("pid_params", {})
        self.pan_kp_var.set(str(pid_params.get("pan_kp", 1.0)))
        self.pan_ki_var.set(str(pid_params.get("pan_ki", 0.1)))
        self.pan_kd_var.set(str(pid_params.get("pan_kd", 0.05)))
        self.tilt_kp_var.set(str(pid_params.get("tilt_kp", 1.0)))
        self.tilt_ki_var.set(str(pid_params.get("tilt_ki", 0.1)))
        self.tilt_kd_var.set(str(pid_params.get("tilt_kd", 0.05)))
        
        servo_params = config.get("servo_params", {})
        self.pan_min_var.set(str(servo_params.get("pan_min", -90)))
        self.pan_max_var.set(str(servo_params.get("pan_max", 90)))
        self.tilt_min_var.set(str(servo_params.get("tilt_min", -45)))
        self.tilt_max_var.set(str(servo_params.get("tilt_max", 45)))
        self.update_pid_state()
    def launch_system(self):
        """启动瞄准系统"""
        # 获取当前配置
        config = self.get_current_config()
        if not config:
            return
            
        # 保存当前配置到默认位置
        try:
            config_file = Path(__file__).parent / "launcher_config.json"
            with open(config_file, 'w', encoding='utf-8') as f:
                json.dump(config, f, indent=4, ensure_ascii=False)
        except Exception as e:
            print(f"保存配置失败: {e}")
            
        # 准备启动脚本路径
        script_path = Path(__file__).parent / "enhanced_aim_driver.py"
        script_name = script_path.stem
        
        # 判断是否已在运行
        if self.is_running and self.driver_thread and self.driver_thread.is_alive():
            messagebox.showinfo("提示", "系统已在运行中！")
            return
        
        # 使用importlib动态导入enhanced_aim_driver模块
        try:
            # 动态导入模块
            spec = importlib.util.spec_from_file_location(script_name, script_path)
            driver_module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(driver_module)
            
            # 定义线程函数，运行系统
            def run_driver():
                try:
                    # 获取驱动实例但不启动
                    self.driver_instance = driver_module.main(return_instance=True)
                    # 更新运行状态并启用参数调整按钮
                    self.is_running = True
                    self.root.after(0, self.update_ui_for_running_state)
                    # 运行驱动实例
                    self.driver_instance.run()
                except Exception as e:
                    print(f"系统运行出错: {e}")
                finally:
                    # 系统结束后更新UI状态
                    self.is_running = False
                    self.driver_instance = None
                    self.root.after(0, self.update_ui_for_stopped_state)
            
            # 创建并启动线程
            self.driver_thread = threading.Thread(target=run_driver)
            self.driver_thread.daemon = True  # 设为守护线程，主线程退出时自动结束
            self.driver_thread.start()
            
            # 在UI上显示启动信息（去除弹窗，仅打印日志）
            print("系统已在后台线程中启动...")
            # messagebox.showinfo("系统启动", "瞄准系统已启动！\n您可以继续使用参数调节器实时调整参数。")
            
        except Exception as e:
            print(f"启动失败: {e}")
            messagebox.showerror("启动失败", f"无法启动系统: {e}")
    
    def update_ui_for_running_state(self):
        """更新UI为运行状态"""
        # 这里可以根据需要禁用某些按钮或更改UI状态
        pass
    
    def update_ui_for_stopped_state(self):
        """更新UI为停止状态"""
        # 这里可以根据需要恢复按钮状态
        pass
    
    def on_tuner_parameter_update(self, param_name, value):
        """处理参数调节器的参数更新"""
        # 使用字典映射而不是多个if-elif
        param_vars = {
            'pan_kp': self.pan_kp_var,
            'pan_ki': self.pan_ki_var,
            'pan_kd': self.pan_kd_var,
            'tilt_kp': self.tilt_kp_var,
            'tilt_ki': self.tilt_ki_var,
            'tilt_kd': self.tilt_kd_var
        }
        
        try:
            # 如果参数名在字典中，更新对应的变量
            if param_name in param_vars:
                param_vars[param_name].set(str(value))
                print(f"参数 {param_name} 已更新为: {value}")
                
            # 如果系统正在运行，直接更新系统参数
            if self.is_running and self.driver_instance:
                self._update_running_system_params(param_name, value)
        except Exception as e:
            messagebox.showerror("参数更新错误", f"更新参数 {param_name} 失败: {e}")
    
    def _update_running_system_params(self, param_name, value):
        """更新运行中的系统参数"""
        try:
            # 检查系统实例
            if not hasattr(self.driver_instance, 'pan_pid') or not hasattr(self.driver_instance, 'tilt_pid'):
                print("系统实例不可用或PID控制器未初始化")
                return
                
            # 对应参数映射到PID控制器
            if param_name == 'pan_kp' and hasattr(self.driver_instance.pan_pid, 'update_parameters'):
                self.driver_instance.pan_pid.update_parameters(kp=value)
                print(f"已更新系统运行参数: {param_name}={value}")
            elif param_name == 'pan_ki' and hasattr(self.driver_instance.pan_pid, 'update_parameters'):
                self.driver_instance.pan_pid.update_parameters(ki=value)
                print(f"已更新系统运行参数: {param_name}={value}")
            elif param_name == 'pan_kd' and hasattr(self.driver_instance.pan_pid, 'update_parameters'):
                self.driver_instance.pan_pid.update_parameters(kd=value)
                print(f"已更新系统运行参数: {param_name}={value}")
            elif param_name == 'tilt_kp' and hasattr(self.driver_instance.tilt_pid, 'update_parameters'):
                self.driver_instance.tilt_pid.update_parameters(kp=value)
                print(f"已更新系统运行参数: {param_name}={value}")
            elif param_name == 'tilt_ki' and hasattr(self.driver_instance.tilt_pid, 'update_parameters'):
                self.driver_instance.tilt_pid.update_parameters(ki=value)
                print(f"已更新系统运行参数: {param_name}={value}")
            elif param_name == 'tilt_kd' and hasattr(self.driver_instance.tilt_pid, 'update_parameters'):
                self.driver_instance.tilt_pid.update_parameters(kd=value)
                print(f"已更新系统运行参数: {param_name}={value}")
            else:
                print(f"参数 {param_name} 无法在运行中的系统上更新")
        except Exception as e:
            print(f"更新运行中的系统参数失败: {e}")
    
    def run(self):
        """运行启动器"""
        self.root.mainloop()
    def open_realtime_tuner(self):
        """打开实时参数调节器"""
        if self.is_running and self.driver_instance:
            # 如果系统正在运行，使用系统实例的调节器
            if hasattr(self.driver_instance, 'open_realtime_tuner'):
                self.driver_instance.open_realtime_tuner()
            else:
                messagebox.showwarning("提示", "运行中的系统不支持实时参数调节器")
        else:
            # 系统未运行时，创建独立的调节器
            try:
                from realtime_tuner import RealtimeTuner
                if not hasattr(self, 'standalone_tuner') or self.standalone_tuner is None:
                    self.standalone_tuner = RealtimeTuner(update_callback=self.on_tuner_parameter_update)
                self.standalone_tuner.show()
            except Exception as e:
                messagebox.showerror("错误", f"无法打开参数调节器: {e}")

if __name__ == "__main__":
    launcher = AimSystemLauncher()
    launcher.run()
