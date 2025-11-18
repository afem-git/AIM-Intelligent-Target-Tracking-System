# 🎯 简化瞄准系统 V1.1

一个基于YOLO目标检测和舵机控制的智能跟踪系统，具有直观的GUI界面和强大的跨平台支持。

![Version](https://img.shields.io/badge/Version-1.1-brightgreen.svg)
![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20macOS-blue.svg)
![Python](https://img.shields.io/badge/Python-3.7%2B-yellow.svg)
![License](https://img.shields.io/badge/License-Educational-red.svg)

## 🚀 快速开始

### 一行命令启动
```bash
python launcher_gui.py
```

### 30秒配置完成
1. 选择摄像头(通常为0)
2. 选择串口(Windows: COM4, Linux: /dev/ttyUSB0)
3. 选择目标(0=人, 67=手机)
4. 点击"启动系统"

## ✨ 主要特性

### 🖥️ 可视化配置
- 直观的GUI界面，无需修改代码
- 实时参数调节，即改即用
- 配置保存和加载，方便管理

### 🌍 跨平台支持
- **Windows**: 新控制台窗口启动
- **Linux**: 智能检测GUI环境，自动回退
- **macOS**: Terminal.app支持

### 🔧 模块化设计
- **基础版** (`simple_aim_driver.py`) - 核心功能
- **增强版** (`enhanced_aim_driver.py`) - 高级功能
- **专业版** (`professional_aim_driver.py`) - 完整功能集

### ⚡ 高级功能
- 🎯 PID控制器 - 平滑跟踪
- 🔍 多目标跟踪 - 智能选择
- 📈 运动预测 - 轨迹预测
- 📊 实时监控 - 状态显示
- 🛡️ 安全保护 - 防护机制
- 🎛️ 自动调参 - 智能优化

## 📦 安装与依赖

### 系统要求
- Python 3.7+
- 摄像头设备
- 串口舵机控制器

### 快速安装
```bash
# 安装Python依赖
pip install ultralytics opencv-python pyserial numpy

# Linux额外设置
sudo usermod -a -G dialout $USER  # 串口权限
sudo apt-get install python3-tk   # GUI支持
```

## 📖 使用指南

### 📋 完整文档
- **[文档结构指南](DOCS_GUIDE.md)** - 文档组织和阅读建议 ✨
- **[用户手册](USER_MANUAL.md)** - 详细使用说明
- **[版本历史](VERSION_HISTORY.md)** - 版本更新记录

### 🎯 目标类别
| 目标 | ID | 难度 | 备注 |
|------|----|----- |------|
| 人 | 0 | ⭐⭐⭐⭐⭐ | 推荐使用 |
| 手机 | 67 | ⭐⭐⭐ | 需要良好光照 |
| 自行车 | 1 | ⭐⭐⭐⭐ | 移动目标 |
| 汽车 | 2 | ⭐⭐⭐⭐⭐ | 大目标稳定 |

### 🔧 推荐配置
- **新手**: 启用PID控制器 + 检测监控 + 安全保护
- **进阶**: 添加多目标跟踪 + 运动预测
- **专家**: 启用自动调参 + 所有高级功能

## 🛠️ 故障排除

### 常见问题快速解决

#### 🔧 Linux终端启动问题
```bash
# 运行诊断工具
bash diagnose_linux.sh

# 或运行修复工具
python3 linux_fix_terminal.py
```

#### 📱 摄像头无法打开
1. 检查是否被其他程序占用
2. 尝试不同的ID (0, 1, 2...)
3. 确认驱动程序正常

#### 🔌 串口连接失败
1. **Windows**: 检查设备管理器COM口
2. **Linux**: 检查权限 `groups | grep dialout`
3. 确认舵机控制器供电

## 📁 项目结构

```
V1.1/
├── launcher_gui.py              # 🚀 GUI启动器 [主入口]
├── enhanced_aim_driver.py       # 🎯 增强版驱动 [推荐]
├── simple_aim_driver.py         # 📦 基础版驱动
├── professional_aim_driver.py   # 🏆 专业版驱动
├── coordinate_converter.py      # 📐 坐标转换
├── uservo.py                   # 🤖 舵机控制
├── auto_tuner.py               # 🎛️ 自动调参
├── detection_monitor.py        # 📊 检测监控
├── servo_safety_controller.py  # 🛡️ 安全控制
├── simple_tracker.py           # 🔍 目标跟踪
├── linux_fix_terminal.py       # 🔧 Linux修复工具
├── diagnose_linux.sh           # 🔍 Linux诊断脚本
├── DOCS_GUIDE.md               # 📚 文档结构说明 [新增]
├── USER_MANUAL.md              # 📖 用户手册
├── VERSION_HISTORY.md          # 📋 版本历史
└── README.md                   # 📄 项目说明
```

## 🎮 使用示例

### 基本使用
```python
# 直接运行GUI启动器
python launcher_gui.py

# 或直接运行驱动程序
python enhanced_aim_driver.py
```

### 命令行模式
```bash
# Linux环境直接启动
python3 enhanced_aim_driver.py

# 后台运行
nohup python3 enhanced_aim_driver.py &
```

## 🤝 贡献与支持

### 🐛 问题反馈
如遇问题，请提供：
- 操作系统版本
- Python版本
- 错误信息截图
- 硬件配置

### 🔄 版本更新
- 当前版本: **V1.1 "文档优化"** (2025年6月2日发布)
- 下个版本: **V1.2 "功能增强"** (计划2025年6月底发布)

### 📞 技术支持
- 查看 [用户手册](USER_MANUAL.md) 获取详细帮助
- 使用诊断工具自动检测问题
- 参考 [版本历史](VERSION_HISTORY.md) 了解更新

## ⚖️ 许可协议

本项目仅供学习和研究使用，请遵守相关法律法规。

---

**开始您的智能瞄准之旅！** 🎯✨

*如果这个项目对您有帮助，请给个⭐Star支持一下！*
