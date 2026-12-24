# G2 GDK Python 二次封装工具集

本目录提供 **Agibot G2** 机器人（GDK 4.x / G2 软件 2.5.x）的 Python 二次封装模块、只读示例脚本以及主机配置与有线/无线网络切换文档。

---

## 一、文件结构

| 文件 / 目录 | 核心类 | 功能说明 |
|---|---|---|
| `gdk_session.py` | `GDKHandle` | 进程级 GDK 初始化/退出统一管理（多模块同进程共存不冲突） |
| `g2robot.py` | `G2Robot` | 关节/末端状态读取、点位与伺服控制、OP3/夹爪/灵巧手、TCP/负载/阻抗/碰撞配置、清错 |
| `g2camera.py` | `G2Camera` | 29 路相机取图、RGB-D 时间同步、`get_image_shape`/`get_image_latency`、伪彩深度预览 |
| `g2tf.py` | `G2TF` | 19 项静态传感器外参、动态 TF 树查询、纯 NumPy 矩阵/点云变换工具 |
| `g2slam.py` | `G2Slam` | 地图管理、SLAM 建图与高精定位、多模式导航（普通/高精/全向/相对）、底盘速度控制 |
| `g2interaction.py` | `G2Interaction` | TTS 语音播报、音频/视频播放、音量语言设置、ASR 回调、机身灯带控制 |
| `g2sensors.py` | `G2Imu`、`G2Lidar`、`G2Ultrasonic` | IMU、激光雷达（直接解析 NumPy 点云）、超声波雷达 |
| `g2objects.py` | `G2ObjectManager` | 运动规划场景碰撞障碍物管理（添加/更新/删除长方体障碍物） |
| `main.py` | — | 只读示例脚本：一次性读取左右臂/腰部/头部/末端关节、末端位姿与地图导航点 |
| `__init__.py` | — | 导出全部类，支持按包导入或单文件直接运行 |
| `GDK_HOST_SETUP_GUIDE.md` | — | 开发主机下载 GDK、适配多版本 Python 环境、配置 `use_gdk` 与排错教程 |
| `网络/` | — | 有线/无线网络切换教程、日常速查与配置备份迁移说明 |

---

## 二、运行前提（任意 Python 3.10~3.13 环境通用）

打开终端后，先激活你的 Conda / venv 环境，再按当前连接方式加载 GDK 环境：

```bash
use_gdk        # 有线模式
# 或
use_gdk_wifi   # 无线模式
```

然后即可直接运行任意脚本做只读自检（所有文件的 `__main__` 均默认为**只读查询**，不会触发机械运动）：

```bash
python main.py
python g2robot.py
python g2camera.py
python g2tf.py
python g2slam.py
python g2interaction.py
python g2sensors.py
python g2objects.py
```

---

## 三、快速上手示例

### 1. 同进程同时使用机器人 + 相机 + TF

```python
from g2robot import G2Robot
from g2camera import G2Camera
from g2tf import G2TF

with G2Robot() as robot, G2Camera(init_wait_sec=2.0) as cam, G2TF(init_wait_sec=1.0) as tf:
    print("末端型号:", robot.get_whole_body_status(["left_end_model", "right_end_model"]))
    color, depth, ts_c, ts_d = cam.get_rgbd_pair("head_color", "head_depth")
    head_to_base = tf.get_head_rgbd_to_base_link()
```

### 2. 控制末端夹爪 / 灵巧手（支持单侧或双侧）

```python
from g2robot import G2Robot

with G2Robot() as robot:
    # 支持 "open" / "close" 或弧度列表（例如 op3_maier: [-0.91, 0.0]）
    robot.move_end_effector_joint("left", "open")
    robot.move_end_effector_joint("left", "close")
    # 也可通过 move_hand_joint 按需指定单侧或双侧
    robot.move_hand_joint(left_position="open")
```

### 3. 常用运控状态与参数接口

```python
with G2Robot() as robot:
    print("运控状态:", robot.get_motion_control_status())
    print("TCP偏移:", robot.get_tcp_transform())
    print("负载参数:", robot.get_payload())
    print("碰撞检测:", robot.get_collision_detection_config())
    # 出现报错时清错
    # robot.clear_hal_error()
    # robot.clear_motion_control_error()
```

### 4. 语音播报与灯带控制

```python
from g2interaction import G2Interaction

with G2Interaction() as inter:
    inter.set_volume(50)
    inter.play_tts("任务开始")
    inter.set_led_strip(strips=["head"], rgb=(0, 200, 255), mode="sine_breath")
```

### 5. 激光雷达点云与 IMU

```python
from g2sensors import G2Imu, G2Lidar

with G2Imu() as imu, G2Lidar() as lidar:
    print("底盘 IMU:", imu.get_latest("chassis"))
    points = lidar.get_latest_points("front")  # NumPy (N, 4): x, y, z, intensity
```
