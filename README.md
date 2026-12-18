# G2 GDK 4.2.7 二次封装工具集

本目录是在原 GDK 2.x 二次封装基础上，全面升级适配 **Agibot GDK 4.2.7（G2 软件 2.5.x）** 后的常用模块集合。  
原 2.x 原始代码已完整备份至同级目录：`../gdk_2.x_backup_20261218/`。

---

## 一、文件结构（扁平直观）

| 文件 | 核心类 | 功能说明 | 状态 |
|---|---|---|---|
| `gdk_session.py` | `GDKHandle` | 进程级 GDK 初始化/退出统一管理（多模块同进程共存不冲突） | 新增（核心底座） |
| `g2robot.py` | `G2Robot` | 关节/末端状态读取、点位与伺服控制、OP3/夹爪/灵巧手、TCP/负载/阻抗/碰撞配置、清错 | 升级 4.2.7 |
| `g2camera.py` | `G2Camera` | 29 路相机取图、RGB-D 时间同步、`get_image_shape`/`get_image_latency`、伪彩深度预览 | 升级 4.2.7 |
| `g2tf.py` | `G2TF` | 19 项静态传感器外参、动态 TF 树查询、纯 NumPy 矩阵/点云变换工具 | 升级 4.2.7 |
| `g2slam.py` | `G2Slam` | 地图管理、SLAM 建图与高精定位、多模式导航（普通/高精/全向/相对）、底盘速度控制 | 升级 4.2.7 |
| `g2interaction.py` | `G2Interaction` | TTS 语音播报、音频/视频播放、音量语言设置、ASR 回调、机身灯带控制 | 新增（4.2.7 补全） |
| `g2sensors.py` | `G2Imu`、`G2Lidar`、`G2Ultrasonic` | IMU、激光雷达（直接解析 NumPy 点云）、超声波雷达 | 新增（4.2.7 补全） |
| `g2objects.py` | `G2ObjectManager` | 运动规划场景碰撞障碍物管理（添加/更新/删除长方体障碍物） | 新增（4.2.7 补全） |
| `__init__.py` | — | 导出全部类，支持按包导入或单文件直接运行 | 新增 |
| `GDK_HOST_SETUP_GUIDE.md` | — | 全新开发主机下载 GDK、适配多版本 Python 环境、配置 `use_gdk` 与排错教程 | 新增 |

---

## 二、运行前提（任意 Python 3.10~3.13 环境通用）

打开终端后，先激活你想要用的任意 Conda / venv 环境，再执行一次：

```bash
use_gdk
```

然后即可直接运行任意脚本做只读自检（所有文件的 `__main__` 均默认为**只读查询**，不会触发机械运动）：

```bash
cd /home/hjadmin/baiyuanyuan/g2_data/gdk_4.2.7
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

### 1. 同进程同时使用机器人 + 相机 + TF（不再报重复初始化错）

```python
from g2robot import G2Robot
from g2camera import G2Camera
from g2tf import G2TF

with G2Robot() as robot, G2Camera(init_wait_sec=2.0) as cam, G2TF(init_wait_sec=1.0) as tf:
    print("末端型号:", robot.get_whole_body_status(["left_end_model", "right_end_model"]))
    color, depth, ts_c, ts_d = cam.get_rgbd_pair("head_color", "head_depth")
    head_to_base = tf.get_head_rgbd_to_base_link()
```

### 2. 控制 OP3 夹爪（单侧安装也可用）

```python
from g2robot import G2Robot

with G2Robot() as robot:
    # 推荐：直接使用 GDK 4.2.7 接口，支持 "open" / "close" 或弧度列表（op3_maier: [-0.91, 0.0]）
    robot.move_end_effector_joint("left", "open")
    robot.move_end_effector_joint("left", "close")
    # 或兼容旧写法（已修复单侧未接夹爪报错的问题）
    robot.move_hand_joint(left_position="open")
```

### 3. 常用 4.2.7 新增运控接口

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

---

## 四、对比旧版 GDK 2.x 的主要修复点

1. **多模块共存崩溃**：旧版 4 个文件各自调用 `gdk_init()` / `gdk_release()`；新版统一走 `gdk_session.GDKHandle`。
2. **OP3（`op3_maier`）与单侧夹爪**：旧版 `JOINT_LIMITS` 同名键互相覆盖，且 `move_hand_joint` 即使只控制左手也会强制检查右手型号；新版已支持 `op3_maier`（`[-0.91, 0.0]`）并按需校验单侧，默认走 `move_end_effector_joint()`，解决旧版 `move_ee_pos()` 在手臂运动后不动作的问题。
3. **伺服插值与控频 Bug**：修复总步数为 1 时下发 `t=0` 原地不动、纯旋转单帧跳变、`time.sleep` 累计时间漂移、底层非零错误码静默吞掉等问题。
4. **相机 & TF 补全**：补全 GDK 4.2.7 全部 29 路相机与 19 项外参；`g2tf.py` 去掉了对 `scipy` 的强依赖；`g2camera.py` 修复纯文件名保存报错问题。
5. **补齐官方 4.2.7 其他模块**：新增 `g2interaction.py`、`g2sensors.py`、`g2objects.py`，以及官方参考路径 `~/.cache/agibot/app/gdk/examples/python/` 中涵盖的主要能力。
