# 全新开发主机配置 Agibot GDK 完整教程（多 Python 环境通用版）

本文档适用于：**一台全新的 Ubuntu 开发主机**，需要连接智元 G2 机器人、下载匹配版本的 GDK、并配置为**所有 Conda / uv / venv / 系统 Python 环境通用**（不再绑死单一环境）。

---

## 一、配置前检查（网络与版本对齐）

> **核心原则**：开发机的 GDK 版本必须与机器人本体的 GDK 版本一致（例如机器人系统 `2.5.1` 对应 `GDK 4.2.7`）。**最稳妥的方式就是直接从机器人本体下载，不用自己去猜版本号。**

1. **确认网络连通**（有线直连常用 IP 为 `10.42.1.101`，无线按实际局域网 IP 替换）：

```bash
ROBOT_IP=10.42.1.101
ping -c 3 $ROBOT_IP
```

2. **确认机器人端的 GDK 下载服务（8849 端口）与版本**：

```bash
curl -s http://$ROBOT_IP:8849/
# 或 SSH 进机器人查看版本：
# ssh agi@10.42.1.101 "cat /home/agi/app/gdk/version"
```

---

## 二、从机器人下载并安装 GDK（到 `~/.cache/agibot/app`）

在全新开发机终端执行以下 5 行命令（会自动下载与机器人**完全一致**的 GDK 本体和 DDS 域配置文件）：

```bash
ROBOT_IP=10.42.1.101
GDK_HOME=~/.cache/agibot
mkdir -p "$GDK_HOME"

# 如果之前装过旧版本，建议先备份再替换
[ -d "$GDK_HOME/app" ] && mv "$GDK_HOME/app" "$GDK_HOME/app_bak_$(date +%Y%m%d_%H%M%S)"

# 1. 下载并解压官方 GDK 客户端包
curl --noproxy '*' -fL -o "$GDK_HOME/server_installer.tar.gz" "http://${ROBOT_IP}:8849/server_installer.tar.gz"
tar -zxf "$GDK_HOME/server_installer.tar.gz" -C "$GDK_HOME"
rm -f "$GDK_HOME/server_installer.tar.gz"

# 2. 下载机器人对应的 DDS 域配置（保证能发现机器人 DDS 节点）
mkdir -p "$GDK_HOME/app/conf/dds"
curl --noproxy '*' -sSf -o "$GDK_HOME/app/conf/dds/gdk_ros_domain.xml" "http://${ROBOT_IP}:8849/gdk_ros_domain.xml"

# 3. 确认下载到的版本
cat "$GDK_HOME/app/gdk/version"
```

> **提示**：加 `--noproxy '*'` 是为了防止主机开启了 Clash 等代理时把局域网 `10.42.1.101` 流量误走代理导致 `503` 报错。

---

## 三、核心步骤：适配多个 Python 版本（3.10 / 3.11 / 3.12 / 3.13 共享）

### 为什么要做这一步？

官方下载下来的 `~/.cache/agibot/app/gdk/lib/agibot_gdk/` 目录里，默认**只带一个 Python 3.10** 的动态库：

```text
agibot_gdk.cpython-310-x86_64-linux-gnu.so
```

所以如果你在 Python 3.11 / 3.12 / 3.13 的环境里 `import agibot_gdk`，Python 会找不到对应版本号的 `.so` 而报 `ModuleNotFoundError`。

### 怎么一次搞定所有环境？

**原理**：Python 在导入 C 扩展包时，会自动按当前解释器版本去同目录下找对应文件名（`cpython-310` / `cpython-311` / `cpython-312` / `cpython-313`）。  
只要把各版本的 `.so` 都编译一份，放进同一个共享目录 `~/.cache/agibot/app/gdk/lib/agibot_gdk/`，以后**无论切到哪个 Conda / uv / venv 环境**，只要 `PYTHONPATH` 指向这里，就能直接 `import agibot_gdk`！

### 操作步骤

1. **先安装编译工具**（全新 Ubuntu 主机只需做一次）：

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake ninja-build
```

2. **为你需要用到的每个 Python 版本各编译一次**（下面以 `3.11` 为例，`3.12`/`3.13` 换一下对应环境的 `python` 路径即可）：

```bash
# 进入 GDK 自带的 pybind 源码目录
cd ~/.cache/agibot/app/gdk/build_dep/python/pybind

# 假设目标环境是 conda 的 py311（没有就先 conda create -n py311 python=3.11 -y）
conda activate py311

# 安装编译期依赖（仅首次需要；离线时可从已有环境复用）
pip install -U setuptools wheel pybind11 cmake ninja

# 编译生成 .whl 到指定目录（同时留作以后 uv 项目离线安装备份）
mkdir -p ~/.cache/agibot/wheels
pip wheel --no-build-isolation --no-deps -w ~/.cache/agibot/wheels .
```

3. **把编译好的 `.so` 提取进共享目录 `~/.cache/agibot/app/gdk/lib/agibot_gdk/`**：

```bash
# 从刚打好的 whl 中把 cpython-311*.so 解压到共享目录
unzip -o -j ~/.cache/agibot/wheels/agibot_gdk-*-cp311-*.whl \
  'agibot_gdk/agibot_gdk.cpython-*.so' \
  -d ~/.cache/agibot/app/gdk/lib/agibot_gdk/
```

如果你还需要 Python 3.12 / 3.13，重复第 2、3 步（分别切换对应版本的 Python 执行一次 `pip wheel` 和 `unzip`）即可。

完成后检查共享目录：

```bash
ls -lh ~/.cache/agibot/app/gdk/lib/agibot_gdk/
```

应该能看到类似下面这样多版本并存：

```text
__init__.py
dds.py
agibot_gdk.cpython-310-x86_64-linux-gnu.so
agibot_gdk.cpython-311-x86_64-linux-gnu.so
agibot_gdk.cpython-312-x86_64-linux-gnu.so
agibot_gdk.cpython-313-x86_64-linux-gnu.so
```

---

## 四、配置一键命令 `use_gdk`（写入 `~/.bashrc`）

执行以下命令，把 `use_gdk` 别名写入 `~/.bashrc`：

```bash
cat <<'EOF' >> ~/.bashrc

# Agibot GDK shared multi-Python activation
alias use_gdk='source ~/.cache/agibot/app/env.sh && export GLOG_log_dir=/tmp LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6'
EOF

# 立即在当前终端生效
source ~/.bashrc
```

### 这条别名里的 3 件事分别干什么用？

| 语句 | 作用 |
|---|---|
| `source ~/.cache/agibot/app/env.sh` | 把 GDK 的 C++ 动态库目录加入 `LD_LIBRARY_PATH`，把共享的 `gdk/lib` 加入 `PYTHONPATH` |
| `export GLOG_log_dir=/tmp` | 把 GDK 自动生成的 `python3.11.log.INFO.*` 日志丢进 `/tmp`，避免把你的项目目录塞满日志文件 |
| `export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6` | 强制优先加载 Ubuntu 系统新版 `libstdc++`，避免 Conda `base`（如 Python 3.13）自带旧版 `libstdc++` 报 `GLIBCXX_3.4.30 not found` |

> **小提示**：不要把 `source ~/.cache/agibot/app/env.sh` 直接裸写在 `~/.bashrc` 里每次开机自动执行，因为它的 `LD_LIBRARY_PATH` 里包含机器人端自带的库，可能会干扰主机上其他不相关程序（如 ffmpeg、ROS、系统 GUI 软件）。用 `use_gdk` 按需在需要控机器人的终端里敲一下最干净。

---

## 五、日常使用方式（3 种常见场景）

### 场景 1：任意 Conda 环境直接控机器人

```bash
conda activate 任意你的环境名    # 3.10 / 3.11 / 3.12 / 3.13 都可以
use_gdk
python your_script.py
```

### 场景 2：项目自己的 `uv` / `.venv` 虚拟环境

有两种选择，二选一即可：

- **轻量方式（不往 `.venv` 里装包）**：
  ```bash
  source .venv/bin/activate
  use_gdk
  python your_script.py
  ```
- **独立封装方式（项目需要打包迁移到别人电脑）**：
  把第 3 步打出来的 `~/.cache/agibot/wheels/agibot_gdk-*.whl` 放进项目的 `wheels/` 目录，并在 `pyproject.toml` 里指向本地 wheel，同时在项目启动脚本 `run.sh` 里写：
  ```bash
  source ~/.cache/agibot/app/env.sh
  export GLOG_log_dir=/tmp
  export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6
  exec .venv/bin/python "$@"
  ```

### 场景 3：新主机最小只读联调验证命令

配置完之后，在任意环境下跑下面一行（**纯只读，不会让机器人动**）：

```bash
use_gdk
python -c "import agibot_gdk as g; assert g.gdk_init()==g.GDKRes.kSuccess; r=g.Robot(); print('末端型号:', r.get_whole_body_status()['left_end_model'], r.get_whole_body_status()['right_end_model']); g.gdk_release()"
```

如果能正常打印出末端型号（如 `op3_maier` / `omnipicker` / `o10_t2`）且无报错，就说明 **Python 绑定 + 动态库 + DDS 通信全链路打通**！

---

## 六、以后机器人系统升级后，开发机怎么同步升级？

当机器人系统升级（例如 `2.4.x -> 2.5.1`）导致 GDK 版本变化时：

1. 重跑 **第二节**（自动备份旧 `app`，从机器人下载新版 `app`）。
2. 重跑 **第三节**（重新编译你常用的 Python 版本的 `.so` 放进 `~/.cache/agibot/app/gdk/lib/agibot_gdk/`）。
3. `~/.bashrc` 里的 `use_gdk` **不需要改**，新开终端直接 `use_gdk` 即可使用新版 GDK。
4. 如果某个 `uv` 项目自己锁死了旧版 `wheels/agibot_gdk-*.whl`，顺手把新版 `.whl` 替换进去并执行 `uv sync --offline`。

---

## 七、常见报错速查表

| 报错现象 | 原因 | 解决方法 |
|---|---|---|
| `use_gdk: 未找到命令` | 终端是在写入 `~/.bashrc` 之前打开的 | 执行 `source ~/.bashrc`，或新开一个终端窗口 |
| `ModuleNotFoundError: No module named 'agibot_gdk'` | 1. 忘了敲 `use_gdk`；<br>2. 当前 Python 版本没有对应的 `cpython-3xx.so` | 先敲 `use_gdk`；检查 `python -V` 与 `ls ~/.cache/agibot/app/gdk/lib/agibot_gdk/` 是否匹配 |
| `ImportError: .../libstdc++.so.6: version 'GLIBCXX_3.4.30' not found` | Conda 环境自带的 `libstdc++` 太老 | 确认已通过 `use_gdk` 生效 `LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6` |
| `curl` 下载报 `503` 或连不上 `10.42.1.101` | 系统代理劫持了局域网地址 | 命令加 `--noproxy '*'`，或先 `unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY` |
| `GDK 初始化成功` 但一直收不到机器人状态 / 超时 | 1. 开发机与机器人不在同一网段或防火墙拦截 DDS UDP；<br>2. `gdk_ros_domain.xml` 缺失 | 确认 `ping 10.42.1.101` 通、检查 `~/.cache/agibot/app/conf/dds/gdk_ros_domain.xml` 存在、关闭或放行防火墙 `ufw` |
| `RuntimeError: Failed to get end state` | 机器人当前仅安装了单侧夹爪，底层未发布完整 `end_state` 主题 | 控制单侧夹爪请用 GDK 4.x 的 `move_end_effector_joint(positions, velocities, "left_tool")`（无需读 `get_end_state`） |
| 项目目录出现大量 `python3.11.log.INFO.*` | 未设置 `GLOG_log_dir=/tmp` | 使用 `use_gdk` 启动；已有日志文件可直接 `rm -f python3.*.log.INFO.* python3.*.INFO` 清理 |
