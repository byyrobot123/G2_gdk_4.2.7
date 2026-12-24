# 机器人 GDK 网络配置备份与迁移

本说明记录将一台已配置好的机器人网络切换方案迁移到另一台 G2 机器人的实际步骤。

当前地址：

| 模式 | 主机 | 机器人 |
| --- | --- | --- |
| 有线 | `10.42.1.190` | `10.42.1.101` |
| 无线 | `192.168.5.4` | `192.168.5.5` |

## 文件角色

| 文件 | 原本存在 | 用途 |
| --- | --- | --- |
| `/home/agi/app/conf/sys/run.conf` | 是 | 当前生效的 GDK 服务发现配置。 |
| `/home/agi/app/conf/dds/fastdds_profile.xml` | 是 | 当前生效的 FastDDS 传输配置，影响相机、TF 等 DDS 数据。 |
| `/home/agi/app/gdk/config/thor_camera_conf.json` | 是 | 相机发布配置；`head_depth.publish` 必须为 `true`。 |
| `run.conf.wired`、`run.conf.wifi` | 否 | 有线和无线的 `run.conf` 模板。 |
| `fastdds_profile.xml.wired`、`fastdds_profile.xml.wifi` | 否 | 有线和无线的 FastDDS 模板。 |
| `switch_gdk_network.sh` | 否 | 根据模式更新模板、覆盖活动文件并重启服务。 |

`run.conf` 和 `fastdds_profile.xml` 永远是活动文件。日常不要手工改它们；修改 IP 时只改切换脚本顶部的 IP，再运行切换脚本。

## 已配置机器：生成迁移备份

在已配置机器人上创建压缩包：

```bash
backup_dir="/home/agi/gdk_network_backup_20260922"
sudo install -d -m 755 "$backup_dir"

sudo tar -C /home/agi/app -czf "$backup_dir/gdk_network_profiles.tar.gz" \
  conf/sys/run.conf \
  conf/sys/run.conf.wired \
  conf/sys/run.conf.wifi \
  conf/sys/switch_gdk_network.sh \
  conf/dds/fastdds_profile.xml \
  conf/dds/fastdds_profile.xml.wired \
  conf/dds/fastdds_profile.xml.wifi \
  gdk/config/thor_camera_conf.json

sudo sha256sum "$backup_dir/gdk_network_profiles.tar.gz"
```

从主机拉取备份：

```bash
mkdir -p /home/hjadmin/baiyuanyuan/gdk_network_backups

env -u LD_LIBRARY_PATH /usr/bin/scp \
  agi@192.168.5.5:/home/agi/gdk_network_backup_20260922/gdk_network_profiles.tar.gz \
  /home/hjadmin/baiyuanyuan/gdk_network_backups/
```

机器人地址变化时，将上述 `192.168.5.5` 替换为源机器实际无线 IP。

## 新机器人：首次迁移

### 1. 备份新机器原始配置

新机器人上先执行：

```bash
backup_dir="/home/agi/gdk_network_factory_backup_20260922"
sudo install -d -m 755 "$backup_dir"

sudo cp -a /home/agi/app/conf/sys/run.conf "$backup_dir/run.conf.original"
sudo cp -a /home/agi/app/conf/dds/fastdds_profile.xml "$backup_dir/fastdds_profile.xml.original"
sudo cp -a /home/agi/app/gdk/config/thor_camera_conf.json "$backup_dir/thor_camera_conf.json.original"
```

当前新机器人已完成此步骤，原始文件保存在：

```text
/home/agi/gdk_network_factory_backup_20260922/
```

### 2. 复制并解压迁移包

在主机推送到新机器人：

```bash
env -u LD_LIBRARY_PATH /usr/bin/scp \
  /home/hjadmin/baiyuanyuan/gdk_network_backups/gdk_network_profiles.tar.gz \
  agi@192.168.5.5:/home/agi/
```

在新机器人解压到临时目录：

```bash
mkdir -p /home/agi/gdk_network_import

tar -tzf /home/agi/gdk_network_profiles.tar.gz
tar -xzf /home/agi/gdk_network_profiles.tar.gz -C /home/agi/gdk_network_import
find /home/agi/gdk_network_import -type f | sort
```

压缩包内还有源机器的活动文件 `run.conf`、`fastdds_profile.xml` 和 `thor_camera_conf.json`。首次迁移时不覆盖新机器的这三份活动文件，只复制以下五个新增文件：

```bash
sudo cp -a /home/agi/gdk_network_import/conf/sys/run.conf.wired \
  /home/agi/app/conf/sys/
sudo cp -a /home/agi/gdk_network_import/conf/sys/run.conf.wifi \
  /home/agi/app/conf/sys/
sudo cp -a /home/agi/gdk_network_import/conf/sys/switch_gdk_network.sh \
  /home/agi/app/conf/sys/

sudo cp -a /home/agi/gdk_network_import/conf/dds/fastdds_profile.xml.wired \
  /home/agi/app/conf/dds/
sudo cp -a /home/agi/gdk_network_import/conf/dds/fastdds_profile.xml.wifi \
  /home/agi/app/conf/dds/
```

当前新机器人已完成此步骤。

### 3. 设置新机器人 IP 并检查脚本

当前新机器地址为有线 `10.42.1.101`、无线 `192.168.5.5`。更新脚本：

```bash
sudo sed -i -E \
  's/^wired_robot_ip=.*/wired_robot_ip="10.42.1.101"/' \
  /home/agi/app/conf/sys/switch_gdk_network.sh

sudo sed -i -E \
  's/^wifi_robot_ip=.*/wifi_robot_ip="192.168.5.5"/' \
  /home/agi/app/conf/sys/switch_gdk_network.sh

grep -nE 'wired_robot_ip|wifi_robot_ip' \
  /home/agi/app/conf/sys/switch_gdk_network.sh

sudo chmod 755 /home/agi/app/conf/sys/switch_gdk_network.sh
sudo bash -n /home/agi/app/conf/sys/switch_gdk_network.sh
```

脚本结尾必须是三条独立命令：

```bash
systemctl restart aorta.service
systemctl restart genie_app.service
echo "[GDK] 已切换到 $mode：机器人 ${robot_ip}；请等待约 30 秒后连接。"
```

### 4. 启用远程深度流

确认新机器头部深度相机对远程客户端发布：

```bash
grep -n -A 2 -B 2 '"name": "head_depth"' \
  /home/agi/app/gdk/config/thor_camera_conf.json
```

必须显示：

```json
"publish": true
```

若为 `false`，先备份再修改为 `true`，然后重启 `genie_app.service`。

当前新机器显示 `"publish": false` 时，在机器人端执行以下命令启用头部深度流：

```bash
camera_config="/home/agi/app/gdk/config/thor_camera_conf.json"
sudo cp -a "$camera_config" "${camera_config}.depth_disabled.bak"

# 只修改 head_depth 配置块紧随其后的 publish 字段。
sudo sed -i '/"name": "head_depth"/,+1 s/"publish": false/"publish": true/' \
  "$camera_config"

grep -n -A 2 -B 2 '"name": "head_depth"' "$camera_config"
sudo systemctl restart genie_app.service
```

确认输出为 `"publish": true` 后，等待约 30 秒再从主机测试。该项与有线、无线无关：两种网络模式下都应保持 `true`。机器人系统升级或恢复相机配置后，需要重新检查这一项。

## 切换网络

机器人静止后，在机器人端执行：

```bash
sudo /home/agi/app/conf/sys/switch_gdk_network.sh wifi
# 或
sudo /home/agi/app/conf/sys/switch_gdk_network.sh wired
```

脚本会更新所选模板中的 IP，复制为活动的 `run.conf` 和 `fastdds_profile.xml`，并重启机器人服务。等待约 30 秒。

主机端必须使用与机器人一致的模式：

```bash
# 无线
source /home/hjadmin/.cache/agibot/app/env_wifi.sh

# 有线
source /home/hjadmin/.cache/agibot/app/env.sh
```

主机的无线环境文件应为：

```bash
export LOCATOR_IP="192.168.5.4"
export AORTA_DISCOVERY_URI="http://192.168.5.5:2379"
```

## 验证

机器人端确认运行中的 GDK 服务使用当前机器人地址：

```bash
gdk_pid=$(pgrep -n -f '/home/agi/app/bin/gdk_service')
sudo cat "/proc/$gdk_pid/environ" | tr '\0' '\n' \
  | grep -E 'LOCATOR_IP|AORTA_DISCOVERY_URI'
```

无线模式应为 `192.168.5.5`，有线模式应为 `10.42.1.101`。

主机无线模式检查路由：

```bash
ip route get 192.168.5.5
```

最后运行不执行机械臂动作的 RGB-D 拍照测试：

```bash
cd /home/hjadmin/baiyuanyuan/grasp_vision
python -m grasp_fixed.pipeline capture "第二层第二个"
```

出现“已保存同步 RGB-D 与 TF”表示相机、深度和坐标变换已可用。

## 恢复新机器原始配置

需要恢复新机器迁移前状态时，执行：

```bash
backup_dir="/home/agi/gdk_network_factory_backup_20260922"

sudo cp -a "$backup_dir/run.conf.original" /home/agi/app/conf/sys/run.conf
sudo cp -a "$backup_dir/fastdds_profile.xml.original" /home/agi/app/conf/dds/fastdds_profile.xml
sudo cp -a "$backup_dir/thor_camera_conf.json.original" /home/agi/app/gdk/config/thor_camera_conf.json

sudo systemctl restart genie_app.service
```
