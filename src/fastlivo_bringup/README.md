# fastlivo_bringup

FAST-LIVO2 的**配置与启动层**。不含算法，只放 yaml / launch / 自检脚本。

目的是让同一个算法仓库能在组内多台机器（Jetson Orin NX / Orin Nano / Xavier NX、
LattePanda Sigma）上复用：**换机器只加一个 `config/robots/<robot>.yaml`，不改代码。**

## 目录

```
config/
  common/livo_base.yaml        # 所有机器共享的算法参数（vio/lio/imu/preprocess/publish）
  sensors/mid360.yaml          # MID-360：LiDAR->IMU 出厂外参
  sensors/mid360s.yaml         # MID-360S：LiDAR->IMU 出厂外参
  sensors/d455_rgb_1280x800.yaml # D455 RGB 默认内参（节点私有命名空间加载）
  sensors/d455_rgb_640x480.yaml  # 旧 640×480 模式及录包内参
  sensors/xsens_aid.yaml       # XsensAid 算法参数（独立加载链，仅 Xsens IMU）
  drivers/xsens_mti630.yaml    # Xsens MTi-630 驱动参数（200Hz、time_option=1）
  robots/lattepanda_a.yaml     # 机器人固有：LiDAR->Camera / LiDAR->Xsens 外参、话题、网络、默认 Δ
  robots/template.yaml         # 新机器模板
launch/bringup.launch          # 统一入口
launch/xsens_imu.launch        # Xsens 驱动单独启动（start_imu_driver 控制）
scripts/preflight.sh           # 启动前自检
scripts/robot_env.sh           # 解析 .fastlivo_robot（唯一配置来源）
scripts/img_time_check.py      # 图像时间戳偏移/漂移实测
```

> `sensors.lidar: mid360s` 时，`bringup.launch` 会自动改用 `msg_MID360s.launch`
> 和 `MID360s_config.json`；`mid360` 则使用 `msg_MID360.launch` 和 `MID360_config.json`。
>
> `lattepanda_a` 当前使用 **Xsens MTi-630** 作为 IMU（`sensors.imu: xsens_mti630`，
> `/imu/data`）；驱动外参 / 时间同步 / 回退方法见
> `docs/deployment_notes.md` §6.5。

## 分层规则（重要）

`bringup.launch` 按顺序 `rosparam load`，后加载的只覆盖**同名叶子节点**：

```
common/livo_base.yaml  →  sensors/<lidar>.yaml  →  robots/<robot>.yaml
  →  sensors/xsens_aid.yaml（仅 sensor_imu 为 xsens / xsens_mti630 时独立加载）
```

所以：

| 想改什么 | 改哪里 |
|---|---|
| 算法参数（迭代次数、体素、patch） | `common/livo_base.yaml`（所有机器一起变） |
| 雷达型号/出厂外参 | `sensors/<lidar>.yaml` |
| 相机内参 | `sensors/<camera>.yaml` |
| XsensAid 姿态辅助/ZUPT 参数 | `sensors/xsens_aid.yaml`（要求 `common/imu_topic=/imu/data`） |
| 本机安装角、LiDAR↔Camera 外参、IP、话题 | `robots/<robot>.yaml`（**只改这里**） |

不要在 `robots/*.yaml` 里复制 `common/` 的整份内容，否则以后调参要改 N 份。

## 用法

```bash
# 唯一配置入口：先指定机器人，再启动
cd ~/catkin_ws/fast_livo_ws
./scripts/set_robot.sh lattepanda_a
./scripts/launch.sh rviz:=false
./scripts/launch.sh --skip-preflight         # 回放 bag / 无硬件时

# 或者分步：
rosrun fastlivo_bringup preflight.sh
# 直接 roslaunch 不读取 .fastlivo_robot，仅供调试；正常请用上面的 launch.sh / run_livo.sh

# 时间戳链路实测（跑起来之后另开终端）
# 默认 --expect-offset 0：检查“相机戳是否真的贴近主机时间”；偏离 >30ms 会告警
rosrun fastlivo_bringup img_time_check.py
rosrun fastlivo_bringup img_time_check.py --seconds 30
```

> `img_topic` 默认由 `camera_ns` 派生（`/<camera_ns>/color/image_raw`），
> 改命名空间不会出现“驱动挪了、算法还在听老话题”的静默无图。要自定义话题用 `img_topic:=`。
>
> `sensor_lidar`/`sensor_cam` 是 launch arg，roslaunch 读不到 yaml —— 所以用
> `scripts/launch.sh`（或 `run_livo.sh`）时会自动从 `robots/*.yaml` 的 `sensors:` 传入。
>
> `lattepanda_a` 启动本机 Livox 驱动时，若已安装 `~/mid360-control/with-mid360`，
> 两个入口会在启动 ROS 前等待雷达进入采样，最后一个受管理任务退出后请求 Idle。
> `MID360_AUTO_IDLE=0` 可禁用，`MID360_AUTO_IDLE=1` 可要求管理脚本必须存在。
> 其他 live launch 可用 `~/mid360-control/with-mid360 -- roslaunch ...` 接入；
> Go2 上的适配指南见 `~/mid360-control/ROSLAUNCH.md`。
>
> 标准 launch 透传的调参参数：`img_en` / `lidar_en` / `img_point_cov` / `dept_err` /
> `beam_err` / `min_eigen_value` / `xsens_attitude_enable` / `zupt_enable`，
> 留空时沿用 `common/livo_base.yaml` 和 `sensors/xsens_aid.yaml` 默认值；
> `replay_bag.sh` 提供对应 CLI 选项（`--lio-only`、`--img-point-cov` 等）。
>
> D455 默认是 1280×800@30、固定曝光 2 ms；驱动参数由 `fast_livo/launch/d455_rgb.launch`
> 统一设置。内参来自 SN `263022302906`，换相机时核对本机 `/camera/color/camera_info`。
> 旧 640×480 录包用 `sensor_cam:=d455_rgb_640x480` 启动算法；旧独立入口用 `camera_config:=camera_d455`。

一键脚本（同步板 + 测 Δ + 启动）：

```bash
cd ~/catkin_ws/fast_livo_ws
./src/time_sync/scripts/run_livo.sh
```

## 新增一台机器

```bash
cd ~/catkin_ws/fast_livo_ws
cp src/fastlivo_bringup/config/robots/template.yaml \
   src/fastlivo_bringup/config/robots/my_robot.yaml
# 填 network.host_ip / extrin_calib.Rcl,Pcl / sensors / time_offset
./scripts/set_robot.sh my_robot
rosrun fastlivo_bringup preflight.sh
./scripts/launch.sh
```

> **雷达网口**是独立的一处真相：驱动只读
> `livox_ros_driver2/config/MID360_config.json`（MID-360S 为 `MID360s_config.json`）
> 里的 `host_net_info`。改了 `network.host_ip` 之后要同步：
>
> ```bash
> ./scripts/gen_livox_config.py --dry-run   # 先看差异
> ./scripts/gen_livox_config.py
> ```
>
> `preflight.sh` 会对比两者，不一致直接 FAIL（否则驱动会绑错 IP 且安静地收不到包）。

验收四条（缺一不可）：

1. `Throw one image` = 0，`Image need Jumps` = 0
2. 静止时当前扫描帧在相机前方；`/cloud_registered` 投到图像后与墙角/桌沿对齐
3. `rostopic hz /aft_mapped_to_init` ≈ 20Hz 且不掉帧
4. 连续 10 分钟 RSS 平稳

## 与旧 launch 的关系

`fast_livo/launch/mapping_mid360.launch` 保持可用（自包含，不依赖本包），
但它把几何/算法/话题混在一个 yaml 里，只适合快速验证。
新机器与长期维护请用本包。

> 注意：它使用的 `src/FAST-LIVO2/config/mid360.yaml` 是旧装配外参，
> 不要用于当前 `lattepanda_a`。
