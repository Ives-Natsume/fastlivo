# FAST-LIVO2 部署指南

具体配置细节在[src/fastlivo_bringup/README.md](src/fastlivo_bringup/README.md)

测试设备：Jetson Orin NX 16GB（L4T R35.6.4，Ubuntu 20.04，ROS Noetic）+ MID360 + D455 + TimeSyncV2

## 准备工作

请根据需要调整路径

```bash
git clone git@github.com:Ives-Natsume/fastlivo.git ~/catkin_ws/fast_livo_ws

cd ~/catkin_ws/fast_livo_ws
./scripts/setup_host.sh
```

`setup_host.sh` 将安装 realsense 相关的 apt 依赖，并把 ROS Noetic 源里的 Sophus 1.2.1 解包到 `thirdparty/sophus/install`

官方仓库要求的 Sophus 是已经取不到的非模板版（`git checkout a621ff`），因此这里统一换成 1.2.1 的 header-only 版本，并做了适配（未改动算法逻辑）

同步板串口需要 dialout 权限，执行以下命令添加，添加后需要退出登录/重启后生效

```bash
sudo usermod -aG dialout $USER

# 如果生效会打印 dialout
groups | grep dialout
```

## 编译

请注意路径根据具体情况调整

```bash
cd ~/catkin_ws/fast_livo_ws
./scripts/build.sh
```

Sophus 在 `thirdparty/sophus/install`，不在 /usr/local，所以无法直接 `catkin_make`，该脚本已经包含所有必要参数，无需配置

## 新机器配置

不同机器的差异主要为：
 - 雷达网段
 - LiDAR/Camera 外参
 - ros topic
 - 传感器型号
 - 时间差 delta

直接复制模板根据具体情况修改即可，这里是一个例子：

```bash
cp src/fastlivo_bringup/config/robots/template.yaml \
   src/fastlivo_bringup/config/robots/lattepanda_a.yaml
```
配置内的参数按照具体情况填写即可。注意 mid360 的 ip 要和 livox_ros_driver2 中的配置一致，否则后续的启动检查会报错

livo 算法参数在 `config/common/livo_base.yaml`

## 运行

假如上一步创建了配置 `orin_nx_lab`，执行该命令做启动前检查，包括各传感器连通性，同步板状态，二进制文件等

```bash
rosrun fastlivo_bringup preflight.sh robot:=orin_nx_lab
```

带同步板的 LOCAL 时基一键启动：

```bash
ROBOT=orin_nx_lab ./src/time_sync/scripts/run_livo.sh
```

该脚本会先把同步板设成 LOCAL 时基，开启 mid360 的 PPS/RMC并测量时间差，然后启动算法

## 时间同步

没有 GNSS 时同步板工作在 LOCAL 模式，时钟源为板载温补振荡器，不建议长时间开启。时间同步板为 mid360 供 PPS + RMC，雷达时间戳应为`time_type=2`，同时给 D455 传入 30Hz 外部流，但是实际测试发现外部流只能控制深度相机，并且该问题早在2020年就已经有人提出，一直未解决

## 验证

部署后，检查以下内容：

| 检查 | 期望 |
|---|---|
| 启动日志 | `Throw one image` 和 `Image need Jumps` 均为 0 |
| 静止时的点云 | 点云无异常 |
| `rostopic hz /aft_mapped_to_init` | 约 20Hz |
| 10min 运行 | RSS 稳定 |

