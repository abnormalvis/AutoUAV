# 机载部署：scripts/ 与 systemd

面向香橙派 5（Ubuntu 20.04 + ROS noetic 原生）。链路：

```text
roscore → mavros(PX4, /dev/ttyACM0) → D430 红外双目 → SchurVINS(/svo/pose_imu)
        → vins_mavros_bridge(/localization/odometry, /mavros/vision_pose/pose) → EGO-Planner + px4ctrl
```

D430 没有 IMU，SchurVINS 使用飞控 IMU `/mavros/imu/data_raw`。

## 文件

| 文件 | 作用 |
|---|---|
| `scripts/common.sh` | 公共环境与等待函数（被 source） |
| `scripts/start_roscore.sh` / `start_mavros.sh` / `start_camera.sh` / `start_vio.sh` / `start_stack.sh` | 各阶段入口，每个阶段先等待上游话题 |
| `scripts/check_chain.sh` | 只读链路检查，输出 PASS/FAIL |
| `scripts/install_systemd.sh` | 安装/卸载 systemd 单元 |
| `config/systemd/` | `rm-drone@.service` 模板、`rm-drone.target`、`rm_drone.env.example` |
| `config/d430_schurvins/` | SchurVINS 的 D430 实时 launch 与标定模板 |
| `launch/realflight_ego_vio_px4ctrl.launch` | bridge + EGO-Planner + px4ctrl 入口 |

旧的 `catkin_ws/src/simulation/fast_drone_realflight` 包由 root 创建，仅保留原 launch；新入口以顶层 `launch/` 为准，该包可在 `sudo rm -r` 后删除。

## 安装

```bash
cd <rmUAV>
sudo scripts/install_systemd.sh --user <运行用户>   # 加 --enable 则开机自启
sudo nano /etc/rm_drone/rm_drone.env                # 按 env 示例修改
sudo usermod -aG dialout <运行用户>                 # 访问 /dev/ttyACM0
sudo systemctl start rm-drone.target
journalctl -fu 'rm-drone@*'
```

先分别编译 `catkin_ws`（catkin_make）和 `svo_ws`（catkin build），两者不要互相 overlay。RealSense 驱动在独立工作区，用 `CAMERA_SETUP` 指向其 `setup.bash`。

## 飞行前必须完成

1. **相机-IMU 标定**：用 Kalibr 标定红外双目 + `/mavros/imu/data_raw`，填入
   `config/d430_schurvins/d430_stereo.yaml`（内参、`T_B_C`、`delay_imu_cam`、噪声）。文件里的值全是占位。
2. **桥接外参**：`vins_mavros_bridge/config/schurvins.yaml` 的 `base_to_input_*`（IMU 在 base_link 中的位置/姿态）。按文件内注释平移机体验证轴向。
3. **EGO-Planner 深度内参**：`third_party/Fast-Drone-250` 的 `single_run_in_exp.launch` 写死了 `fx/fy/cx/cy` 与 `/camera/depth/image_rect_raw`。请用 `/camera/depth/camera_info` 的实际值（与相机分辨率一致）。该文件属于 submodule，需要时通过 launch 参数覆盖，不要直接改第三方源码。
4. **EKF2 外部视觉**：`localization/vins_mavros_bridge/scripts/enable_px4_external_vision.sh` 默认只读检查，`--apply` 才写参数；不会在开机时自动执行。
5. IMU 速率：`start_mavros.sh` 启动后通过 `set_stream_rate` 设为 `IMU_RATE_HZ`（默认 200）。若日志出现 WARNING，请确认 `/mavros/imu/data_raw` ≥ 100 Hz。
6. 同一时刻只能有一个飞控控制者和一个外部视觉来源。

## OpenVINS 双目与飞控 IMU

保留现有 SchurVINS 默认值；OpenVINS 使用独立进程，启动顺序仍为
ROS master、MAVROS、相机、定位器、控制链路。`start_vio.sh` 的 OpenVINS
默认仍为单目；双目需要明确设置 `OV_MODE=stereo` 和 `OV_CONFIG`：

```bash
# 将实际路径和标定替换为自己的配置；所有终端使用相同环境。
export LOCALIZATION=openvins
export OV_MODE=stereo
export OV_CONFIG=/绝对路径/estimator_config.yaml
export BRIDGE_CONFIG=/绝对路径/openvins_bridge.yaml
scripts/start_vio.sh      # 独立终端；只启动 OpenVINS
scripts/start_stack.sh    # 独立终端；只启动桥接、规划和控制
scripts/check_chain.sh openvins
```

使用 systemd 时应在 `/etc/rm_drone/rm_drone.env` 中设置相同变量。
`CAM0_TOPIC`、`CAM1_TOPIC`、`IMU_TOPIC` 分别默认
`/camera/infra1/image_rect_raw`、`/camera/infra2/image_rect_raw` 和
`/mavros/imu/data_raw`。双目启动使用 OpenVINS 的 `cam0_rostopic`、
`cam1_rostopic`、`imu0_rostopic` 参数显式覆盖配置文件中的话题；启动时会等待三路消息。
原有单目入口不变，使用前仍须核对其 YAML 中实际订阅的话题。

准备独立配置目录：复制适用版本的 OpenVINS `config/rs_stereo`，将
`OV_CONFIG` 指向该目录的 `estimator_config.yaml`。它通过相对路径读取
`kalibr_imucam_chain.yaml` 和 `kalibr_imu_chain.yaml`。用**实际飞控 IMU**
和双目重新标定，替换内参、畸变、`T_cam_imu`、时间偏移、IMU 噪声与实际采样率；
确认在线标定开关与实际需求一致。仓库现有配置和附件仅供参考，不代表真实机体已标定。
图像模型及分辨率必须与标定图像完全一致：当前相机脚本默认 848×480，而参考
Kalibr 文件为 640×480，不能直接混用；必要时通过 `CAMERA_CMD` 配置相机驱动。
校验图像与飞控 IMU 时间戳、双目同步、IMU 轴向和采样质量。

复制桥接包的 `config/openvins.yaml` 到自己的配置文件，设置测量得到的
`base_to_input_xyz` 和 `base_to_input_rpy_deg`，并通过 `BRIDGE_CONFIG` 指向它。
它们表示 `T_base_input`，不同于相机到 IMU 的 Kalibr 外参；默认零值不是有效标定证明。
桥接把 OpenVINS 机体系速度转换到世界系，输出到 `ODOM_TOPIC`
（默认 `/localization/odometry`），并将视觉位姿发送到 MAVROS。
当前桥接仅旋转 IMU 线速度，并未利用角速度补偿 IMU 与 `base_link` 之间
平移杆臂引起的速度差；OpenVINS 输出的角速度也不可作为有效测量。IMU 与
`base_link` 原点有偏移时，转动过程中的输出速度不一定是机体原点速度，须结合
机体安装位置和角速度评估，不能仅凭静止或纯平移验证。
`ODOM_TOPIC` 同时传递给桥接、EGO 和 px4ctrl，检查脚本也使用该变量。
不要同时运行另一个输出同一视觉信息的桥接，包括
`mavros_realsense_openvins.launch` 内置的桥接；可用
`rostopic info /mavros/vision_pose/pose` 和 `rostopic info /mavros/odometry/in`
核对发布者。桥接的 `valid` 状态不等于控制器已阻止起飞或触发安全降落。

`LOCALIZATION=vins_fusion` 可让 `start_stack.sh` 接收外部独立启动的
`/vins_estimator/odometry`，不负责启动或安装 VINS-Fusion。此模式下不要运行
`start_vio.sh`；如果使用 systemd，应另行安排估计器服务，避免启用该 vio 阶段。
SchurVINS 是另一套定位器，原有 `LOCALIZATION=schurvins` 流程不变。

### 用户执行的无桨检查

1. 检查三个传感器话题、标定对应的分辨率和时间戳；确认 OpenVINS 初始化后输出稳定。
2. 手持移动与转动，核对世界系位置、姿态、速度方向和幅值及桥接外参；检查无漂移突变。
3. 确认只有一个外部视觉发布者，`/vins_mavros_bridge/valid` 为 true，
   PX4 实际融合状态正常，规划器和控制器订阅同一个桥接输出。
4. 在无桨、安全环境中中断定位源，确认桥接停止输出、valid 变 false，并**单独**
   验证 px4ctrl 和 PX4 的超时及故障响应；恢复后检查连续性。当前工作区缺少
   Fast-Drone-250 源码时无法在此验证 px4ctrl 的实际失联处理。桥接检测到
   时间戳回退时会重新布防跳变检查，不保证估计器重启后的世界坐标连续。
5. `check_chain.sh` 显示的位置差仅供诊断：PX4 和 VIO 原点可不同，也不能凭一次位置差断定 EKF 融合成功。

无硬件时，在已构建并 source 的 `catkin_ws` 环境中可运行：

```bash
/usr/bin/python3 scripts/tests/test_launch_config.py -v
/usr/bin/python3 scripts/tests/test_bridge_runtime.py -v
```

第一项用测试替身验证 launch 接线，不验证实际规划器和控制器；
第二项使用独立 ROS master，检查 OpenVINS 实际订阅和桥接的合成里程计行为，
不连接飞控或相机。它不能替代录包、标定、PX4 融合及实机验证。

## 检查与排错

```bash
scripts/check_chain.sh schurvins
```

上机反馈时请附：`check_chain.sh` 输出、`journalctl -u 'rm-drone@*' --no-pager -n 200`、`rostopic hz` 的 IMU/图像/`/svo/pose_imu`。

常见问题：
- `rm-drone@vio` 反复重启：多半在等相机或 IMU 话题，先看 camera/mavros 服务。
- `/dev/ttyACM0` 无权限或设备名变化：加入 dialout 组，或用 udev 规则固定名称后设置 `FCU_URL`。
- 脚本不发起飞指令，起飞需按机体流程手动触发。
