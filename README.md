# 智行 Match Mini：语音导航与人脸跟随

基于智行 Match Mini 的 ROS1 工作区，开发了航点导航、语音触发、人脸识别和人脸跟随等功能。当前配置面向 Ubuntu + ROS Melodic；厂商驱动和本机地图不包含在仓库中。

> **开始复现前必须自行完成：** 安装匹配当前 Match Mini 型号/版本的厂商 ROS 包；建图并保存地图；在该地图上标注航点；准备 ReSpeaker 语音接口和自己的百度语音 API 配置。
>
> **安全：** `move_base` 和人脸跟随都可能发布 `/cmd_vel`。导航期间不要触发“抓”，避免两者争用底盘。初次调试请架空车轮、降低速度并确认急停有效。

## 节点与话题

| 节点 | 功能 |
|---|---|
| `voice_controller` | 识别“开始导航”/“抓”，分别发布 `/auto_slam`、`/auto_face`；收到 `/get_pos` 后播报 |
| `auto_slam_node` | 读取本机航点，逐个向厂商 `move_base` 发送目标；全部成功后发布 `/get_pos` |
| `face_detector` | 收到 `/auto_face` 后打开 USB 摄像头；LBPH 识别指定类别并向 `/cmd_vel` 发布跟随速度 |
| Match Mini 厂商节点 | 提供底盘、雷达、定位、`move_base`；底盘订阅 `/cmd_vel` |

`/auto_slam`、`/auto_face`、`/get_pos` 使用 `std_msgs/String`；`/cmd_vel` 使用 `geometry_msgs/Twist`；导航使用 `move_base_msgs/MoveBaseAction`。

LBPH 人脸训练集不随仓库提交。请自行准备并确认图片有合法使用权，将每个身份类别放入 `src/arrest/data/<类别名>/`；类别目录名必须与语音节点发布的目标名一致，例如 `sunxiaochuan`。训练图片及个人航点都被 `.gitignore` 排除。

## 硬件与工作区外依赖

- 智行 Match Mini 底盘、配套雷达及机器人计算机。
- USB 摄像头，默认索引 `0`（一般为 `/dev/video0`）。
- ReSpeaker 麦克风阵列及厂商提供的 `respeaker_interface`、`respeaker_audio` Python 模块。
- ROS Melodic 工作区 `~/robot_ws`，至少要能找到：
  - `zoo_robot/launch/robot_lidar.launch`
  - `robot_slam/launch/navigation.launch`
  - `robot_slam/launch/view_nav.launch`（`run_nav.sh` 手动 RViz 调试用）
- 已保存的地图 YAML 和对应地图图片。地图属于本机/厂商导航配置，本仓库不提供。
- ROS Melodic 的 ROS 依赖、OpenCV contrib（需 `cv2.face.LBPHFaceRecognizer_create`）。
- 可选语音播报：百度 `aip` Python SDK 和 `mpg123`。也可放入 `src/arrest/voice/zhuabu.mp3` 使用本地提示音。

航点标注还需要 `waterplus_map_tools`（`wp_edit_node`）以及可用的 RViz 配置。当前 `add_waypoint.launch` 默认引用 `wpb_home_tutorials` 的示例地图/配置；实际使用时传入自己的地图和 RViz 配置。不同 Match Mini 软件版本的厂商包、地图位置和配置可能不同，请以设备供应方提供的版本为准。

## 首次配置

### 1. 建图并保存地图

在 Match Mini 上使用其厂商建图流程完成建图，保存地图 YAML 及其引用的图像文件（如 `.pgm`）。再确认 `robot_slam/navigation.launch` 加载的地图路径指向这套地图。仓库没有地图，不能跳过此步骤直接运行导航。

### 2. 在自己的地图上标注航点

先加载厂商工作区，再启动标注工具。将路径替换为本机地图和 RViz 配置：

```bash
source /opt/ros/melodic/setup.bash
source ~/robot_ws/devel/setup.bash
source ~/ros_class2_ws/devel/setup.bash
roslaunch arrest add_waypoint.launch \
  map:=/实际路径/map.yaml \
  rvizconfig:=/实际路径/editwaypoints.rviz \
  waypoints_file:=$(rospack find arrest)/data/waypoints.xml
```

使用 `waterplus_map_tools` 在 RViz 标注并保存航点。`waypoints.xml` 是**地图专属的本机文件**，已加入 `.gitignore`，不会随 Git 分享；换地图后应重新标注或核对坐标。

### 3. 配置百度语音 API（可选）

`speaker.py` 的 API 凭据不再硬编码。需要百度 TTS 回退播报时，复制模板并填入自己的凭据：

```bash
cp ~/ros_class2_ws/src/arrest/speaker_api.ini.example \
   ~/ros_class2_ws/src/arrest/speaker_api.ini
```

编辑 `speaker_api.ini`，填写 `app_id`、`api_key`、`secret_key`。该真实配置文件已被 `.gitignore` 忽略，**不要提交或分享**。也可以通过环境变量 `ARREST_SPEAKER_CONFIG` 指定另一个配置文件路径。若之前使用过代码中曾经硬编码的凭据，请先在百度控制台轮换。

若不使用在线 TTS，可提供本地文件 `src/arrest/voice/zhuabu.mp3`，并安装 `mpg123`。

### 4. 安装依赖并编译

将工作区放在 `~/ros_class2_ws`，厂商工作区放在 `~/robot_ws`（启动脚本使用这些固定路径）。在 Ubuntu Melodic 上：

```bash
source /opt/ros/melodic/setup.bash
source ~/robot_ws/devel/setup.bash
cd ~/ros_class2_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
chmod +x run_autoslam.sh run_nav.sh src/arrest/scripts/*.py
```

此外需自行安装 Match Mini/ReSpeaker 厂商包、OpenCV contrib、`aip` SDK（使用在线 TTS 时）和 `mpg123`（播放 MP3 时）。不同设备镜像的安装方法可能不同。`voicecontroller.py` 使用 ROS Melodic 常见的 Python 2 环境。

## 运行

### 完整语音导航演示

```bash
cd ~/ros_class2_ws
./run_autoslam.sh
```

脚本启动 roscore、Match Mini 底盘/雷达、`robot_slam/navigation.launch` 和本项目的自动导航、人脸跟随、语音节点。说“开始导航”按本机 `waypoints.xml` 依次导航；所有航点成功后播报。导航完成后说包含“抓”的语句，触发默认目标 `sunxiaochuan` 的识别跟随。

脚本会对 ROS Melodic 的 `roslaunch`、`roscore`、`rosmaster` 执行 `pkill -9` 清理。运行前关闭其他 ROS 项目，避免它们被一并结束。

### 单独测试人脸识别/跟随

先保证 ROS Master 和底盘驱动已启动，摄像头未被其他程序占用：

```bash
roslaunch arrest face_rec.launch
```

另一个已 source 工作区的终端发送测试触发：

```bash
rostopic pub -1 /auto_face std_msgs/String "data: 'sunxiaochuan'"
```

常用私有参数可用 `rosrun` 覆盖，例如：

```bash
rosrun arrest face_rec.py _camera:=1 _start_delay:=0 _max_linear:=0.05
rosrun arrest face_rec.py _require_identity:=false
```

`require_identity:=false` 仅用于调试跟随控制，会跟随画面中最大的人脸，不做身份确认。

### 人脸跟随控制参数

人脸水平偏差使用 PD 控制：`angular_gain` 保留原比例增益，`angular_kd` 为微分阻尼（默认 0.03），`derivative_tau` 为微分低通滤波时间常数（默认 0.15 秒）。设置 `angular_kd:=0` 可关闭微分项。面积占比仍用于前后距离控制，转向和线速度仍受限幅与平滑处理。

识别丢失、暂停、倒计时或摄像头读帧失败时停车并重置控制器；重新识别目标时不使用旧的偏差计算微分。默认系数尚需在实际机器人上调试：先架空车轮并确认转向方向，再低速逐步调整；目标抖动时可减小 `angular_kd` 或增大 `derivative_tau`。

### 手动 RViz 导航

```bash
./run_nav.sh
```

此脚本启动厂商 RViz 导航、人脸跟随和语音节点，但不启动 `auto_slam_node`；“开始导航”语音不会触发航点序列。手动 RViz 到达也不会自动播报。

## 仓库内容

`src/arrest` 包含导航/语音/人脸节点、launch 文件和 Haar 模型。LBPH 训练图片、`src/arrest/data/waypoints.xml` 与 `src/arrest/speaker_api.ini` 是本机数据/配置，由 `.gitignore` 排除；地图文件也由用户自行准备，不在本仓库。
