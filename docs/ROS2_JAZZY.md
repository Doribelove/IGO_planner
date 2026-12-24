# IGO · ROS 2 Jazzy 安装与验证

`igo_nav2_controller` 为 Nav2 提供 `igo_nav2_controller::IGOController` 插件。它接收全局路径，按阿克曼底盘的转向约束计算线速度和偏航角速度。

## APT 安装

在已配置 [ROS 2 Jazzy 软件源](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 的 Ubuntu 24.04（amd64 或 arm64）上，打开一个未加载其他工作区的 Bash 终端，执行以下命令。

```bash
sudo apt update
sudo apt install ros-jazzy-igo-nav2-controller
source /opt/ros/jazzy/setup.bash
ros2 run igo_nav2_controller igo_nav2_plugin_load_check
```

检查程序用 pluginlib 创建控制器实例。成功时会输出 `{"plugin_loaded":true,"hardware_motion":false}`。用 `ros2 pkg prefix igo_nav2_controller` 核对加载位置，APT 安装的默认前缀是 `/opt/ros/jazzy`。

## 接入 Nav2

查看随包安装的配置片段。

```bash
cat "$(ros2 pkg prefix --share igo_nav2_controller)/config/controller_server.yaml"
```

将[控制器参数](https://github.com/Doribelove/IGO_planner/blob/ros2-jazzy/config/controller_server.yaml)合入已有的 Nav2 配置，保留定位、代价地图、全局规划和底盘设置。保留 `StoppedGoalChecker` 和低速里程计阈值，以支持终点制动与停车判定。`Twist.angular.z` 表示偏航角速度。车体几何、位姿和速度反馈应采用同一阿克曼参考点，通常为后轴中心。详见[接口约定](https://github.com/Doribelove/IGO_planner/tree/ros2-jazzy#integration-contract)。

## 从源码构建

开发与测试使用 [`ros2-jazzy` 分支](https://github.com/Doribelove/IGO_planner/tree/ros2-jazzy)。默认的 `main` 分支提供 ROS 1 Noetic 包。

### 1. 克隆 Jazzy 分支

以下命令在 Ubuntu 24.04、已安装 ROS 2 Jazzy、`rosdep` 和 `colcon` 的 Bash 环境执行。若刚安装 `rosdep`，先按 ROS 安装说明完成一次 `sudo rosdep init`。在新终端中依次执行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
git clone --branch ros2-jazzy --single-branch \
  https://github.com/Doribelove/IGO_planner.git igo_jazzy
cd igo_jazzy
rosdep update --rosdistro jazzy
rosdep install --from-paths . --ignore-src --rosdistro jazzy -y
```

### 2. 构建、测试与插件装载

仍在 `igo_jazzy` 源码根目录中执行。该分支已经包含优化核心，无需先编译 ROS 1 包。

```bash
colcon build --paths . --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --paths . --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
ros2 pkg prefix igo_nav2_controller
ros2 run igo_nav2_controller igo_nav2_plugin_load_check
```

构建与测试通过后，`ros2 pkg prefix` 应显示当前工作区的安装路径。若找不到包，先核对分支为 `ros2-jazzy`，并确认当前终端已执行 `source install/setup.bash`。

### 3. 运行仿真闭环（可选）

在独立测试环境中，选择与现有机器人不同且未占用的 ROS domain。下例使用 198；输出目录必须不存在或为空。

```bash
python3 scripts/controller_server_smoke.py --domain 198 --output /tmp/igo-jazzy-smoke-new
```

脚本启动真实 Nav2 ControllerServer、合成底盘和 TF/里程计，验证前进、倒车与取消任务，并将结果写入输出目录。该示例只启动模拟节点；ROS domain 用于隔离发现，不替代实际网络隔离。

## 发行与验证记录

- [ROS Index](https://index.ros.org/p/igo_nav2_controller/) · [Jazzy 源码登记](https://github.com/ros/rosdistro/pull/55324) · [0.1.0-1 发行记录](https://github.com/ros/rosdistro/pull/56212) · [amd64 和 arm64 安装包](https://repo.ros2.org/ubuntu/main/pool/main/r/ros-jazzy-igo-nav2-controller/)
- [插件与控制闭环测试](https://github.com/Doribelove/IGO_planner/blob/ros2-jazzy/docs/VALIDATION.md) · [Jazzy 自动化构建](https://github.com/Doribelove/IGO_planner/actions/workflows/nav2-jazzy.yml?query=branch%3Aros2-jazzy)

返回 [项目首页 / ROS 1 使用说明](../README.md)。
