# Unit 3 — Cartographer 지도 작성과 AMCL 자율주행

## 목표와 구성

LiDAR 스캔으로 Cartographer 2D 지도를 만든 뒤, 저장한 지도에서 AMCL로 위치를 추정하고 Navigation2의 `NavigateToPose` 액션으로 이동한다. 지도 작성과 자율주행은 **서로 다른 실행 모드**다. 두 모드를 동시에 실행하면 `map → odom` TF를 Cartographer와 AMCL이 중복 발행한다.

구성 패키지는 기존 `so101_description`, `so101_gazebo`, `so101_teleop`와 새 `so101_cartographer`, `so101_navigation`이다. `so101_cartographer`는 지도 작성과 RViz를, `so101_navigation`은 저장 지도 기반 AMCL·Navigation2를 맡는다.

## 월드와 센서

`src/so101_gazebo/worlds/unit_1.sdf`에는 경계 벽과 책상 3개를 배치했다. 책상 중심은 각각 `(1.7, 1.2)`, `(-1.7, 1.2)`, `(1.4, -1.5)`m다. 책상에는 상판과 LiDAR 높이에서도 보이는 지지대가 있다. `src/so101_description/so101_description/prepare_urdf.py`는 Gazebo용 URDF에 360도 LiDAR를 추가한다. 스캔 프레임은 `lidar_link`, 주파수는 10Hz, 측정 범위는 0.35~8m다. 가까운 로봇 구조물을 지도에 장애물로 찍지 않도록 최소 거리를 0.35m로 설정했다.

`src/so101_gazebo/config/clock_bridge.yaml`의 `/clock`은 유닛 1 항목이다. `drive_bridge.yaml`의 `/cmd_vel`, `/odom`, `/tf`, `/joint_states`는 유닛 2 항목이고 `/scan`은 유닛 3 항목이다. 각 YAML 항목 위에 유닛 주석을 달았다.

## 주요 코드

| 파일 | 역할 |
| --- | --- |
| `src/so101_cartographer/config/so101_2d.lua` | Cartographer의 2D 스캔·오도메트리 입력과 `map → odom` TF 설정 |
| `src/so101_cartographer/launch/mapping.launch.py` | Gazebo, 브리지, Cartographer, 점유 격자 발행기와 RViz 실행 |
| `src/so101_cartographer/rviz/mapping.rviz` | 지도·LiDAR 스캔·로봇·TF 표시 설정 |
| `src/so101_navigation/maps/unit_3_map.yaml`, `.pgm` | 책상 3개가 있는 월드에서 저장한 0.05m/셀 지도 |
| `src/so101_navigation/config/nav2_params.yaml` | AMCL, NavFn 경로 계획기, Pure Pursuit 제어기, 비용 지도 설정 |
| `src/so101_navigation/launch/navigation.launch.py` | Gazebo, 지도 서버, AMCL, Navigation2 서버와 lifecycle manager 실행 |

Gazebo DiffDrive는 `odom → base_footprint`를 발행한다. 지도 작성 중에는 Cartographer가 `map → odom`을 발행한다. 자율주행 중에는 저장된 지도를 읽는 AMCL이 그 TF를 발행한다. `robot_state_publisher`는 `base_footprint` 아래 로봇 프레임을 발행한다.

이 4륜 모델은 제자리 회전 중 바퀴가 미끄러져 DiffDrive 휠 오도메트리와 실제 회전 방향이 어긋날 수 있다. 시뮬레이터의 `/odom`과 `odom → base_footprint` TF는 Gazebo `OdometryPublisher`가 실제 모델 자세를 기준으로 발행한다. DiffDrive는 바퀴 구동을 계속 담당하며 휠 오도메트리는 별도 Gazebo 토픽에 남긴다. Cartographer는 이미 `use_odometry = true`로 `/odom`을 사용한다. 이전 설정에서 만든 지도는 다시 만들어야 한다. 실제 로봇에서는 이 시뮬레이터용 자세 정보를 쓸 수 없으므로 엔코더와 IMU 등을 이용해 오도메트리를 구성해야 한다.

## 1. 빌드와 지도 작성: `so101_cartographer`

먼저 기존 `unit_1.launch.py`, `unit_2.launch.py`, `mapping.launch.py` 또는 다른 Gazebo 실행을 모두 종료한다. 아래 `mapping.launch.py`가 Gazebo를 직접 시작하므로 `unit_2.launch.py`를 함께 실행하면 같은 월드의 `/clock`이 겹쳐 RViz에 `Detected jump back in time` 경고가 반복되고 Cartographer가 종료될 수 있다. 새 월드의 책상을 보려면 Gazebo를 다시 시작해야 한다. 첫 번째 터미널에서 다음을 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_description so101_gazebo so101_teleop so101_cartographer so101_navigation --symlink-install
source install/setup.bash
ros2 launch so101_cartographer mapping.launch.py
```

위 명령은 분리된 `so101_cartographer` 패키지의 launch를 실행하며 RViz를 기본으로 연다. 화면이 없는 환경에서는 다음 전체 명령을 사용한다.

```bash
ros2 launch so101_cartographer mapping.launch.py gui:=false rviz:=false
```

두 번째 터미널에서는 같은 작업 폴더에서 ROS와 `install/setup.bash`를 source하고 텔레옵으로 책상 사이의 통로를 천천히 이동한다.

```bash
ros2 run so101_teleop keyboard --ros-args -p angular_speed:=0.3
```

`w/x`는 전진·후진, `a/d`는 회전, `s` 또는 `Space`는 정지, `p`는 정지 후 종료다. 스캔과 지도가 나오는지 확인한다.

```bash
ros2 topic echo /scan --once --field header.frame_id
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo map base_footprint
```

지도가 충분히 만들어졌으면 **지도 작성 launch를 실행한 상태에서** 다음 명령으로 저장한다. 파일 이름을 바꾸면 자율주행 실행 시 `map:=<절대경로의 YAML>`을 지정한다.

```bash
ros2 run nav2_map_server map_saver_cli \
  -f src/so101_navigation/maps/unit_3_map \
  --ros-args -p use_sim_time:=true
```

저장 후 지도 작성 launch를 종료하고 `colcon build --packages-select so101_navigation --symlink-install`을 실행해 새 지도 파일을 설치한다.

## 2. 저장한 지도로 자율주행: `so101_navigation`

첫 번째 터미널에서 지도 작성 launch가 종료된 것을 확인한 뒤 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch so101_navigation navigation.launch.py
```

화면이 없다면 `ros2 launch so101_navigation navigation.launch.py gui:=false`를 실행한다. 기본 지도는 패키지에 포함한 `unit_3_map.yaml`이다. 다른 지도를 사용할 때는 `map:=/절대경로/my_map.yaml`을 추가한다. 기본 Gazebo 시작 위치가 `(0, 0, 0)`이므로 AMCL의 초기 위치도 그 값으로 설정했다. 다른 위치에서 시작하면 `src/so101_navigation/config/nav2_params.yaml`의 AMCL `initial_pose`를 시작 위치에 맞게 수정하거나 `/initialpose`를 발행한다.

다른 터미널에서 지도·AMCL·Navigation2 상태를 확인하고, 장애물이 없는 `(1.0, 0.0)`으로 목표를 보낸다.

```bash
ros2 lifecycle get /bt_navigator
ros2 topic echo /amcl_pose --once
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}'
```

액션 결과가 `SUCCEEDED`면 목표 허용 오차 안에 도착한 것이다. 기본 목표 위치 허용 오차는 0.20m다. 지도 작성용 텔레옵과 자율주행 명령을 동시에 실행하지 않는다.

## 검증 결과

- Gazebo 모델 목록에서 `desk_1`, `desk_2`, `desk_3`, `mobile_so101` 확인
- `/scan`: `lidar_link` 프레임, 약 10Hz; `/map`: 151×151셀, 0.05m/셀
- Cartographer launch에서 RViz가 `/map`을 읽는 것 확인; 지도를 `unit_3_map.yaml`과 `unit_3_map.pgm`으로 저장
- AMCL과 Navigation2 lifecycle 노드 활성화, `/navigate_to_pose` 액션 확인
- 목표 `(1.0, 0.0)`의 결과 `SUCCEEDED`; 종료 후 오도메트리 X 약 0.83m, AMCL X 약 0.79m

참고: [Gazebo LiDAR](https://gazebosim.org/docs/harmonic/sensors/), [Cartographer ROS 설정](https://google-cartographer-ros.readthedocs.io/en/latest/configuration.html), [Nav2 AMCL](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/).
