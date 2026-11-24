# SO101 모바일 로봇 MuJoCo 시뮬레이션

SO101 팔, 손목 카메라, depth 카메라, 4개의 구동 바퀴를 가진 모바일 베이스를 책상 두 개가 있는 MuJoCo 월드에서 시뮬레이션합니다. ROS 2 Jazzy 브리지는 `/cmd_vel`을 받아 전후 좌우 4개 바퀴를 좌우 쌍으로 구동합니다. 아래 명령은 모두 이 README가 있는 프로젝트 폴더에서 실행합니다.

## ROS 2로 실행

이 컴퓨터에서는 ROS 2 Jazzy, MuJoCo 패키지, 빌드된 워크스페이스가 이미 준비되어 있습니다. Conda 가상환경을 활성화하거나 패키지를 다시 설치할 필요가 없습니다.

```bash
source /opt/ros/jazzy/setup.bash
source mujoco_ws/install/setup.bash
ros2 run so101_mujoco_bridge bridge
```

다른 터미널에서 키보드 노드를 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source mujoco_ws/install/setup.bash
ros2 run so101_mujoco_bridge teleop
```

`W` 전진(0.15m/s), `S` 후진, `A` 좌회전(0.8rad/s), `D` 우회전, Space 정지, `Q` 종료입니다. 터미널 입력 방식이라 누른 방향으로 계속 주행합니다. 멈추려면 Space를 누르세요. 종료할 때도 정지 명령을 보냅니다.

키보드 대신 직접 전진 명령을 보내려면:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.0}}'
```

`linear.x`의 단위는 m/s, `angular.z`의 단위는 rad/s입니다. `angular.z`를 양수로 주면 왼쪽으로 회전합니다. 명령이 0.5초간 오지 않으면 바퀴 목표 속도를 0으로 낮춥니다. 바퀴 목표 속도 변화는 25 rad/s²로 제한합니다. GUI 없이 실행하려면 `ros2 run so101_mujoco_bridge bridge --headless`를 사용합니다. 종료는 Ctrl+C입니다.

브리지는 `/odom`, `/joint_states`, `/tf`, `/tf_static`을 발행합니다. 현재 `/odom`은 MuJoCo 자세를 사용하며 엔코더 잡음이나 누적 오차를 모델링하지 않습니다. LiDAR의 `/scan`(120방향, 360도, 8m)과 IMU의 `/imu/data`도 발행합니다. LiDAR는 지면 위 약 150mm의 하부 프레임 내부에 있으며, IMU는 약 190mm 높이에 있습니다. 센서 위치는 `/tf_static`에도 등록됩니다. SLAM과 이미테이션 러닝은 아직 구현되지 않았습니다.

## 실행 환경과 재설치

`mujoco_ws/vendor`에는 ROS 2 Jazzy의 Python 3.12용 **MuJoCo Python 패키지와 의존 패키지**가 들어 있습니다. 브리지가 이 경로를 자동으로 사용하므로 현재 컴퓨터에서 `PYTHONPATH`를 수동 설정할 필요가 없습니다. 이 폴더를 지우면 `ros2 run`에서 MuJoCo를 가져올 수 없습니다. 
새 컴퓨터에서는 ROS 2 Jazzy와 Python용 pip가 준비된 뒤 다음처럼 의존 패키지를 설치하고 워크스페이스를 빌드합니다.

```bash
/usr/bin/python3 -m pip install --target mujoco_ws/vendor 'mujoco==3.10.0'
source /opt/ros/jazzy/setup.bash
cd mujoco_ws
colcon build --symlink-install
cd ..
source mujoco_ws/install/setup.bash
```

`ros2 run`에서 `bridge`를 찾지 못하면 해당 터미널에서 `source mujoco_ws/install/setup.bash`를 다시 실행하고 `ros2 pkg executables so101_mujoco_bridge`로 등록 상태를 확인합니다. 워크스페이스 폴더 이름을 바꾸거나 이동했다면 현재 경로에서 다시 빌드해야 합니다.

## MuJoCo만 실행

기존 `lerobot` Conda 환경에서 ROS 2 없이 로봇과 월드만 볼 수 있습니다.

```bash
conda activate lerobot
python 101_robot_loading.py
```

화면 없이 물리 시뮬레이션과 이미지 저장을 확인할 수도 있습니다.

```bash
MUJOCO_GL=egl python 101_robot_loading.py --headless --seconds 10 --snapshot robot_preview.png
```

GLFW 창에서는 왼쪽 드래그로 회전, 오른쪽 드래그로 이동, 휠로 확대·축소합니다. Space는 일시정지, Backspace는 상태 초기화, Esc는 종료입니다.

## 모델과 좌표

단위는 m, +X 전방, +Y 왼쪽, +Z 위입니다. 본체는 전후 300mm, 좌우 400mm, 높이 600mm인 개방형 프레임입니다. 막힌 옆면과 바닥판을 제거하고 기둥·레일·센서 및 팔 지지대를 두었습니다. 직경 70mm의 바퀴를 앞뒤 좌우에 하나씩 사용합니다. 좌우 간격은 375mm, 전후 간격은 220mm입니다. 좌우 바퀴를 각각 같은 목표 속도로 구동하는 스키드 스티어 방식입니다. 본체 상판은 지면 위 650mm입니다. 책상 두 개는 각각 1200 × 600mm이고 상판 높이는 750mm입니다.

`base_footprint`는 4개 바퀴 중심의 중간점을 바닥에 투영한 주행 기준점입니다. `base_link`는 그 지점에서 뒤로 80mm, 위로 35mm에 있습니다. 상판 중심에서 앞으로 100mm, 오른쪽으로 140mm인 기존 기준점은 `top_offset_link`입니다. SO101은 상판 왼쪽에, depth 카메라는 후방 중앙 기둥의 상판 위 400mm에, 손목 카메라는 `gripper_link`에 있습니다. 본체의 18kg 중 12kg은 하부 배터리·구동부에 배치해 무게중심을 낮췄습니다. 팔 장착점과 카메라 크기·질량, 본체 질량 분포는 초기 가정입니다.

`101_robot_loading.py`의 `build_urdf()`가 `mobile_so101.urdf`를 생성하고, `build_scene()`이 바닥·책상·조명·MuJoCo 카메라·액추에이터를 `assets/scene.xml`에 추가합니다. 실행할 때 이 파일들을 다시 생성합니다. 원본 SO101 URDF와 메시가 `assets`에 있어 인접 프로젝트 폴더는 실행 시 필요하지 않습니다.

## Cartographer로 지도 만들기

별도 ROS 2 패키지 `so101_navigation`에 2D Cartographer 설정, launch 파일, RViz 설정을 넣었습니다. 현재 지도 제작에 필요한 프로세스는 다음과 같습니다.

| 프로세스 | 역할 |
| --- | --- |
| `so101_mujoco_bridge bridge` | MuJoCo, `/scan`, `/odom`, TF, `/cmd_vel` 연결 |
| `cartographer_node` | 스캔과 오도메트리로 2D SLAM 수행, `map → odom` 발행 |
| `cartographer_occupancy_grid_node` | Cartographer 서브맵을 `/map` 점유격자로 변환 |
| `rviz2` | `/scan`, `/map`, TF 표시 |
| `so101_mujoco_bridge teleop` | 키보드로 로봇 이동 |
| `map_saver_cli` | 지도가 완성된 뒤 파일로 저장할 때만 실행 |

프로젝트 폴더의 터미널 1에서 시뮬레이터를 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source mujoco_ws/install/setup.bash
ros2 run so101_mujoco_bridge bridge
```

터미널 2에서 지도 제작과 RViz를 시작합니다.

```bash
source /opt/ros/jazzy/setup.bash
source mujoco_ws/install/setup.bash
ros2 launch so101_navigation mapping.launch.py
```

RViz가 필요 없는 환경에서는 `rviz:=false`를 추가합니다. 터미널 3에서 키보드 노드를 실행하고 책상 주위를 천천히 이동합니다.

```bash
source /opt/ros/jazzy/setup.bash
source mujoco_ws/install/setup.bash
ros2 run so101_mujoco_bridge teleop
```

지도에 충분히 주변 환경이 들어오면 별도 터미널에서 저장합니다.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -t /map -f maps/so101_map
```

`maps/so101_map.yaml`과 지도 이미지가 생성됩니다. Cartographer가 실행되는 동안 `map → odom`은 Cartographer만 발행해야 합니다. 현재 2D 설정은 `/scan`과 `/odom`을 사용하며 `/imu/data`는 사용하지 않습니다. 시뮬레이터의 `/odom`은 MuJoCo 실제 자세이므로 초기 연결 시험용입니다. 벽이 없는 책상 두 개 월드는 스캔 특징이 적어 넓은 지도 품질을 평가하기에는 제한이 있습니다. 이후 저장된 지도에서 주행할 때는 Cartographer를 종료하고 AMCL과 Nav2를 실행합니다.
