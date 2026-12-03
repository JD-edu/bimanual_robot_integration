# Unit 2 — 모바일 베이스 구동과 키보드 텔레옵

## 학습 목표

Gazebo Sim에서 모바일 SO101의 네 바퀴를 좌우 쌍으로 구동한다. ROS 2의 `/cmd_vel`로 전진·후진·회전을 지시하고, `/odom`, `/tf`, `/joint_states`에서 실제 시뮬레이션 상태를 읽는다. 키보드 입력은 별도 `so101_teleop` 패키지로 제공한다.

## 구성

- `so101_description`: URDF에 Gazebo DiffDrive와 JointStatePublisher 플러그인을 포함한다. 바퀴 반지름은 0.035m, 좌우 간격은 0.375m다.
- `so101_gazebo`: 유닛 1의 월드를 실행하고 Gazebo와 ROS 사이에서 속도 명령, 오도메트리, TF, 관절 상태를 연결한다.
- `so101_teleop`: 대화형 터미널에서 키보드 명령을 `/cmd_vel`로 10Hz 발행한다.

## 빌드 및 실행

첫 번째 터미널에서 `bimanual_ws`로 이동한다. 기존 `unit_1.launch.py` 시뮬레이터가 실행 중이면 종료한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_description so101_gazebo so101_teleop --symlink-install
source install/setup.bash
ros2 launch so101_gazebo unit_2.launch.py
```

화면이 없는 환경에서는 마지막 명령에 `gui:=false`를 추가한다. 두 번째 터미널에서도 `source /opt/ros/jazzy/setup.bash`와 `source install/setup.bash`를 실행한 뒤 키보드 텔레옵을 시작한다.

```bash
ros2 run so101_teleop keyboard
```

| 키 | 동작 |
| --- | --- |
| `w` / `x` | 전진 / 후진 |
| `a` / `d` | 제자리 좌회전 / 우회전 |
| `q` / `e` | 전진하며 좌회전 / 우회전 |
| `z` / `c` | 후진하며 우회전 / 좌회전 |
| `s` 또는 `Space` | 정지 |
| `p` | 정지하고 종료 |

선택한 동작은 다음 키를 누를 때까지 유지된다. 기본 선속도는 0.2m/s, 각속도는 0.8rad/s다. `s`나 `Space`로 정지하고, `p`로 정지한 뒤 종료한다.

## 확인

```bash
ros2 topic echo /odom --once
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo odom base_footprint
```

`/odom`의 X 위치와 바퀴 관절 상태가 이동에 따라 바뀌는지 확인한다. 텔레옵 없이도 다음 명령으로 전진을 시험할 수 있다.

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
```

명령을 중지한 뒤에는 0 속도 명령을 한 번 발행해 정지시킨다. 원본 MuJoCo URDF에서 설명 패키지를 다시 만들 때는 `prepare_urdf`를 실행하고 `so101_description`을 다시 빌드한다. 생성되는 URDF에 구동 플러그인이 자동으로 포함된다.

참고: [Gazebo Sim DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html), [ROS 2와 Gazebo 연결](https://gazebosim.org/docs/harmonic/ros2_integration/).
