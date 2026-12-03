# Unit 4 — SO101 로봇암 기본 동작

## 목표와 구성

Gazebo에서 암 5관절과 그리퍼를 ROS 2 Control로 구동한다. 관절 목표 명령, `home → ready → home` 자세 시퀀스, 그리퍼 개폐를 수행한다. 말단 자세의 IK와 경로 계획은 유닛 5에서 다룬다.

`so101_arm_control`은 유닛 4 전용 Gazebo launch, 컨트롤러 설정, 자세 명령 CLI를 제공한다. 유닛 1~3의 기본 URDF에는 제어 플러그인을 추가하지 않는다. 유닛 4 launch가 실행 시 기본 URDF에 암 관절 6개의 `ros2_control` 인터페이스와 `gz_ros2_control` 플러그인을 추가한다. 기존 DiffDrive와 오도메트리 발행은 유지한다.

## 인터페이스

| 이름 | 용도 |
| --- | --- |
| `/arm_controller/follow_joint_trajectory` | 암 5관절의 기본 자세·계획 경로 액션 |
| `/gripper_controller/follow_joint_trajectory` | 그리퍼 액션 |
| `/arm_controller/joint_trajectory` | 향후 이미테이션 러닝 정책의 연속 관절 명령 토픽 |
| `/gripper_controller/joint_trajectory` | 향후 정책의 그리퍼 명령 토픽 |
| `/joint_states` | Gazebo 브리지에서 발행하는 바퀴·암 관절 상태 |

암 관절 순서는 `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`이다. 각 명령의 위치는 rad이다. `arm_controller`와 `gripper_controller`는 관절 위치 명령과 위치·속도 상태를 사용한다. Gazebo의 기존 JointState 브리지를 유지하고, `joint_state_broadcaster`는 실행하지 않아 `/joint_states` 중복 발행을 피한다.

정책이 매 주기 목표를 보내는 유닛 9에서는 궤적 토픽을 사용한다. 새 궤적이 현재 명령을 대체할 수 있으므로 정책 주기, 궤적 지속시간, 오래된 명령 처리, 관절 한계 검사는 실기 구동기와 함께 검증해야 한다. 유닛 4는 정책이나 실기 USB·임베디드 드라이버를 구현하지 않는다.

## 빌드와 실행

ROS 2 Jazzy에서 필요한 시스템 패키지를 설치한다.

```bash
sudo apt-get install ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
```

다른 Gazebo launch를 모두 종료한 후 한 터미널에서 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_description so101_gazebo so101_arm_control --symlink-install
source install/setup.bash
ros2 launch so101_arm_control unit_4.launch.py
```

화면이 없는 환경에서는 `gui:=false`를 추가한다. 이 launch가 Gazebo를 직접 시작하므로 `unit_1.launch.py`, `unit_2.launch.py`, 지도 작성·내비게이션 launch와 동시에 실행하지 않는다.

다른 터미널에서 같은 ROS 환경을 source한 후 컨트롤러와 관절 상태를 확인한다.

```bash
ros2 control list_controllers
ros2 action list
ros2 topic echo /joint_states --once
ros2 run so101_arm_control poses ready
ros2 run so101_arm_control poses home
ros2 run so101_arm_control poses open
ros2 run so101_arm_control poses close
ros2 run so101_arm_control poses demo
```

`demo`는 `home → ready → open → close → home` 순서로 액션 결과를 기다린다. 교육용 그리퍼 목표값은 `open=1.20`, `close=0.0` rad이다. 실제 로봇에서는 조립 방향과 기구 한계를 확인해 이 값을 다시 정해야 한다.

정책 토픽의 입력 형식 확인 예시는 다음과 같다. 이 명령은 5개 관절에 2초 목표를 한 번 발행한다. 자세 완료 여부가 필요하면 위 액션 명령을 사용한다.

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  '{joint_names: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll], points: [{positions: [0.0, -0.35, 0.70, -0.35, 0.0], time_from_start: {sec: 2}}]}'
```

## 완료 기준과 검증 상태

- 두 컨트롤러가 `active`이고 두 액션 서버가 보여야 한다.
- `ready`에서 5관절 위치가 변하고 `home`에서 복귀해야 한다.
- `open`과 `close`에서 그리퍼 위치와 Gazebo의 턱 위치가 달라야 한다.
- `/joint_states`에 바퀴와 암 관절이 함께 나타나고 TF가 갱신되어야 한다.
- 빌드와 Python 문법 검사, 인터페이스 계약 검사는 통과했다. 이 PC에는 `gz_ros2_control`과 ROS 2 컨트롤러 시스템 패키지가 아직 설치되지 않아 Gazebo 동작 검증은 수행하지 못했다. 관리자 암호가 필요한 설치를 마친 후 위 확인 명령으로 실행 결과를 기록해야 한다.

참고: [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html), [joint_trajectory_controller](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html).
