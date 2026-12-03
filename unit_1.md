# Unit 1 — Gazebo에서 로봇 로딩

## 전체 교안 목차

| Unit | 주제 | 주 패키지 |
| --- | --- | --- |
| 1 | Gazebo 로봇 로딩 | `so101_description`, `so101_gazebo` |
| 2 | 모바일 베이스 구동과 teleop | `so101_gazebo`, `so101_teleop` |
| 3 | Cartographer 지도 작성과 AMCL 자율주행 | `so101_cartographer`, `so101_navigation` |
| 4 | 로봇암 기본 동작 | `so101_arm_control` |
| 5 | 로봇암 IK와 경로 계획 | `so101_arm_moveit` |
| 6 | 지도 기반 자율주행 고도화 | `so101_navigation` |
| 7 | 모바일 베이스와 암의 작업 연동 | `so101_mobile_manipulation` |
| 8 | 깊이 카메라와 물체 인식 | `so101_perception` |
| 9 | 모방학습(IL) | `so101_il` |
| 10 | 전체 시스템 통합 시험 | `so101_bringup` |

## 학습 목표와 범위

ROS 2 Jazzy의 Python 패키지 두 개로 Gazebo Sim 8에 모바일 SO101 모델을 띄운다. `so101_description`은 로봇 URDF와 메시를 설치하고, `so101_gazebo`는 월드·launch·시계 브리지를 설치한다. Unit 1에서는 주행 제어, 물리 관절 제어, 센서 데이터 발행을 구현하지 않는다.

## 구현한 순서

1. 설치된 `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `joint_state_publisher`와 Gazebo Sim 8을 확인했다.
2. 원본 `bimanual_robot_mujoco/mobile_so101.urdf`의 문법을 검사했다. 원본은 MuJoCo 전용 `<mujoco>` 블록과 상대 STL 경로를 포함한다.
3. 원본을 수정하지 않고 Gazebo용 URDF 복사본을 만들었다. MuJoCo 블록을 제거하고 34개의 STL 참조를 `package://so101_description/meshes/...` 형식으로 바꾸며, 사용되는 메시 13개를 복사했다. 이 과정을 `prepare_urdf` Python 명령으로 재현할 수 있게 했다.
4. 사용자 요청에 맞춰 두 패키지를 모두 `ament_python`으로 만들었다. URDF·메시·launch·월드·설정 파일은 `setup.py`에서 설치한다.
5. 평면 월드와 `unit_1.launch.py`를 작성했다. launch는 Gazebo를 시작하고 로봇을 생성하며, `robot_state_publisher`, 초기 관절 상태 발행기, `/clock` 브리지를 시작한다.
6. 두 패키지를 `bimanual_ws`에서 빌드하고, Gazebo를 헤드리스로 실행해 모델·ROS 토픽·TF를 확인했다.

## 주요 파일

- `bimanual_ws/src/so101_description/urdf/mobile_so101.urdf`: Gazebo/ROS용 로봇 설명 복사본
- `bimanual_ws/src/so101_description/meshes/`: URDF에서 참조하는 STL 파일
- `bimanual_ws/src/so101_description/so101_description/prepare_urdf.py`: 원본에서 복사본을 재생성하는 Python 코드
- `bimanual_ws/src/so101_gazebo/worlds/unit_1.sdf`: 바닥과 조명이 있는 최소 월드
- `bimanual_ws/src/so101_gazebo/launch/unit_1.launch.py`: 전체 실행
- `bimanual_ws/src/so101_gazebo/config/clock_bridge.yaml`: Gazebo 시뮬레이션 시간 연결

## 직접 실행

```bash
cd bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_description so101_gazebo --symlink-install
source install/setup.bash
ros2 launch so101_gazebo unit_1.launch.py
```

화면이 없는 컴퓨터에서는 `ros2 launch so101_gazebo unit_1.launch.py gui:=false`를 사용한다. 다른 터미널에서 같은 ROS 환경을 source한 뒤 다음을 확인한다.

```bash
gz model --list
ros2 topic echo /clock --once
ros2 topic list
ros2 run tf2_ros tf2_echo base_footprint gripper_frame_link
```

원본 URDF가 변경되었을 때만 다음 명령으로 패키지의 복사본을 다시 만든다. 명령은 저장소 최상위에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source bimanual_ws/install/setup.bash
ros2 run so101_description prepare_urdf \
  bimanual_robot_mujoco/mobile_so101.urdf \
  bimanual_ws/src/so101_description
```

## 확인 결과와 다음 단계

- `check_urdf`: 원본과 Gazebo용 복사본 모두 파싱 성공
- `colcon build`: 두 Python 패키지 빌드 성공
- `ros2 launch ... gui:=false`: `Entity creation successful` 출력
- `gz model --list`: `ground`, `mobile_so101` 확인
- ROS 토픽: `/clock`, `/robot_description`, `/joint_states`, `/tf`, `/tf_static` 확인
- `/clock` 메시 수신과 `base_footprint → gripper_frame_link` TF 조회 성공

현재 `joint_state_publisher`는 관절 초기값을 ROS TF에 표시하기 위한 임시 구성이다. Gazebo의 실제 관절 상태와 동기화된 제어는 이후 제어 단원에서 연결해야 한다. `robot_state_publisher`는 원본 `base_footprint`에 관성이 지정되어 있다는 KDL 경고를 내지만 로봇 생성과 TF 발행은 성공했다. Unit 2에서는 네 바퀴 구동 명령과 오도메트리를 연결한다.

참고: [Gazebo URDF 로딩](https://gazebosim.org/docs/harmonic/spawn_urdf/), [ROS 2에서 Gazebo 모델 생성](https://gazebosim.org/docs/harmonic/ros2_spawn_model/).
