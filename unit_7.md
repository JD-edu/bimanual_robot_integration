# Unit 7 — 모바일 베이스와 로봇암 연동

## 구현 목표

`so101_mobile_manipulation` Python 패키지가 Nav2 이동과 로봇암 작업을 한 작업으로 묶는다. 기본 시나리오는 **암 home → 지도 목표 이동 → 베이스 정지 확인 → 암 ready → 그리퍼 open/close → 암 home** 순서다. 목표는 `map` 좌표계의 `(x, y, yaw)`로 지정한다. 이 단계의 그리퍼 동작은 물체를 집는 작업이 아니라 제어 연동을 확인하는 예제다. 물체 인식과 목표 위치 계산은 유닛 8에서 추가한다.

`unit_7.launch.py`는 유닛 6 Nav2 launch를 포함하면서 `arm_control:=true`를 전달한다. 따라서 Gazebo, `/clock`, 로봇 모델은 각각 한 번만 실행되고, 같은 모델에서 Nav2와 ROS 2 Control 관절 궤적 컨트롤러가 동작한다. 유닛 3·6의 기본 launch는 기존처럼 `arm_control:=false`가 기본값이다.

작업 실행기는 `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)와 `/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`)를 사용한다. 이동이 성공한 뒤 `/odom`의 선속도 0.03 m/s 미만, 각속도 0.05 rad/s 미만 상태가 신선한 메시지로 0.5초 지속되어야 암 작업을 시작한다. 액션 거부, 실패, 시간 초과, 중단이 발생하면 진행 중인 목표를 취소하고 `/cmd_vel`에 영속도를 발행하며 작업을 실패 코드로 종료한다. 중단된 뒤 암을 자동으로 움직이지 않는다.

## 빌드와 실행

기존 유닛 4·5·6 Gazebo launch를 종료한 뒤 통합 launch 하나만 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_navigation so101_mobile_manipulation --symlink-install
source install/setup.bash
ros2 launch so101_mobile_manipulation unit_7.launch.py gui:=false
```

다른 터미널에서 같은 ROS 환경을 source하고 작업을 시작한다. Gazebo 시간 사용을 위해 `--sim-time`을 지정한다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/robo/bimanual_robot_ros_integration/bimanual_ws/install/setup.bash
ros2 run so101_mobile_manipulation run_task --sim-time --x 0.6 --y 0.0 --yaw 0.0 --timeout 120
```

`--x`, `--y`는 미터, `--yaw`는 라디안이며 기본값은 `(0.6, 0.0, 0.0)`이다. `--timeout`은 이동 액션의 실제 경과 시간 제한이다. 다른 저장 지도를 쓰려면 launch에 `map:=/절대경로/지도.yaml`을 지정하고, 그 지도 안의 안전한 목표를 선택한다. 상태 확인 명령:

```bash
ros2 topic info /clock
ros2 lifecycle get /bt_navigator
ros2 action list -t
```

## 실제 로봇으로 확장

작업 실행기는 ROS 액션 인터페이스에만 의존한다. 실제 로봇에서는 Gazebo용 `unit_7.launch.py`를 사용하지 않고 실제 베이스 드라이버, 위치 추정·Nav2, SO101 하드웨어 드라이버가 같은 액션·토픽을 제공하도록 구성한다. STS3215 명령은 이 작업 실행기에 직접 넣지 않고 암 컨트롤러의 하드웨어 계층에 구현한다. 실제 로봇 실행에서는 `--sim-time`을 생략한다. 암의 `home`, `ready`, 그리퍼 개폐 값은 현재 교육용 시뮬레이션 값이므로 실기에서 관절 범위, 충돌, 그리퍼 방향을 확인한 뒤 조정한다. 이후 IK나 MoveIt을 쓰더라도 작업 단계와 액션 인터페이스는 유지할 수 있다.

## 검증 결과

- `so101_navigation`, `so101_mobile_manipulation` 빌드 및 Python 문법 검사 통과.
- 별도 ROS 도메인과 Gazebo 파티션에서 통합 launch 실행. `/clock` 발행자 1개, Nav2 `bt_navigator` 활성화, 세 액션 서버 확인.
- 기본 목표 `(0.6, 0.0, 0.0)` 이동 성공, `/odom` 정지 확인 성공, `ready → open → close → home` 성공. 작업 명령은 종료 코드 0과 `Mobile manipulation task completed`를 출력했다.
