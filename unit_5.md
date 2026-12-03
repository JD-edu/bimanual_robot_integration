# Unit 5 — SO101 로봇암 IK와 경로 계획

## 목표와 구성

MoveIt 2로 말단 위치의 IK를 계산하고 충돌을 검사한 뒤 관절 궤적을 계획·실행한다. 기존 유닛 4의 `arm_controller`와 `gripper_controller`를 재사용한다. MoveIt은 관절 명령을 만드는 상위 구성 요소이며, 향후 실제 로봇의 IK나 모방학습 정책은 같은 관절 제어 인터페이스를 사용하면서 다른 구현을 선택할 수 있다.

`so101_arm_moveit` 패키지는 SRDF, KDL 위치 IK, OMPL 계획, MoveIt 컨트롤러 매핑, RViz 설정, Gazebo 책상 충돌 객체, 계획·실행 예제를 제공한다. `unit_5.launch.py`가 유닛 4의 Gazebo launch를 포함해 Gazebo를 한 번만 시작한다.

## 로봇 모델과 계획 그룹

- SRDF 로봇 이름은 기존 URDF의 `so101_mobile`과 일치한다.
- `arm` 그룹은 `arm_base_link`에서 `gripper_frame_link`까지의 5관절 체인이다. `gripper`는 별도 그룹이다.
- 암이 5자유도이므로 임의의 3D 위치와 방향을 동시에 만족시키지 못한다. `kinematics.yaml`의 KDL `position_only_ik: true`로 우선 말단 **위치** 목표를 푼다.
- `home`, `ready`, 그리퍼 `open`, `close` 자세를 SRDF에 정의했다.
- SRDF에서 제외한 충돌 쌍은 조립 상태에서 닿는 프레임·휠·센서 마운트에 한정했다. 암과 차체 사이의 다른 충돌 검사는 유지한다.
- `add_world_obstacles`가 Gazebo 월드의 책상 3개를 상판과 양쪽 지지대, 총 9개 충돌 객체로 계획 장면에 등록한다. 객체 좌표는 로봇 베이스가 Gazebo 기본 위치 `(0, 0, 0)`에 정지해 있다는 전제다. 베이스가 이동하면 객체 좌표를 `map` 또는 `odom` 기준으로 다시 제공해야 한다.

## 제어 연결

`moveit_controllers.yaml`은 MoveIt의 `arm` 궤적을 `/arm_controller/follow_joint_trajectory`에, 그리퍼 궤적을 `/gripper_controller/follow_joint_trajectory`에 연결한다. 두 액션 서버는 유닛 4의 `joint_trajectory_controller` 인스턴스가 제공한다. `move_group`은 `/joint_states`를 읽고 `/move_action`을 제공한다. 모든 시뮬레이션 노드는 `use_sim_time=true`를 사용한다.

## 빌드와 실행

MoveIt 2, OMPL, RViz 패키지가 설치되어 있어야 한다. 이 PC에는 현재 필요한 MoveIt 구성 요소가 설치되어 있다. 새 터미널에서 다음을 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_description so101_gazebo so101_arm_control so101_arm_moveit --symlink-install
source install/setup.bash
ros2 launch so101_arm_moveit unit_5.launch.py
```

화면이 없는 경우 `gui:=false rviz:=false`를 추가한다. 별도의 `unit_4.launch.py`, 지도 작성 또는 내비게이션 launch를 동시에 실행하지 않는다. `arm_controller`와 `gripper_controller`가 활성화되고 `move_group`이 준비될 때까지 기다린다.

다른 터미널에서 같은 환경을 source한 뒤 확인한다.

```bash
ros2 control list_controllers
ros2 action list | grep -E 'move_action|follow_joint_trajectory'
ros2 launch so101_arm_moveit demo.launch.py
```

`demo.launch.py`는 먼저 `ready` 관절 자세를 계획·실행한다. 이어 알려진 관절 자세를 FK로 계산해 도달 가능한 말단 위치를 만들고, 그 위치에 대한 IK를 풀어 다시 계획·실행한다. 결과 로그의 `IK, planning, and execution succeeded`가 두 실행의 성공 기준이다. RViz에서는 MotionPlanning 표시에서 `arm` 그룹을 선택해 계획 경로와 충돌 객체를 볼 수 있다.

## 검증 결과와 범위

- `so101_arm_moveit` 빌드 성공, launch 로드 성공.
- Gazebo에서 유닛 4 암·그리퍼 컨트롤러 활성화, MoveIt `/move_action` 서버 확인.
- `ready` 자세의 41점 궤적 계획·실행 성공.
- FK로 만든 말단 위치의 위치 IK에서 11점 궤적 계획·실행 성공.
- 책상 3개의 상판과 지지대 9개 충돌 객체가 MoveIt 계획 장면에 등록됨.
- Gazebo의 물체 위치를 자동 추적하거나 깊이 카메라로 새 장애물을 갱신하지는 않는다. 이는 유닛 7·8의 모바일 조작 및 인식 단계에서 확장한다.

참고: [MoveIt 설정](https://moveit.picknik.ai/main/doc/how_to_guides/moveit_configuration/moveit_configuration_tutorial.html), [MoveIt 컨트롤러](https://moveit.picknik.ai/main/doc/examples/controller_configuration/controller_configuration_tutorial.html), [MoveIt IK](https://github.com/moveit/moveit2_tutorials/blob/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.rst).
