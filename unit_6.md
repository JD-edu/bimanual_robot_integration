# Unit 6 — 지도 기반 자율주행 고도화

## 목표와 구성

유닛 3의 저장 지도·AMCL·Nav2 단일 목표 주행을 경유점 주행과 제한된 복구 동작으로 확장한다. 기존 Python 패키지 `so101_navigation`에 유닛 6 전용 launch, 경로 실행 CLI, 경로 파일, 복구 행동 트리를 추가했다. 새 SLAM이나 별도 Gazebo 인스턴스는 필요하지 않다.

`unit_6.launch.py`는 유닛 3 내비게이션 launch를 포함해 Gazebo를 **한 번** 시작한다. 별도 lifecycle manager가 `waypoint_follower`를 활성화한다. `waypoint_follower`는 `/follow_waypoints` 액션을 제공하고, 각 경유점에서 기존 `/navigate_to_pose`를 호출한다. `stop_on_failure: true`이므로 한 지점에 실패하면 다음 지점으로 넘어가지 않는다.

## 복구 정책

기존 `behavior_server`의 비용 지도 지우기·회전·대기·후진 동작을 `behavior_trees/unit_6_recovery.xml`에서 사용한다. `NavigateRecovery` 재시도 횟수는 2회이고, 회전은 0.6rad, 대기는 2초, 후진은 0.15m를 0.10m/s로 명령한다. 경로 계획이나 추종 자체에 실패하면 비용 지도를 지우고 한 번 재시도한다. 이 설정도 실제 공간에서 충돌을 피한다는 보장은 아니므로 장애물과 정지 공간을 확인해야 한다.

`follow_route` CLI는 `map` 프레임의 YAML 경유점을 검증하고, 현재 경유점과 실패 지점을 기록한다. 경로 전체의 제한 시간은 기본 240초다. 시간이 지나면 액션을 취소하고 영속도 명령을 발행한다. 안전한 경로를 고른 뒤 실행하고, 텔레옵과 동시에 명령하지 않는다.

## 빌드와 기본 경로 시험

다른 Gazebo launch를 모두 종료한 뒤 첫 번째 터미널에서 실행한다. 특히 유닛 4·5 launch와 동시에 실행하면 `/clock`이 중복 발행되어 TF와 AMCL이 시간 점프를 겪는다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_navigation
source install/setup.bash
ros2 launch so101_navigation unit_6.launch.py gui:=false
```

GUI가 필요하면 `gui:=false`를 생략한다. 기존 유닛 3 지도 외의 저장 지도를 쓰려면 `map:=/절대경로/지도.yaml`을 지정한다. 새 터미널에서 같은 ROS 환경을 source한 뒤 서버 상태와 경로를 확인한다.

```bash
ros2 lifecycle get /waypoint_follower
ros2 lifecycle get /bt_navigator
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 run so101_navigation follow_route --timeout 180
```

기본 `config/unit_6_route.yaml`은 시작 위치 주변의 안전한 경유점 4개 `(0.6, 0.0) → (0.6, 0.5) → (0.0, 0.5) → (0.0, 0.0)`을 순서대로 방문한다. 사용자 경로는 `--route /절대경로/route.yaml`로 지정한다. YAML 형식은 다음과 같다.

```yaml
frame_id: map
waypoints:
  - {x: 0.6, y: 0.0, yaw: 0.0}
  - {x: 0.6, y: 0.5, yaw: 1.57}
```

## 복구·실패 시험

기본 경로를 마친 뒤 격리된 시뮬레이션에서만 아래 장애물을 생성한다. 로봇 앞 `(0.8, 0.0)`에 정적 상자를 놓고 같은 위치를 경유점으로 지정한다.

```bash
ros2 run ros_gz_sim create -world unit_1 \
  -file src/so101_navigation/worlds/unit_6_blocker.sdf \
  -name unit_6_blocker -x 0.8 -y 0.0 -z 0.3
ros2 run so101_navigation follow_route \
  --route src/so101_navigation/config/unit_6_blocked_route.yaml --timeout 45
```

정체가 발생하면 Nav2 로그에서 `Failed to make progress`, 비용 지도 지우기 요청, 재계획을 확인한다. 제한 시간에 도달하면 CLI가 액션을 취소하고 실패 코드로 종료하며, Nav2 컨트롤러가 로봇을 정지해야 한다. 지도 밖 목표는 즉시 거부될 수 있으며, 이는 복구 동작 시험이 아니다. 장애물 시험 후에는 Gazebo를 재시작해 상자를 제거한다.

## 검증 결과

- Python 문법, 경로 파일, 행동 트리 XML, 인터페이스 계약 검사 통과.
- `waypoint_follower`와 `bt_navigator` 활성화, 유닛 6 복구 XML 적용 확인.
- 기본 경로 4개 지점 모두 도착하여 `Completed 4 waypoints` 출력.
- 장애물 시험에서 정체 감지 후 비용 지도를 지우고 재시도; 45초 제한 시간 후 경로 취소·정지 확인.
- 별도 실행 중인 유닛 5 launch가 있을 때 `/clock` 발행자 2개로 시간 점프가 발생했다. 유닛 6을 별도 ROS 도메인과 Gazebo 파티션으로 분리하자 `/clock` 발행자가 1개로 확인됐다.

참고: [Nav2 Waypoint Follower](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/waypoint_follower/), [Nav2 복구 행동 트리](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/detailed_behavior_tree_walkthrough/detailed_behavior_tree_walkthrough/).
