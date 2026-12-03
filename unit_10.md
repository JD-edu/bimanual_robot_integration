# Unit 10 — 전체 시스템 통합 시험

## 목표

`so101_bringup` Python 패키지로 하나의 Gazebo에서 Nav2, SO101 암 컨트롤러, RGBD 카메라, 표적 인식을 실행한다. 작업 실행기는 **암 이동 자세 → 지도 목표로 접근 → 베이스 정지 확인 → 표적 연속 검출 → 유닛 9 학습 정책 실행 → 암 home 확인 → 출발 지점 복귀** 순서를 검증한다. `--scripted`는 모델 없는 연결 시험이며 학습 정책 성공으로 취급하지 않는다.

`unit_10.launch.py`는 `so101_sensors`의 로봇·카메라 Gazebo를 시작하고, Nav2에는 `start_sim:=false`를 전달한다. 따라서 Gazebo와 `/clock`은 한 번만 시작된다. 기존 유닛 3·6·7 launch에서는 `start_sim:=true`가 기본값이다. `unit_10.launch.py`는 자동으로 로봇을 움직이지 않는다. 준비가 된 뒤 별도 터미널에서 `run_scenario`를 실행한다.

## 통과 조건

1. `/clock` 발행자가 하나여야 한다.
2. 암·그리퍼를 이동용 home 자세로 만든 뒤 `/navigate_to_pose`로 기본 작업 위치 `(0.6, 0.0, 0.0)`에 도착해야 한다.
3. `/odom`에서 선속도 0.03 m/s 미만, 각속도 0.05 rad/s 미만 상태가 0.5초 지속되어야 한다.
4. `arm_base_link` 좌표의 표적 위치가 신선한 메시지로 3회 연속 검출되어야 한다.
5. 학습 정책의 각 6관절 목표를 암 5관절·그리퍼 1관절 `FollowJointTrajectory` 액션에 보내고 결과를 확인해야 한다. 마지막 실제 관절 상태가 home·그리퍼 close 목표에서 0.15 rad 이내여야 한다.
6. `/navigate_to_pose`로 출발 위치 `(0, 0, 0)`에 복귀하고 정지를 확인해야 한다.

액션 실패, 시간 초과, 표적 소실, 범위를 벗어난 정책 입력·출력에서 다음 단계는 실행하지 않는다. 진행 중인 액션을 취소하고 영속도 `/cmd_vel`을 발행한다. 출발 전 home 동작은 안전한 이동 자세를 만들기 위한 단계이므로 주행 실패 시험에서도 수행된다. 이 시나리오는 표적을 **실제로 파지했다는 검증이 아니다**. 유닛 9 정책은 5단계 관절 동작을 재현하며 파지점 계산·물체 접촉·물체 이동은 포함하지 않는다.

## 빌드와 정상 시험

기존 Gazebo launch를 모두 종료하고 첫 번째 터미널에서 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_navigation so101_sensors so101_bringup --symlink-install
source install/setup.bash
ros2 launch so101_bringup unit_10.launch.py gui:=false
```

다른 터미널에서 동일한 ROS 환경을 source하고 학습 정책 파일을 지정한다.

```bash
ros2 run so101_bringup run_scenario --model /절대경로/policy.npz --nav-timeout 120
```

정책 파일이 없으면 `--scripted`로 연결만 시험한다. 학습 정책 시험을 위해서는 유닛 9의 시연을 작업 위치에서 기록해야 한다. `--prepare`는 작업 위치로 이동하고 표적을 확인한 뒤 멈추므로 이 상태에서 `record_demo`와 `demo_sequence`를 실행할 수 있다. 정책 학습 후 Gazebo를 재시작해 출발 위치에서 전체 시나리오를 실행한다.

```bash
ros2 run so101_bringup run_scenario --prepare
ros2 run so101_il record_demo --output /tmp/work_episode.npz --steps 5
# 다른 터미널: ros2 run so101_il demo_sequence
ros2 run so101_il train_policy /tmp/work_episode.npz --output /tmp/work_policy.npz
```

기본 목표 외의 검증 위치는 `--x`, `--y`, `--yaw`로 지정할 수 있다. 저장 지도를 바꾸려면 launch에 `map:=/절대경로/지도.yaml`을 전달한다. 모델은 시연한 카메라·표적 배치와 비슷한 조건에서만 사용한다.

## 실패 시험

접근 경로가 불가능하면 정책을 시작하지 않아야 한다.

```bash
ros2 run so101_bringup run_scenario --scripted --x 100 --nav-timeout 15
```

표적이 없는 상태는 별도 시뮬레이션에서 `spawn_target:=false`로 시험한다. 접근은 성공할 수 있지만 표적 연속 검출에서 실패하고 정책은 시작하지 않아야 한다.

```bash
ros2 launch so101_bringup unit_10.launch.py gui:=false spawn_target:=false
# 다른 터미널:
ros2 run so101_bringup run_scenario --model /절대경로/policy.npz
```

## 검증 결과

- `so101_navigation`, `so101_sensors`, `so101_bringup` 빌드 및 launch 인자 검사 통과.
- 격리된 ROS 도메인·Gazebo 파티션에서 `/clock` 발행자 1개, `(0.6,0,0)` 접근, 정지 확인, 표적 3회 검출, 유닛 9 학습 정책 5단계, 실제 관절 home 확인, `(0,0,0)` 복귀 및 정지까지 성공. `Unit 10 integrated scenario completed`와 종료 코드 0 확인.
- 지도 밖 목표 `(100,0,0)`에서는 접근 액션 오류로 종료 코드 1; 정책 단계는 실행되지 않았다.
- `spawn_target:=false`에서는 접근 후 `No three consecutive fresh target detections`로 종료 코드 1; 정책 단계는 실행되지 않았다.
