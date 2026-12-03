# Unit 9 — 모방학습 데이터 수집과 제한된 정책 재현

## 패키지와 입력·출력 계약

`so101_il`은 시연 기록, 정책 학습, 정책 실행을 담당하는 Python 패키지다. 모델 파일은 패키지의 소스코드와 별도로 생성되는 `.npz` 산출물이다. 따라서 새 ROS 패키지를 모델마다 만들 필요는 없다. 나중에 PyTorch·LeRobot 등 다른 정책을 쓰면 현재 정책 선택 부분을 교체할 수 있다.

| 구분 | ROS 인터페이스 | 데이터 의미 |
| --- | --- | --- |
| 센서 입력 | `/camera/color/image_raw` (`sensor_msgs/Image`) | RGB 영상 `rgb8`, 240×320×3 |
| 센서 입력 | `/camera/depth/image_raw` (`sensor_msgs/Image`) | 깊이 `32FC1`, 240×320, 미터 |
| 로봇 상태 | `/joint_states` (`sensor_msgs/JointState`) | 암 5관절과 그리퍼 현재 위치, 라디안 |
| 인식 입력 | `/perception/red_target/point` (`geometry_msgs/PointStamped`) | `arm_base_link` 좌표의 표적 XYZ, 미터 |
| 인식 유효성 | `/perception/red_target/found` (`std_msgs/Bool`) | 유효한 표적 검출 여부 |
| 시연 명령 | `/il/demo_command` (`sensor_msgs/JointState`) | 6관절 목표 위치. 시연 기록용 라벨 |
| 정책 출력 | 두 `FollowJointTrajectory` 액션 | 암 5관절과 그리퍼 1관절의 목표 위치 |

시연 에피소드 `.npz`에는 `observation[N,9] = [관절 6, 표적 XYZ 3]`, `target[N,6] = [암 목표 5, 그리퍼 목표 1]`, `step[N]`, `color[N,240,320,3]`, `depth[N,240,320]`, `stamp_ns[N]`와 스키마·관절 순서를 저장한다. **현재 학습기는 9차원 상태·표적 위치만 사용**한다. 원본 RGBD도 함께 저장하므로 향후 영상 기반 정책 학습에 사용할 수 있다. 사진과 깊이 자체를 학습하는 모델이 현재 구현됐다는 뜻은 아니다.

`/il/demo_command`는 **실행 명령 토픽이 아니라 기록용 라벨**이다. `demo_sequence`가 이 라벨을 발행하고 실제 이동은 두 컨트롤러 액션으로 실행한다. 다른 텔레옵 도구를 만들 때도 명령을 실행하는 쪽에서 동일한 6관절 목표 라벨을 함께 발행하면 기록할 수 있다.

## 모델과 안전 범위

현재 학습기는 같은 단계에서 관측이 가장 가까운 시연 사례의 목표 관절값을 반환하는 **사례 기반 모방 정책**이다. 단순하지만 파일로부터 실제 시연을 학습해 출력하는 정책이다. 시연이 전혀 없다면 `--model` 실행은 불가능하다. `--scripted`는 연결 점검용 규칙 기반 시퀀스이며 학습 모델로 취급하지 않는다.

정책 출력은 URDF 관절 한계를 검사한다. 현재 관측이 시연 범위를 크게 벗어나거나 표적이 보이지 않거나 상태 토픽이 오래됐으면 실행을 중단한다. 각 관절 액션의 수락·완료·오류를 확인하고 실패 시 다음 단계로 넘어가지 않는다. 이 정책은 **정지한 베이스 앞의 빨간 표적을 보는 5단계 관절 동작**에만 적용한다. 표적을 실제로 집는 동작, 충돌 회피, 영상 기반 일반화, 고주파 실시간 서보 제어는 포함하지 않는다.

## 빌드와 시연 기록

기존 Gazebo launch를 종료하고 첫 번째 터미널에서 실행한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_il --symlink-install
source install/setup.bash
ros2 launch so101_il unit_9.launch.py gui:=false
```

두 번째 터미널에서 기록기를 먼저 시작한다. 경로는 예시이며 원하는 쓰기 가능 경로로 바꿀 수 있다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/robo/bimanual_robot_ros_integration/bimanual_ws/install/setup.bash
ros2 run so101_il record_demo --output /tmp/episode_01.npz --steps 5 --timeout 120
```

세 번째 터미널에서 검증용 시연을 수행한다. 카메라·표적 인식과 기록기가 준비될 때까지 기다린 후 5개 라벨과 관절 액션을 순서대로 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/robo/bimanual_robot_ros_integration/bimanual_ws/install/setup.bash
ros2 run so101_il demo_sequence
```

다양한 시작 상태와 표적 위치의 시연을 별도 파일에 반복 기록하면 사례 기반 정책의 적용 범위를 넓힐 수 있다. 에피소드마다 같은 단계 수와 관절 순서가 필요하다.

## 학습과 재생

```bash
ros2 run so101_il train_policy /tmp/episode_01.npz --output /tmp/policy.npz
ros2 run so101_il run_policy --model /tmp/policy.npz
```

여러 시연은 `train_policy episode_01.npz episode_02.npz ... --output policy.npz`처럼 전달한다. 연결만 검사하려면 `ros2 run so101_il run_policy --scripted`를 쓴다. 정책 파일은 시연 데이터와 관절 목표값을 포함하므로 실제 실험에서는 버전과 출처를 관리한다. 현재 실행은 각 단계에 2초 암 궤적과 1초 그리퍼 궤적을 보내는 저속 작업이다. 추후 고속 정책에는 별도 제어 주기·지연 측정과 안전 계층이 필요하다.

## 검증 결과

- 패키지 빌드, launch 인자 확인, 인터페이스 계약 검사 3건 통과.
- 격리된 Gazebo에서 5단계 시연을 실제 `FollowJointTrajectory` 액션으로 실행하고 RGBD·관절·표적 위치를 담은 에피소드 파일을 저장했다.
- 데이터 형태: `observation (5,9)`, `target (5,6)`, `color (5,240,320,3)`, `depth (5,240,320)`.
- 해당 시연으로 정책 파일을 학습한 후 `--model` 모드에서 5단계 전부 실행하여 `Policy rollout complete`를 확인했다.
