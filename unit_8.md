# Unit 8 — 깊이 카메라와 물체 인식

## 구성

유닛 8은 센서 입력과 인식을 분리한 두 Python 패키지로 구성한다.

| 패키지 | 역할 |
| --- | --- |
| `so101_sensors` | Gazebo RGBD 카메라 센서, ROS 광학 좌표계, 영상·깊이·CameraInfo 브리지, 검증용 빨간 표적 |
| `so101_perception` | 빨간 표적 검출, 깊이로 3D 점 계산, TF로 `arm_base_link` 좌표 변환 |

기존 URDF의 `depth_camera_link`는 외형·장착 링크다. 시뮬레이션을 시작할 때 `camera_urdf()`가 Gazebo 전용 RGBD 센서와 `depth_camera_optical_frame`을 생성한다. 원본 URDF 파일은 바꾸지 않는다. `robot_state_publisher`가 카메라 광학 좌표계의 TF를 발행한다. 인식 노드는 물체 자체의 TF를 발행하지 않고 표적 위치를 `PointStamped`로 발행한다.

센서 토픽은 `/camera/color/image_raw` (`rgb8`), `/camera/depth/image_raw` (`32FC1`, 미터), `/camera/depth/camera_info`이다. 이 토픽은 시뮬레이션에서는 Gazebo 브리지가 제공하고, 실제 로봇에서는 카메라 드라이버가 같은 인터페이스를 제공하도록 한다.

## 물체 인식 동작

`red_target_detector`는 RGB 영상의 HSV 빨강 영역 중 가장 큰 윤곽을 찾는다. 같은 시각의 깊이 영상에서 윤곽 내부의 유효 거리값을 모아 중앙값을 사용한다. `CameraInfo`의 초점거리·주점으로 광학 좌표의 3D 점을 계산한 후, 영상 시각의 TF를 사용해 `arm_base_link` 좌표로 변환한다.

- `/perception/red_target/point`: 검출된 표적 중심의 `geometry_msgs/msg/PointStamped`. 성공한 프레임에서만 발행한다.
- `/perception/red_target/found`: 프레임마다 검출·좌표 변환 성공 여부를 나타내는 `std_msgs/msg/Bool`.

색상 영역이 너무 작거나, 깊이가 유효하지 않거나, RGB·깊이 시각 차이가 0.15초를 넘거나, TF가 없으면 `found=false`이며 새 위치를 발행하지 않는다. 소비자는 `found`와 위치 메시지 시각을 함께 확인해야 한다. 현재 인식기는 **빨간 표적 한 종류를 검증하는 교육용 알고리즘**이다. 물체의 자세·파지점은 계산하지 않는다.

## 빌드와 실행

기존 Gazebo launch를 모두 종료하고 하나의 통합 launch를 시작한다.

```bash
cd /home/robo/bimanual_robot_ros_integration/bimanual_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select so101_sensors so101_perception --symlink-install
source install/setup.bash
ros2 launch so101_perception unit_8.launch.py gui:=false
```

다른 터미널에서 다음을 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
source /home/robo/bimanual_robot_ros_integration/bimanual_ws/install/setup.bash
ros2 topic info /clock
ros2 topic echo --once /camera/depth/camera_info --field header
ros2 topic echo --once /perception/red_target/found
ros2 topic echo --once /perception/red_target/point
ros2 run tf2_ros tf2_echo arm_base_link depth_camera_optical_frame
```

검증용 빨간 표적은 로봇 정면의 Gazebo 좌표 `(1.0, 0.0, 0.75)`에 놓인다. 실제 카메라를 사용할 때는 `so101_perception`의 검출 노드만 실행하고, 실제 드라이버가 같은 영상·CameraInfo 토픽과 정확한 광학 프레임 TF를 제공해야 한다. 카메라 보정과 장착 위치는 실측해야 한다.

## 모방학습과의 연결

향후 `so101_il`은 원본 RGB·깊이 영상과 로봇 관절·그리퍼 상태를 시연 데이터로 기록할 수 있다. 위치 기반 정책은 `/perception/red_target/point`와 `found`도 입력으로 사용할 수 있다. 학습과 실행의 입력 구성을 일치시키며, 표적이 사라진 프레임의 과거 위치를 현재 위치처럼 사용하지 않는다.

## 검증 결과

- 두 패키지 빌드와 launch 인자 검사 통과.
- 격리된 ROS 도메인·Gazebo 파티션에서 RGB `rgb8`, 깊이 `32FC1`, CameraInfo 발행 확인. CameraInfo 프레임은 `depth_camera_optical_frame`, 내부 파라미터의 초점거리는 약 277 px이다.
- `/clock` 발행자 1개 확인.
- `found=true`, `/perception/red_target/point`가 `arm_base_link` 프레임으로 발행됨을 확인. 예시 좌표는 `(0.92, -0.12, 0.11)` m이다.

참고: [Gazebo RGBD 센서 예제](https://github.com/ros-navigation/docs.nav2.org/blob/rolling/docs/configuration_and_development/first_time_robot_setup_guide/sensors/setup_sensors.md), [ros_gz_bridge 설정](https://gazebosim.org/docs/harmonic/ros2_integration/).
