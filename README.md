[![라바콘 중앙경로 생성 데모](https://img.youtube.com/vi/NC2RWVovSxQ/maxresdefault.jpg)](https://youtu.be/NC2RWVovSxQ)

사진을 누르시면 유튜브로 연결됩니다.

# autorace_rubber_centerline

2D LiDAR로 라바콘을 검출하고 중앙 주행 경로를 생성하는 ROS 2 C++ 패키지. LIMO Pro의 라바콘 구간 주행을 위해 개발했으며, 센서 입력부터 경로 생성까지 RViz 없이 실행할 수 있다.

`LaserScan`과 관측 시각의 TF를 받아 콘 후보를 추출하고, 원호 검사와 Delaunay 삼각분할, 경계 제약을 적용한 빔 탐색으로 경로를 계산한다. 출력은 `nav_msgs/Path`와 경로 유효기간·상태를 포함한 `ConeTrajectory`다. 기존 PD/Pure Pursuit 추종기는 선택적으로 함께 실행한다.

현재 코드는 `DCAM1/autorace_2026`의 `main` 커밋 [`0a3aab6`](https://github.com/DCAM1/autorace_2026/commit/0a3aab61ae93d8fc87584fd36f2c422fff9cef19)을 기준으로 동기화했다. 원호 게이트 기본값은 **콘 2개**다. 이전 1개 게이트 브랜치로 전환할 필요 없이 이 저장소의 `main`을 사용한다.

## 빌드

Ubuntu 22.04, ROS 2 Humble, C++17 기준. ROS 2 설치 후 다음 의존성을 추가한다.

```bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions \
  libeigen3-dev libyaml-cpp-dev ros-humble-ament-cmake-gtest \
  ros-humble-rclcpp ros-humble-rclpy ros-humble-rcl-interfaces ros-humble-ament-index-cpp \
  ros-humble-ament-index-python ros-humble-tf2 ros-humble-tf2-ros \
  ros-humble-sensor-msgs ros-humble-nav-msgs ros-humble-geometry-msgs \
  ros-humble-std-msgs ros-humble-ackermann-msgs \
  ros-humble-visualization-msgs ros-humble-diagnostic-msgs \
  ros-humble-rosidl-default-generators ros-humble-ros2launch

git clone https://github.com/YJS906/autorace_rubber_centerline.git
cd autorace_rubber_centerline
./scripts/build_cpp.sh
./scripts/test_cpp.sh
```

빌드 스크립트는 `rubber_control_msgs`, `rubber_cone_cpp`, `rubber_control`을 `Release` 모드로 빌드한다. 결과는 `build_cpp/`, `install_cpp/`, `log_cpp/`에 생성한다. Urinay와 경계 제약 코드는 저장소에 포함되어 있어 빌드 중 별도로 내려받지 않는다.

## 실행

### 경로 생성기

LiDAR 드라이버와 odometry/TF publisher를 먼저 실행한다. 필요한 TF는 관측 시각의 `odom ↔ scan frame`과 `base_link ↔ scan frame`이다.

```bash
source /opt/ros/humble/setup.bash
source install_cpp/setup.bash

ros2 run rubber_cone_cpp cone_node --ros-args \
  -p scan_topic:=/scan \
  -p fixed_frame:=odom \
  -p body_frame:=base_link
```

생성된 경로와 상태를 확인한다.

```bash
ros2 topic echo /rubber_cone/trajectory
ros2 topic echo /planning/cone_centerline --once
```

경로 생성기 단독 실행은 차량 제어 명령을 발행하지 않는다. `/planning/cone_speed_ref`는 외부 제어기에 전달할 목표 속도이며 기본값은 0.3m/s다.

### rosbag 재생

```bash
# 터미널 1 — 위의 ROS 환경 설정 후 실행
ros2 run rubber_cone_cpp cone_node --ros-args -p use_sim_time:=true

# 터미널 2 — 센서와 TF만 재생
source /opt/ros/humble/setup.bash
ros2 bag play /path/to/bag --clock --topics /scan /tf /tf_static
```

Bag에 들어 있는 스캔 토픽이나 프레임 이름이 다르면 `scan_topic`, `fixed_frame`, `body_frame`을 맞춘다. 경로 출력 토픽까지 재생하면 새로 계산한 결과와 섞이므로 입력 토픽만 재생한다.

### 추종기 포함 실행

기존 독립 실행용 추종기를 함께 사용할 수 있다. 기본값 `drive:=false`에서는 시험용 명령 토픽으로 출력한다.

```bash
./scripts/run_cpp_rubber.sh drive:=false speed_mps:=0.3

# Bag 입력으로 경로 생성과 추종 명령 확인
./scripts/run_cpp_rubber.sh drive:=false use_sim_time:=true speed_mps:=0.3

# 실시간 센서 입력으로 차량 명령 출력
./scripts/run_cpp_rubber.sh drive:=true speed_mps:=0.3 command_interface:=ackermann
```

| 설정 | 출력 토픽 |
|---|---|
| `drive:=false command_interface:=ackermann` | `/rubber_control/test/ack_cmd` |
| `drive:=false command_interface:=twist` | `/rubber_control/test/cmd_vel` |
| `drive:=true command_interface:=ackermann` | `/limo/ack_cmd` |
| `drive:=true command_interface:=twist` | `/cmd_vel` |

`drive:=true`와 `use_sim_time:=true`의 조합은 launch에서 거부한다. 추종 방식은 `controller:=pd` 또는 `controller:=pure_pursuit`로 선택한다. `speed_mps`를 생략하면 기존 launch 기본값인 0.7m/s가 적용된다. 이 값은 독립 추종기 설정이며, 플래너의 `base_speed_mps`와는 별개다.

## ROS 인터페이스

| 방향 | 토픽 | 타입 | 용도 |
|---|---|---|---|
| 입력 | `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR 스캔, SensorData QoS |
| 입력 | `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | 관측 시각의 센서·차량 pose |
| 입력 | `/mission/course_reset` | `std_msgs/msg/Bool` | `true` 수신 시 경로 및 내부 이력 무효화 |
| 출력 | `/rubber_cone/trajectory` | `rubber_control_msgs/msg/ConeTrajectory` | 경로, 상태, 속도 비율, 만료 시각 |
| 출력 | `/planning/cone_centerline` | `nav_msgs/msg/Path` | 외부 경로 선택기·제어기용 중앙경로 |
| 출력 | `/planning/cone_speed_ref` | `std_msgs/msg/Float64` | 목표 속도, 정지 시 0 |

`ConeTrajectory`는 Reliable / Transient Local / depth 1로 발행한다. `path`, `state`, `stop_reason`, `valid_until`, `speed_scale`, `source_id`, `epoch`, `sequence`를 하나의 메시지에 담는다. 소비자는 상태와 유효기간을 함께 확인해야 한다.

경로는 스캔의 `header.frame_id`와 취득 시각을 유지한다. `base_link` 좌표가 필요한 제어기는 해당 시각의 TF로 변환해야 한다. 경로 생성 실패 시 빈 경로와 `STOP`을 발행하고 속도 출력은 0으로 설정한다.

## 경로 생성 과정

```mermaid
flowchart LR
    A[LaserScan + TF] --> B[범위 제한 · 클러스터링]
    B --> C[콘 후보 추출]
    C --> D{원호 통과 콘 ≥ 2}
    D -->|아니오| E[STOP · 이력 초기화]
    D -->|예| F[시간 이력 · 좌우 경계 추정]
    F --> G[Delaunay · 변 중점 후보]
    G --> H[경계 제약 · 빔 탐색]
    H --> I[중앙경로 발행]
```

1. 거리와 ROI를 제한하고 스캔의 인접 빔을 적응형 거리 기준으로 묶는다. 점 수, 지름, 깊이, PCA 두께로 콘 후보를 거른다.
2. 후보 점군에 원을 피팅하고 반지름, 잔차, 원호 각도, 센서 방향 조건을 검사한다. 현재 스캔에서 통과한 콘이 2개 미만이면 이전 경로를 비우고 정지한다.
3. 게이트가 열리면 **기본 검출을 통과한 후보 전체**를 경로 계산에 사용한다. 원호 검사는 경로 생성 허가 조건이며, 통과 후보만 남기는 필터가 아니다.
4. odom 좌표에서 콘의 시간 대응과 좌우 이력을 관리한다. Delaunay 변의 중점을 경로 후보로 만들고, 경계 간격·트랙 폭·교차 제약을 적용해 빔 탐색한다.
5. 이전 경로를 현재 관측 좌표로 옮겨 연속성 비용에 반영한다. 유효한 경로가 2점 이상일 때 `CURRENT`를 발행한다.

스캔은 기본 최대 20Hz로 수용하며, 계산 중 들어온 입력은 최신 대기 스캔 하나만 유지한다. YAML은 시작할 때 해석·검증하고 계산 루프에서는 변환된 설정값을 사용한다.

## 설정

알고리즘 설정은 [`packages/rubber_cone_cpp/config/good_rubber.yaml`](packages/rubber_cone_cpp/config/good_rubber.yaml)에 있다. 이전 `packages/rubber_cone/config/`의 설정은 이 경로로 이동했다.

| 항목 | 기본값 | 의미 |
|---|---|---|
| `detector.min_range` / `max_range` | 0.16 / 5.0m | 검출 거리 |
| `detector.roi_x` / `roi_y` | [−2.5, 5.0] / [−3.5, 3.5]m | 스캔 좌표 기준 ROI |
| `detector.min_points` / `max_points` | 3 / 90 | 기본 후보 점 수 |
| `detector.arc_gate.min_cones` | 2 | 경로 생성에 필요한 원호 통과 콘 수 |
| `detector.arc_gate.min_points` | 5 | 원호 피팅 최소 점 수 |
| `detector.arc_gate.max_rmse_m` | 0.008m | 원 피팅 잔차 상한 |
| `urinay.boundary_constraints.max_gap_m` | 1.0m | 경계 연결 간격 상한 |
| `urinay.boundary_constraints.overlap_group_distance_m` | 0.5m | 긴 경계 연결에 적용하는 중첩 그룹 기준 |
| `urinay.trajectory.beam_width` | 24 | 경로 탐색 빔 폭 |
| `control_bridge.scan_timeout_s` | 0.3s | 스캔 기반 출력 유효시간 |
| `control_bridge.wall_timeout_s` | 0.5s | 벽시계 기준 출력 진행 감시 |

주요 노드 파라미터:

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `scan_topic` | `/scan` | 입력 스캔 토픽 |
| `scan_frame` | 빈 문자열 | 첫 스캔의 프레임 사용. 지정하면 일치 여부 검사 |
| `fixed_frame` / `body_frame` | `odom` / `base_link` | 이력 관리·차량 기준 프레임 |
| `heading_rad` | 0.0 | 스캔 좌표 +X 기준 탐색 진행 방향 |
| `max_processing_hz` | 20.0 | 스캔 수용 주파수 상한 |
| `base_speed_mps` | 0.3 | 외부 제어기용 속도 기준, 0–0.7m/s |
| `publish_mux_outputs` | `true` | `/planning/cone_*` 출력 활성화 |
| `algorithm_config` | 설치된 `good_rubber.yaml` | 알고리즘 설정 파일 |

별도 설정 파일을 지정하려면:

```bash
ros2 run rubber_cone_cpp cone_node --ros-args \
  -p algorithm_config:="$PWD/packages/rubber_cone_cpp/config/good_rubber.yaml" \
  -p base_speed_mps:=0.3
```

설정 변경은 노드를 재시작해야 반영된다. 소스 YAML을 수정하고 기본 설치 경로로 실행할 경우 다시 빌드한다. LiDAR 장착 yaw는 `heading_rad`에 자동 반영되지 않는다.

## 검증 및 제약

`./scripts/test_cpp.sh`는 원호 형상 판정, 2개 게이트의 차단·재허용, 시작 설정 캐시, 추종기와 입력 유효성 검사를 실행한다. 이번 동기화에서 Release 빌드 3개 패키지, C++ 단위 시험 34개, 합성 스캔을 사용한 ROS 입출력 검사 5개를 통과했다. 빌드·시험 결과는 [`docs/validation/upstream_sync.json`](docs/validation/upstream_sync.json)에 기록한다.

ROS 통합 검사는 빌드 후 별도 DDS 도메인에서 실행한다. 경로·속도 출력, 콘 부족 시 차단, 재허용, 코스 초기화, 입력 만료를 확인한다.

```bash
source /opt/ros/humble/setup.bash
source install_cpp/setup.bash
ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1 python3 scripts/test_planner_ros.py
```

기존 `docs/validation/`의 나머지 보고서는 이전 버전의 검증 기록이다. 당시 bag 재생 수치나 처리 시간을 현재 2개 게이트 버전의 성능 수치로 사용하지 않는다.

- 원호 게이트에는 히스테리시스가 없다. 통과 개수가 1개와 2개 사이로 바뀌면 스캔마다 허용·차단이 반복될 수 있다.
- 기하 조건에 기반한 검출이므로 벽 조각이나 기둥이 후보에 포함될 수 있다. 색상·높이·학습 기반 분류는 사용하지 않는다.
- 스캔 내부의 빔별 취득 시각을 보정하는 deskew는 구현하지 않는다.
- YAML의 `detector.max_cones`는 Python 참조 구현용이며 C++ 검출 개수 상한으로 적용되지 않는다.
- 단위 시험과 ROS 입출력 검증은 실차 폐루프 주행 성공률을 보장하지 않는다.

## 저장소 구성

```text
packages/
  rubber_cone_cpp/           # 검출, 원호 게이트, 경로 생성, ROS 노드, 설정
  rubber_control_msgs/       # ConeTrajectory 메시지
  rubber_control/            # 독립 실행용 PD / Pure Pursuit 추종기
  cone_planner_comparison/   # 경계 제약 및 경로 비용
vendor/urinay/               # 패치가 적용된 삼각분할·탐색 코드
scripts/                     # Release 빌드, 테스트, 실행
patches/                     # Urinay 이식 패치
SOURCE.json                  # 원본 커밋, 파일 경로, SHA-256
```

경로 생성기와 메시지는 원본 `main`에서 가져오고, 독립 실행용 추종기는 기존 버전을 유지한다. 원본 파일별 커밋과 독립 저장소에 맞춘 CMake 경로 변경은 [`SOURCE.json`](SOURCE.json)에 기록했다.

## 라이선스

[GPL-3.0](LICENSE). Urinay는 [`origovi/urinay`](https://github.com/origovi/urinay)의 `a8fe5c0` 기반이며, 이식 패치와 원본 라이선스를 포함한다. 추종기 의존 코드의 고지는 [`COPYING.autorace`](packages/rubber_control/vendor/junho/COPYING.autorace)와 [`COPYING.pure_pursuit`](packages/rubber_control/vendor/junho/COPYING.pure_pursuit)를 따른다.
