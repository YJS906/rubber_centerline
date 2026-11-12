# feat/flag_c++_rubber

LIMO Pro용 ROS 2 C++ 라바콘 검출·중앙 경로 생성·PD 제어 실행 묶음입니다.
협업 저장소 `DCAM1/autorace_2026`의 `jinseung` 커밋
[`51391fa`](https://github.com/DCAM1/autorace_2026/commit/51391faef70a69169f3cd947231c70c0681311aa)을 독립 빌드할 수 있도록 정리했습니다.

## 경로 생성 조건

매 스캔에서 기존 검출 후보 중 **점군 5개 이상 + 원호 검사 통과 콘이 3개 이상**이면 경로 생성을 허용합니다.
실제 중앙 경로는 **기존 C++ 검출 후보 전체**와 기존 경로 생성 방식으로 계산합니다.

| 원호 검사 통과 콘 | 동작 |
|---|---|
| 3개 이상 | 기존 C++ 방식의 중앙 경로 생성 허용 |
| 3개 미만 | 즉시 빈 경로 출력, 이전 경로·좌우 이력 초기화 |

별도의 진입·해제 타이머나 활성화 상태 유지는 없습니다.
`arc_gate_insufficient_cones`는 제어기의 이전 명령 유지 대상에서 제외됩니다.
기존 스캔 만료·TF 감시와 일반적인 경로 상실 시의 명령 유지 정책은 유지합니다.
설정은 [good_rubber.yaml](packages/rubber_cone/config/good_rubber.yaml)의 `detector.arc_gate`에서 확인할 수 있습니다.

## 빌드

Ubuntu 22.04 / ROS 2 Humble 기준입니다. 필요한 Urinay C++ 소스는 저장소에 포함되어 있으며 빌드 중 다운로드하지 않습니다.

```bash
sudo apt install build-essential cmake python3-colcon-common-extensions \
  libeigen3-dev libyaml-cpp-dev ros-humble-ament-cmake-gtest \
  ros-humble-rclcpp ros-humble-rcl-interfaces ros-humble-ament-index-cpp \
  ros-humble-tf2-ros ros-humble-sensor-msgs ros-humble-nav-msgs \
  ros-humble-geometry-msgs ros-humble-std-msgs ros-humble-ackermann-msgs \
  ros-humble-visualization-msgs ros-humble-diagnostic-msgs ros-humble-ros2launch
./scripts/build_cpp.sh
./scripts/test_cpp.sh
```

빌드 유형은 테스트를 포함하여 **Release**로 고정합니다.
`build_cpp/`, `install_cpp/`, `log_cpp/`는 로컬 생성 파일입니다.

## 실행

차량 명령을 보내지 않는 기본 실행:

```bash
./scripts/run_cpp_rubber.sh drive:=false speed_mps:=0.5
```

실차 명령 실행:

```bash
./scripts/run_cpp_rubber.sh drive:=true speed_mps:=0.5
```

`run_light_cpp_rubber.sh`도 같은 실행의 별칭으로 제공합니다.
`drive:=false`는 `/rubber_control/test/ack_cmd`, `drive:=true`는 `/limo/ack_cmd`를 사용합니다.
launch의 기본 속도는 기존 0.7m/s이며, 위 예시는 0.5m/s로 지정합니다.
기본 프레임은 `odom`, `base_link`이고 입력 스캔은 `/scan`입니다.
`scan_topic`, `scan_frame`, `fixed_frame`, `body_frame`, `algorithm_config`, `control_config`를 launch 인자로 지정할 수 있습니다.

검출·원호 판정·경로 생성·제어 계산은 C++입니다. `.launch.py`는 ROS 노드 실행 설정에만 사용합니다.
기본 실행은 RViz를 시작하지 않으며 시각화 마커를 발행하지 않습니다.
제어기의 선택적 마커 코드 컴파일에는 `visualization_msgs`가 필요합니다.

## bag 재생

```bash
# 터미널 1
./scripts/run_cpp_rubber.sh drive:=false use_sim_time:=true speed_mps:=0.5
# 터미널 2
ros2 bag play /path/to/bag --clock --topics /scan /tf /tf_static
```

`use_sim_time:=true`와 `drive:=true` 조합은 실행 설정에서 거부합니다.

## 검증 및 출처

이 독립 저장소 구성에서도 새 Release 빌드, C++ gtest 29개, 두 bag 795스캔의 원본 결과 일치와 기본 ROS 실행을 확인했습니다.
기본 실행에서 차량 명령 토픽과 시각화 토픽이 생성되지 않는 것도 확인했습니다.
[독립 구성 검증](docs/validation/standalone_export.json).

원본 커밋은 C++ gtest 29개, 제어기 ROS 검사 34항목, bag 10개 4,209개 유효 스캔을 검증했습니다.
실제 ROS 출력은 대상 bag 403스캔에서 오프라인 결과와 일치했습니다.
`rubber_20261108_222805`는 기존 322프레임, 게이트 적용 300프레임에서 경로가 생성됐습니다.
게이트가 닫힐 때 이력을 초기화하므로 재허가된 일부 경로는 중단 없이 실행한 기존 버전과 다를 수 있습니다.
실차 폐루프 주행 검증은 수행하지 않았습니다.

- [원본 검증 보고서](docs/validation/original_gate_report.json)
- [소스 커밋·파일 해시·Urinay 출처](SOURCE.json)
- [GPL 라이선스](LICENSE)

Urinay는 기록된 고정 커밋에 로컬 C++ 이식 패치를 적용한 소스입니다. 적용 패치는 `patches/`에 보관했습니다.
제어기 코드의 라이선스·저작권 고지는 `packages/rubber_control/vendor/junho/`에 보존했습니다.
