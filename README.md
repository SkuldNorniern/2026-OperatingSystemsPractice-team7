# 2026-OperatingSystemsPractice-team7

TurtleBot 4 mapping and ArUco exploration project.

## Native Gazebo simulation (macOS, ROS 2 없이 실행)

`mapping_algo_sj`에는 직사각형 방 순회 알고리즘을 확인할 Gazebo 전용 실행기가 있습니다.
서버, GUI, 알고리즘을 별도 프로세스로 시작합니다.
마커 인식은 `rust_base`에서 가져온 `crates/tb4_aruco`를 사용합니다.
Rust 1.89 이상과 Homebrew Gazebo Harmonic이 필요합니다.

```sh
cd sim/gazebo
./setup_native.sh
./run_native.sh  # V1: 네 모서리 순회 + 5 m 회전
```

설치 조건, 알고리즘, 실행 결과와 한계는 [시뮬레이션 안내](sim/gazebo/native_sim/README.md)를 참고하세요.
이 시뮬레이션은 정확한 Gazebo 위치를 사용하는 운동학 모델이며, 실물용 ROS 2 노드나 SLAM 성능을 검증한 결과는 아닙니다.

## ROS 2 workspaces

- [Host workspace](host_ws/ros2_ws/README.md)
- [Robot workspace](rpi4_ws/ros2_ws/README.md)

## 실제 TurtleBot4 실행

Ubuntu ROS 2 Jazzy 호스트에서 `host_ws/scripts/run_rust_base_v1.sh`를 사용하면 기존 `rust_base` 데모의 SLAM·Nav2·기록 구성을 사용해 V1을 실행합니다. 별도로 빌드한 `rust_base` 작업공간이 필요합니다. [실물 실행 안내](host_ws/robot_runtime/README.md)

ROS 2가 설치된 Ubuntu/로봇에서 `host_ws/scripts/run_robot.sh`로 라이다·카메라·SLAM 입력을 받아 V1를 실행할 수 있도록 어댑터를 추가했습니다. 먼저 `--check`로 입력을 확인하고 실제 주행 시 `--execute`를 지정합니다. Linux 호스트 빌드와 실행 명령은 [실물 실행 안내](host_ws/robot_runtime/README.md)에 있습니다. 실제 하드웨어 주행은 아직 미검증입니다.

## 빠른 ArUco 탐색 (fast_search)

시작 위치를 모르는 상태에서 방 도면과 라이다를 맞춰 위치를 찾고, 카메라 커버리지 경유점을 돌며 마커 3개를 찾습니다. `rust_base` 브랜치는 수정하지 않고 별도 작업 트리에 덧씌워 빌드합니다: `bash host_ws/scripts/run_fast_search.sh`. [안내](host_ws/fast_search/README.md)
