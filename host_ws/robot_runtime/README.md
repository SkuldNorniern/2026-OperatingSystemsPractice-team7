# 실제 TurtleBot4 실행 (V1)

## 기존 rust_base 데모에서 V1 실행

`host_ws/scripts/run_rust_base_v1.sh`는 `rust_base`의 `run_demo.sh`를 실행합니다. V1은 SLAM, Nav2, 충돌 감시와 rosbag을 사용하고 `/navigate_to_pose`와 `/spin`으로 이동·회전합니다. 전진 상한은 0.30 m/s입니다. 주행기는 곡선과 장애물 근처에서 감속합니다. 마커에 정면 접근하는 동안 전진 상한은 60%로 제한됩니다. `velocity_guard`가 후진 명령을 0으로 제한합니다.

실행기는 찾은 작업공간에 `team7_viz`가 빌드되어 있으면 해당 지도 뷰어를 읽기 전용으로 엽니다. 뷰어는 지도, 라이다와 RGB 영상을 표시하며, `/team7/v1/targets`를 읽어 V1이 처음 관측한 ID를 **Candidates**에, 위치를 확인한 ID를 **Confirmed**에 표시합니다. V1 뷰어 설정은 실행 폴더에 저장됩니다. `team7_viz`가 없거나 실행에 실패하면 RViz가 열립니다. 필요하면 `rust_base`의 `host_ws/README.md`에서 `team7_viz` 빌드 방법을 확인하세요.

기본 위쪽 보기의 중심은 `base_link`를 따라가며, 지도는 `map` 좌표계를 사용합니다. RViz의 **V1 ArUco Targets**에서 정면 확인을 기다리는 후보는 주황색, 정면 확인을 마친 마커는 파란색으로 표시됩니다. RViz를 따로 열면 Fixed Frame을 `map`으로 두고 **MarkerArray**를 추가한 뒤 `/team7/v1/targets`와 **Transient Local**을 선택하세요.

### 기본 탐색 알고리즘

두 실물 실행기는 방의 크기를 입력받지 않고 `/map`의 관측된 빈 공간을 탐색합니다. 이전 벽 순회 방식은 `--execute --marker-size 0.10 --marker-ids 8 19 29 --strategy perimeter`로 실행할 수 있습니다.

1. `INIT_SPIN`에서 제자리 회전을 시작합니다. 방위각의 변화를 누적해 실제로 한 바퀴를 돈 위치를 기록합니다.
2. `GOTO_FARTHEST_FREE`에서 현재 연결된 빈 공간의 각 후보와 기존 스캔 지점들 사이의 최소 거리를 계산하고, 그 값이 가장 큰 후보를 선택합니다. 같은 거리의 후보는 주행과 회전에 드는 예상 시간이 짧은 쪽을 먼저 선택합니다. 이동 실패나 진행 정체가 발생하면 목표 주변 0.5 m를 제외합니다.
3. `LOCAL_SPIN_SCAN`에서 도착한 지점을 한 바퀴 스캔하고 다음 이동 목표를 선택합니다.

이동과 회전 중 동일 ID가 연속 3프레임에서 위치까지 일치하면 현재 목표를 취소하고 해당 마커 정면을 우선 방문합니다. 정면에서 연속 3프레임 재검출하면 마커를 확정합니다. 세 번째 고유 ID를 확정하는 카메라 콜백에서 이동·회전을 취소하고 `mission_finished`에 각 ID와 맵 좌표를 출력합니다. 확인한 지점이 최근 스캔 위치에 가까우면 중복 회전을 생략합니다.

새 탐색 방식의 회전 상한은 0.42 rad/s로 한 바퀴에 이론상 약 15초입니다. 가감속과 Rust 주행기의 구간별 방향 전환 시간이 더해집니다. Nav2 실행에서는 local/global costmap의 `inflation_radius`를 0.30 m로 설정하며, 점유 지도에서 0.23 m 이상의 여유가 있는 지점을 스캔 목표로 고릅니다.

출발 대기 중에는 `waiting_for_startup`에 필요한 입력이 표시됩니다.

범퍼가 물체에 닿으면 현재 주행을 취소하고 접촉 위치를 이번 실행의 주행 지도에 장애물로 표시합니다. Nav2와 Rust MPPI는 이 표시를 경로 계획에 반영합니다. `mission.log`의 `bumper_obstacle`에 접촉 방향과 위치가 기록됩니다. rosbag에는 SLAM 지도와 범퍼 표시가 반영된 주행 지도가 들어갑니다.

ROS 2 Jazzy와 `rust_base` 빌드 의존성이 설치된 Ubuntu 호스트의 `mapping_algo_sj` 저장소 루트에서 실행합니다.

```bash
bash host_ws/scripts/run_rust_base_v1.sh
```

실물 주행에서는 `rust_base`의 `run_demo.sh`가 시작 전 센서 시간을 점검하고 OAK-D의 RGB JPEG 품질을 기본값 80으로 설정합니다. ArUco 검출 노드도 `rust_base`와 같은 `aruco_detector`를 사용합니다. V1은 설정된 대상 ID와 깊이 정보를 사용해 마커 위치를 확인합니다.

rosbag은 `rust_base`와 같은 절차로 로봇 준비 전에 MCAP 녹화를 시작합니다. 녹화 시작이 실패하면 `recorder.log`에 오류가 남고 V1은 준비를 계속합니다. 녹화 없이 기본 마커 설정으로 주행하려면 `bash host_ws/scripts/run_rust_base_v1.sh --no-record`를 실행하세요.

주행 로그는 실행 시각별 폴더에 저장합니다. 녹화가 완료되면 같은 실행 폴더에 `<실행 폴더 이름>-rosbag.zip` 하나를 저장합니다. ZIP에는 닫힌 MCAP 녹화 파일과 `metadata.yaml`, 그리고 생성된 미션·스택·녹화 로그와 녹화 요약이 들어갑니다. 원본 녹화는 실행 폴더에서 그대로 재생할 수 있습니다.

V1 실물 실행의 ROS 도메인 기본값은 `7`입니다. TurtleBot 4의 Pi에서 `turtlebot4-setup`을 열고 **ROS Setup → Bash Setup**에서 `ROS_DOMAIN_ID`를 `7`로 설정한 뒤 **Apply Settings**를 선택합니다. 이 설정은 Pi의 로봇 서비스와 Create 3에 적용됩니다. `rust_base`를 별도로 실행해서 비교할 때는 `TB4_DOMAIN=7 bash host_ws/scripts/run_demo.sh`로 같은 도메인을 사용합니다. [TurtleBot 4 도메인 설정 안내](https://turtlebot.github.io/turtlebot4-user-manual/tutorials/multiple_robots.html#ros_domain_id)

노트북에서는 `TB4_DOMAIN`으로 로봇 도메인을 지정합니다. 아래 명령은 주행 없이 연결을 확인합니다.

```bash
bash host_ws/scripts/run_rust_base_v1.sh --check
```

연결이 확인되면 `bash host_ws/scripts/run_rust_base_v1.sh`로 주행을 시작합니다. 스택, V1 미션, 지도 뷰어에 적용된 도메인과 DDS는 시작 로그의 `V1 ROS environment`에 표시됩니다. `Conflicting /cmd_vel publishers`가 나오면 로그에 표시된 발행 노드 이름을 확인하세요.

### Rust 주행기와 SLAM으로 비교

Ubuntu의 저장소 루트에서 같은 코스와 마커로 아래 명령을 한 번에 하나씩 실행하세요.

| 실행 명령 | 탐색 순서 | 주행과 매핑 |
| --- | --- | --- |
| `bash host_ws/scripts/run_rust_base_v1.sh` | V1 | Nav2와 SLAM Toolbox |
| `bash host_ws/scripts/run_v1_on_rust_base.sh` | V1 | rust_base의 Lazy Theta*, MPPI 및 Rust SLAM |

두 실행 모두 같은 3상태 탐색과 마커 정면 확인을 사용합니다. 두 실행에서 전진과 회전 속도 상한, 센서 점검, 녹화 절차를 맞췄으며 각 주행기는 자기 구성의 충돌 감시를 거칩니다. Rust 구성에서 V1의 일반 이동 목표는 위치에 도달하면 끝납니다. 제자리 회전은 현재 좌표의 방향 목표로 요청하며, 360도 스캔은 여러 방향 목표로 나눕니다. 회전할 좌표가 장애물로 막히면 주행기는 목표를 거부합니다. Rust 실행에는 `--check`도 사용할 수 있습니다. 로그와 rosbag은 `*-rust-base-v1-native` 실행 이름으로 저장됩니다.

### 사용하지 않는 조이스틱 발행자 끄기

`/teleop_twist_joy_node`와 `/velocity_guard`가 함께 `/cmd_vel`을 발행하면 V1은 출발을 대기합니다. 조이스틱을 사용하지 않는 로봇에서는 Ubuntu 노트북의 저장소 루트에서 아래 명령으로 기본 bringup의 조이스틱 발행자를 끕니다. 로봇을 세워둔 상태에서 실행하세요.

```bash
bash host_ws/scripts/run_rust_base_v1.sh --disable-joystick
```

이 옵션은 Pi의 기본 launch 파일을 백업하고 조이스틱 속도 노드를 뺀 뒤 `turtlebot4.service`를 재시작합니다. 이어서 `--check`로 준비 상태를 확인합니다. Pi의 접속 기본값은 `ubuntu@192.168.185.3`이며 `TB4_USER`와 `TB4_HOST`로 바꿀 수 있습니다. 조이스틱을 다시 사용하려면 Pi에서 `sudo python3 ~/configure_v1_joystick.py restore`를 실행하고 `turtlebot4.service`를 재시작합니다.

실행기는 `rust_base` 커밋 `f23a879`를 사용합니다. 같은 커밋의 체크아웃을 찾으면 재사용합니다. 경로를 직접 알려주려면 `TEAM7_RUST_BASE`를 설정하세요. 같은 커밋의 체크아웃이 없으면 옆에 `<저장소 이름>-rust_base-f23a879` 작업 트리를 만듭니다. 그 작업공간의 첫 실행에서 `colcon`으로 `team7_nodes`와 `team7_bringup`을 빌드합니다. V1 Rust 라이브러리도 처음 필요할 때 빌드합니다. 빌드 도구와 ROS 패키지는 `rust_base` 브랜치의 `host_ws/README.md`에 나온 Ubuntu 준비 절차에 따라 설치합니다. V1에는 아래에 정리된 Python 패키지도 필요합니다.

인자 없이 실행하면 마커 한 변 0.10 m와 `5X5_50`의 ID 8·19·29를 사용합니다. 인쇄한 마커가 ArUco Original이면 `--dictionary ARUCO_ORIGINAL`을 사용하고 실제 크기와 ID를 전달하세요. 실물 시작 절차는 `rust_base`와 같아서 로봇이 도킹 상태면 언도킹을 요청한 뒤 오도메트리를 초기화합니다. 이미 준비한 위치와 오도메트리 상태로 주행하려면 `--execute` 및 마커 설정과 함께 `--no-prepare`를 지정하세요. 이후 V1은 센서·지도·TF·Nav2와 `velocity_guard`를 확인합니다. V1 준비 제한은 기본 75초입니다. `--check`는 연결과 입력만 점검합니다. 지도 뷰어를 끄려면 주행 명령에 `--no-rviz`를 추가하세요.

### 벽 순회 모드 `--strategy perimeter`

Nav2는 직선 벽을 따라갈 때 중간 목표까지 0.75 m 이내로 접근하면 다음 구간을 확인합니다. 진행 방향이 이어지고 지도에서 직선 통로가 비어 있으면 주행 중에 목표를 연장하고 `wall_navigation_goal_extended`를 기록합니다. 늦게 발견한 안쪽 코너에서는 다음 벽을 따라 앞쪽에 목표를 잡습니다. 연결면이 끊겨도 기존 벽 끝 근처에서 옆으로 최대 1.6 m 어긋난 평행 벽면을 관측하면 전환 목표를 만듭니다. 깊은 오목부에서는 입구 모서리를 먼저 지나고, 돌출부에서는 방 안쪽으로 간격을 확보한 뒤 새 벽을 따라갑니다. 재관측 후에도 다음 면을 찾지 못하고 전방 탐색도 어려우면 관측된 빈 공간에서 옆 시점을 확보합니다.

`waiting_for_wall_path`는 로봇 좌표, 지도 범위와 로봇 위치의 지도 상태를 함께 기록합니다.

V1은 라이다에서 확인한 벽을 약 0.8 m 거리에서 따라갑니다. 연결된 벽면을 기준으로 양쪽 방향의 코너를 돌고, 돌출부 뒤에 오목부의 안쪽 벽이 보이면 입구에서 측면을 확인하고 안쪽 벽에 도달하면 제자리에서 360도 회전해 진입 방향 뒤에 가려졌던 면의 마커도 탐색한 뒤 벽 추종을 재개합니다. 이 회전은 다음 5 m 스캔의 거리 기준을 초기화합니다. 벽을 따라가다가 3초간 다음 목표가 없으면 제자리에서 90도 회전해 다시 관측합니다. 회전이 성공하고 마지막 벽 끝 근처에 빈 통로가 확인되면 벽 방향으로 최대 0.45 m씩 전진해 다음 면을 찾습니다. 벽을 따라 5 m 이동할 때마다 한 바퀴 돌아 마커를 찾습니다. 출발 구역을 벗어나 둘레를 한 바퀴 돈 후 원래 벽과 진행 방향을 다시 확인하고 출발 지점에 도달하면 내부 탐색을 시작합니다.

출발 점검에서는 0.6초 이내의 오도메트리를 확인합니다. Nav2 주행 중에는 발행 시각 기준 1.5초까지 허용하며, 그보다 늦어도 최근 0.6초 이내의 지도 기준 로봇 자세 TF가 있으면 현재 목표를 유지합니다. 두 입력이 모두 늦어지면 주행을 일시 중단합니다. 5 m 스캔 회전이 거부되거나 중단되면 2초 간격으로 남은 각도를 최대 두 번 재시도합니다. 모두 실패하면 `scan_skipped`를 기록하고 탐색을 재개합니다.

유리벽 앞의 의자 다리는 이미 확인한 벽과 같은 선상에서 이어지거나, 두 줄의 끝이 직각에 가깝게 만나 모서리를 이룰 때 외곽 주행에 사용합니다. 시작할 때 다리 줄만 보이면 연속된 벽면이 관측될 때까지 대기합니다. 방 안의 독립된 테이블 다리 줄은 주행 장애물로 취급합니다. 같은 선상의 벽 사이에서 안쪽 벽면이나 연결 모서리가 관측되지 않는 단절 구간은 약 5 m까지 이어서 추종할 수 있습니다. 이런 구간에서는 목표까지 이어지는 직선이 지도에서 빈 공간으로 관측된 만큼만 전진 목표를 설정합니다.

한 바퀴를 마치면 `rust_base`의 탐색기가 방 안의 미탐색 경계와 카메라 시점을 찾아갑니다. Nav2가 중단한 목표 주변은 이후 경계 탐색에서 제외되며, 가까운 곳에서 중단이 반복되면 제외 반경이 1 m에서 최대 3 m까지 늘어납니다. 카메라 시점은 영상 너비에 맞춰 조정된 관측 거리로 계산합니다. 목표에 더 가까워지지 않는 주행은 취소하고 다음 후보를 찾습니다. 탐색 중 발견한 마커는 V1이 지도에 저장합니다. 둘레 주행이나 내부 탐색 중 서로 다른 마커 세 개가 확인되면 진행 중인 목표를 취소하고, 현재 위치에서 가장 가까운 미방문 마커부터 정면으로 접근해 마커를 바라봅니다.

### 카메라와 주행 기록

실행기는 RGB에 정렬된 `sensor_msgs/msg/Image` 깊이 영상을 자동으로 찾습니다. 필요하면 `TEAM7_DEPTH_TOPIC`과 `TEAM7_DEPTH_CAMERA_INFO_TOPIC`으로 토픽을 지정할 수 있습니다. 같은 광학 프레임에서 촬영 시각이 가까운 유효 깊이값으로 ArUco 거리와 지도 좌표를 보정합니다. 깊이 영상이 없거나 거리값이 맞지 않으면 RGB로 계속 추정합니다. 벽 순회 모드에서는 각 마커에 처음 깊이 보정이 적용되면 `mission.log`에 `marker_depth_used`가 기록됩니다.

`Ctrl+C`를 누르면 진행 중인 주행을 취소하고, 이번 실행이 시작한 탐색기, ROS 노드, 지도 뷰어와 rosbag을 정리합니다. 정상 종료에 응답하지 않는 하위 프로세스는 유예 시간 뒤 종료합니다. 실행 결과는 `~/team7_robot_runs/*-rust-base-v1/`에 저장됩니다. 실행이 중단되면 `mission.log`에서 연결·주행 상태를 확인하고, ROS 스택 초기 오류는 `stack.log`에서 확인하세요. 자체 뷰어 로그는 `team7_viz.log`에 저장됩니다. `rust_base/`에는 rosbag과 데모 로그, `mission/`에는 V1 지도·마커·이벤트가 들어 있습니다. ROS 2 Jazzy와 실물 로봇을 통한 실행 검증은 아직 하지 않았습니다.

## 독립 실행

`host_ws/scripts/run_robot.sh`는 실제 로봇의 ROS 2 입력으로 기존 V1 미션을 실행합니다. Gazebo를 실행하지 않으며 Gazebo Python 모듈도 필요하지 않습니다. 실행 장소는 **로봇의 ROS 토픽에 연결된 Ubuntu 24.04 / ROS 2 Jazzy 호스트**, 또는 같은 패키지가 설치된 로봇의 Pi입니다. ROS 2가 없는 Mac에서는 이 실물 실행기를 직접 실행할 수 없습니다. Mac 시뮬레이터는 기존 명령을 그대로 사용하세요.

이미 ROS 2 Jazzy 스택이 실행 중이면 단일 Python 노드를 아래처럼 시작할 수 있습니다. 이 경우 실행 중인 Nav2와 속도 제한 노드에 위의 회전 속도와 costmap 설정을 적용합니다.

```bash
python3 host_ws/robot_runtime/farthest_explorer.py --execute --marker-size 0.10 --marker-ids 8 19 29
```

## 준비와 빌드 (Ubuntu에서 최초 한 번)

로봇은 기본 TurtleBot4 bringup으로 라이다·카메라·odom·TF를 제공해야 합니다. 호스트의 ROS_DOMAIN_ID와 RMW 설정은 로봇과 맞추고, 이미지 시각의 TF 조회를 위해 시계도 동기화하세요. 관련 기존 자료는 `Reference/tb4_timesync/`에 있습니다. 로봇이 도킹 상태라 센서가 꺼져 있다면 별도로 언도킹해야 합니다. 이 스크립트는 자동 언도킹/odom 초기화/펌웨어 안전 설정 변경을 하지 않습니다.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-numpy python3-opencv python3-yaml ros-jazzy-rclpy ros-jazzy-tf2-ros ros-jazzy-slam-toolbox ros-jazzy-visualization-msgs
# Rust 1.89 이상을 설치한 뒤 저장소 루트에서:
bash host_ws/scripts/build_robot.sh
```

Mac에서 생성한 `.dylib`는 Linux에서 사용할 수 없으므로 **실제로 실행할 Linux 호스트에서 한 번 빌드**해야 합니다. `build_robot.sh`는 ROS 노드 전체를 colcon 빌드하지 않고, 필요한 Rust 인식·탐색 공유 라이브러리 `.so`만 만듭니다.

## 센서 입력 확인 (이동 명령을 발행하지 않음)

```bash
# 이미 SLAM이 실행 중이면:
bash host_ws/scripts/run_robot.sh --check
# SLAM을 함께 시작해야 하면:
bash host_ws/scripts/run_robot.sh --with-slam --check
```

`ready: true`는 /scan, /odom, 카메라 영상·보정값, /map, map↔base와 카메라 optical TF가 유효한 시각에 들어왔다는 의미입니다. 실제 주행 성공을 의미하지 않습니다. 기본 동작도 `--check`이며 속도 publisher를 만들지 않습니다. SLAM을 함께 시작할 때는 다른 SLAM/로컬라이제이션 노드를 동시에 실행하지 마세요. 기본 SLAM 설정은 `slam.yaml`이고, 비표준 scan/프레임을 쓴다면 그 파일도 맞춰야 합니다.

## 실제 알고리즘 실행

아래 `0.10`은 **마커 검은 외곽 정사각형의 실제 한 변 길이(m)의 예시**입니다. 출력지 전체/흰 테두리 크기가 아닙니다. 실제 마커 사전과 크기를 맞추세요. ID마다 크기가 다르면 `robot_config.json`의 `marker_sizes`에 `{"8": 0.25, "19": 0.20, "29": 0.28}` 같은 형식으로 실제 값을 적습니다. 설치된 세 ID를 `--marker-ids 8 19 29`처럼 지정해 다른 태그를 배제할 수 있습니다. ID를 지정하지 않고 `marker_sizes`에 세 크기를 설정하면 그 키를 허용 ID로 사용합니다. `--marker-size`만 지정하면 선택한 ArUco 사전의 유효 ID를 받습니다. V1은 영상에서 위치를 찾은 QR 심볼과 겹치는 후보를 제외합니다. 목표 ID가 지정된 경우에만 기존 Rust 검출기의 1비트 보정을 허용합니다.

서로 다른 마커 세 개가 확인되면 순회 중인 목표를 취소하고, 현재 위치에서 가장 가까운 미방문 마커의 정면으로 이동합니다. 도착하면 마커 중심을 바라봅니다. 세 개를 확인하지 못하면 제한 시간 내에서 둘레 탐색을 계속합니다. 기본 사전은 5X5_50이고 `--dictionary DICT_6X6_250` 또는 `DICT_ARUCO_ORIGINAL`로 바꿀 수 있습니다.

```bash
# V1: 실제 방의 내벽 사이 실측 가로/세로를 지정 (아래 치수도 예시)
bash host_ws/scripts/run_robot.sh --with-slam --execute \
  --room-width 19.85 --room-height 11.05 --marker-size 0.10

```

이미 SLAM이 실행 중이면 `--with-slam`을 빼세요. **Ctrl-C**로 정지합니다. `--time-limit 600`은 실제 실행 시간 제한입니다. 결과는 `~/team7_robot_runs/날짜-시간-v1/`에 지도 PGM/YAML, 마커 map 좌표, 이벤트와 상태로 저장됩니다.

## 기본 입력/출력

| 항목 | 기본값 |
|---|---|
| 라이다 | `/scan` (sensor_msgs/LaserScan) |
| 주행거리 입력/상태 확인 | `/odom` (nav_msgs/Odometry) |
| 위치 | TF `map` → `base_link`, 최신 유효 시각 |
| 지도 | `/map` (nav_msgs/OccupancyGrid, SLAM 출력) |
| 영상 | `/oakd/rgb/preview/image_raw/compressed` |
| 보정값 | `/oakd/rgb/preview/camera_info` |
| 카메라 외부 파라미터 | 영상 시각의 `map` → CameraInfo optical frame TF |
| 속도 출력 (Jazzy) | `/cmd_vel` (geometry_msgs/TwistStamped) |

토픽·프레임은 `--scan-topic`, `--image-topic`, `--camera-info-topic`, `--map-frame`, `--base-frame` 등으로 바꿉니다. `--help`로 전체 옵션을 보세요. Humble 등의 unstamped 명령 구성에서는 `--cmd-type unstamped`를 명시하세요. 센서와 명령의 namespace도 옵션으로 실제 이름에 맞춰야 합니다.

카메라는 실제 K/D와 프레임 TF를 사용합니다. 시뮬레이터의 고정 화각이나 카메라 위치를 실물에 대입하지 않습니다. 라이다는 실제 laser→base TF를 적용한 후 미션으로 전달합니다. 지도와 위치는 SLAM에서 받고 Gazebo의 정확한 위치는 쓰지 않습니다. 마커 ID와 모서리 검출은 기존 Rust 코드를 재사용합니다.

## 주행 조건과 현재 한계

- 속도는 최대 전진 0.18 m/s, 회전 0.5 rad/s로 제한하며 후진은 보내지 않습니다.
- 별도 ROS 타이머가 명령/센서/TF 신선도를 검사합니다. 명령이 0.5초 이상 끊기거나 센서가 오래되면 정지 명령을 보냅니다. 전방 0.45 m 이내이면 전진을 막고, 주변 0.22 m 이내이면 회전도 막습니다.
- 다른 `/cmd_vel` publisher가 있으면 명령 출력을 정지합니다. Nav2/teleop과 이 미션을 동시에 제어기로 실행하지 마세요. 하드웨어의 기존 bumper/cliff 동작은 유지됩니다.
- V1은 사각형 방 크기를 알고 있고 SLAM 좌표축과 방 벽이 평행하다는 가정입니다. 초기 로봇 방향을 벽과 맞춰야 합니다.
- 이 실행기는 기존 Python A*와 속도 제어를 실물 입력에 연결한 버전입니다. Nav2/MPPI의 전체 주행 스택을 사용하는 것이 아닙니다. 마커 정면 위치 추정이 흔들리거나 목표가 장애물 확장 영역에 걸리는 기존 한계는 남아 있습니다.
- 개발 Mac에서는 메시지 변환·정지 조건·기존 시뮬레이션 회귀를 검사했습니다. **ROS 2 런타임 연결과 실제 TurtleBot4 주행은 아직 검증하지 않았습니다.** 연결만 확인하려면 `--check`를 사용하세요.
