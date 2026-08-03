# PUMA 3-DOF Robot

ROS 2 Humble 기반의 3자유도 PUMA 로봇 시각화 및 웹 제어 프로젝트입니다. 하나의 런치 파일로 RViz2, 로봇 상태 퍼블리셔, 관절 컨트롤러, 웹 서버를 함께 실행합니다.

## 요구 사항

- Ubuntu 22.04
- ROS 2 Humble
- `colcon`, `rosdep`

ROS 패키지와 웹 서버 의존성은 `package.xml`에 선언되어 있습니다. 워크스페이스 루트에서 다음 명령으로 설치합니다.

```bash
sudo apt update
rosdep install --from-paths src --ignore-src -r -y
```

## 빌드 및 실행

```bash
cd ~/Desktop/3DOF-Puma_Robot
colcon build --packages-select puma_robot --symlink-install
source install/setup.bash
ros2 launch puma_robot display.launch.py
```

실행하면 다음 구성 요소가 함께 시작됩니다.

- RViz2
- `robot_state_publisher`
- `puma_controller`
- `ros2_web_bridge`
- `world` → `base_link` 정적 TF

브라우저에서 <http://localhost:8005>에 접속합니다. 별도의 웹 서버 실행이나 HTML 파일 직접 열기는 필요하지 않습니다.

새 터미널에서 ROS 2 명령을 실행할 때는 먼저 환경을 불러옵니다.

```bash
cd ~/Desktop/3DOF-Puma_Robot
source install/setup.bash
```

## 웹 제어

- **수동 이동**: 세 슬라이더의 목표 관절값을 로봇에 적용합니다.
- **랜덤 1회**: 관절 제한 범위 안에서 랜덤 명령을 한 번 생성합니다.
- **모션 시작/정지**: 1.4초 간격의 랜덤 모션을 시작하거나 중지합니다.
- **현재 조인트 값**: `/joint_states`의 값을 실시간으로 표시합니다.

각 관절의 단위는 rad이며 명령 범위는 `-π/2`부터 `π/2`까지입니다. 범위를 벗어난 명령은 제한값으로 보정되고, 값의 개수나 형식이 잘못된 명령은 거부됩니다.

## ROS 인터페이스

| 구분 | 이름 | 메시지 형식 |
| --- | --- | --- |
| 관절 명령 | `/joint_commands` | `std_msgs/msg/Float64MultiArray` |
| 관절 상태 | `/joint_states` | `sensor_msgs/msg/JointState` |
| 웹 UI | `http://localhost:8005/` | HTTP |
| 상태 확인 | `http://localhost:8005/api/health` | HTTP/JSON |
| 명령 소켓 | `/ws` | WebSocket |
| 상태 소켓 | `/ws_log` | WebSocket |

관절 순서는 `joint1`, `joint2`, `joint3`입니다.

## 테스트

```bash
colcon test --packages-select puma_robot
colcon test-result --verbose
```

## 라이선스

Apache-2.0
