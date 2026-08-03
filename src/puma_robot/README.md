# PUMA 3-DOF Robot

ROS 2 Humble 기반의 3자유도 PUMA 로봇 시각화 및 웹 제어 패키지입니다. 하나의 런치 파일로 RViz2, 로봇 상태 퍼블리셔, 관절 컨트롤러, 웹 서버를 함께 실행합니다.

## 의존성 설치

ROS 2 워크스페이스 루트에서 실행합니다.

```bash
sudo apt update
rosdep install --from-paths src --ignore-src -r -y
```

## 빌드 및 실행

```bash
colcon build --packages-select puma_robot --symlink-install
source install/setup.bash
ros2 launch puma_robot display.launch.py
```

실행 후 브라우저에서 <http://localhost:8005>에 접속합니다. RViz2, 로봇 상태 퍼블리셔, 컨트롤러와 웹 서버가 함께 실행되므로 별도 런치 옵션이나 웹 서버 실행은 필요하지 않습니다.

## 웹 제어

- **수동 이동**: 세 슬라이더의 목표 관절값을 적용합니다.
- **랜덤 1회**: 관절 제한 범위 안에서 랜덤 명령을 한 번 생성합니다.
- **모션 시작/정지**: 1.4초 간격의 랜덤 모션을 시작하거나 중지합니다.
- **현재 조인트 값**: `/joint_states`의 값을 실시간으로 표시합니다.

각 관절의 단위는 rad이며 명령 범위는 `-π/2`부터 `π/2`까지입니다. 관절 순서는 `joint1`, `joint2`, `joint3`입니다.

## ROS 및 웹 인터페이스

| 구분 | 이름 | 메시지 형식 |
| --- | --- | --- |
| 관절 명령 | `/joint_commands` | `std_msgs/msg/Float64MultiArray` |
| 관절 상태 | `/joint_states` | `sensor_msgs/msg/JointState` |
| 웹 UI | `http://localhost:8005/` | HTTP |
| 상태 확인 | `http://localhost:8005/api/health` | HTTP/JSON |
| 명령 소켓 | `/ws` | WebSocket |
| 상태 소켓 | `/ws_log` | WebSocket |

## 테스트

```bash
colcon test --packages-select puma_robot
colcon test-result --verbose
```

## 라이선스

Apache-2.0
