# puma_robot

[설치·실행 및 웹 조작](../../README.md)

## 모델과 모션

- URDF는 베이스, 어깨·팔꿈치 하우징, 상완·전완, 공구 플랜지의 시각·충돌 형상을 정의합니다.
- 관절 순서는 `joint1`, `joint2`, `joint3`이고 각 관절의 범위는 ±π/2 rad입니다. XYZ 목표는 `base_link` 기준 `tool0` 원점입니다. 관절 제한과 위치 오차 1 µm 이하를 만족하는 해를 미리보기에서 고릅니다.
- 관절각을 5차 보간해 세 관절이 동시에 도착합니다. 이동 시간은 최소 0.8초이고 관절 속도는 최대 1 rad/s입니다. 랜덤 반복은 목표에 도착한 뒤 0.3초 후 재개합니다.

## 인터페이스

| 구분 | 이름 | 형식 |
| --- | --- | --- |
| 관절 목표 | `/joint_commands` | `std_msgs/msg/Float64MultiArray` |
| 관절 상태 | `/joint_states` | `sensor_msgs/msg/JointState` |
| 현재 자세 유지 | `/stop_joint_motion` | `std_srvs/srv/Trigger` |
| 웹 제어 | `http://localhost:8005/` | HTTP |
| 상태 확인 | `/api/health` | HTTP/JSON |
| 명령·상태 소켓 | `/ws`, `/ws_log` | WebSocket |

## 검증

빌드한 워크스페이스 루트에서 실행합니다. 웹 기구학 테스트에는 Node.js 18 이상을 사용합니다.

```bash
colcon test --packages-select puma_robot
colcon test-result --verbose
node --test src/puma_robot/test/test_puma_kinematics.mjs
```

런치 후 `ros2 topic echo /joint_states`로 중간 관절각을, `ros2 run tf2_ros tf2_echo base_link tool0`로 말단 위치를 확인합니다.
