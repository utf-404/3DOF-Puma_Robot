# PUMA 3-DOF Robot

ROS 2 Humble 기반의 3자유도 PUMA 로봇 시각화 및 웹 제어 패키지입니다. 하나의 런치 파일로 RViz, 로봇 상태 퍼블리셔, 컨트롤러와 웹 서버를 함께 실행합니다.

## 빌드 및 실행

```bash
cd ~/ros2_ws
colcon build --packages-select puma_robot
source install/setup.bash
ros2 launch puma_robot display.launch.py
```

실행 후 브라우저에서 <http://localhost:8005>에 접속합니다. 별도 런치 옵션은 필요하지 않습니다.

## 웹 제어

- **수동 이동**: 세 슬라이더의 목표 관절값을 적용합니다.
- **랜덤 1회**: 관절 제한 범위 안에서 한 번의 랜덤 명령을 생성합니다.
- **모션 시작/정지**: 1.4초 간격으로 랜덤 명령을 계속 생성하거나 중지합니다.
- **현재 조인트 값**: ROS `/joint_states`로 확인된 값을 실시간으로 표시합니다.

관절 명령과 상태는 각각 `/joint_commands`와 `/joint_states` 토픽을 사용합니다.

## 테스트

```bash
colcon test --packages-select puma_robot
colcon test-result --verbose
```

## License

Apache-2.0
