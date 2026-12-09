# PUMA 3-DOF Robot

ROS 2 Humble에서 3자유도 PUMA 로봇을 RViz2로 보고 웹에서 제어합니다.

## 실행

Ubuntu 22.04에 ROS 2 Humble, `colcon`, `rosdep`을 설치한 뒤 저장소 루트에서 실행합니다.

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select puma_robot --symlink-install
source install/setup.bash
ros2 launch puma_robot display.launch.py
```

RViz2와 웹 서버가 함께 실행됩니다. 실행한 PC의 브라우저에서 <http://localhost:8005>를 엽니다.

## 웹 제어

- **수동 이동**은 슬라이더의 관절각을 적용합니다. **랜덤 1회**는 임의 자세로 한 번 이동합니다.
- **모션 시작**은 랜덤 목표에 도착할 때마다 다음 자세로 이동합니다. **모션 정지**는 그 순간의 자세를 유지합니다.
- **목표점 제어**에서 3D 뷰로 점을 지정하거나 XYZ(m)를 입력합니다. 예시 `(0.25, 0, 0.85)`을 입력한 뒤 **미리보기 → 적용**을 누릅니다.

세 관절은 현재 자세에서 함께 가속·감속해 목표 자세에 도착합니다.

[모델·ROS 인터페이스·테스트](src/puma_robot/README.md) · [Apache-2.0](src/puma_robot/LICENSE)
