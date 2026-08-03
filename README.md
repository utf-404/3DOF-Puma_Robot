# PUMA 3-DOF Robot

ROS 2 Humble 기반 3자유도 PUMA 로봇입니다. RViz2 GUI와 웹 UI 제어를 지원합니다.

## 준비

```bash
cd ~/Desktop/3DOF-Puma_Robot
sudo apt update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select puma_robot --symlink-install
source install/setup.bash
```

웹 의존성이 없다면 설치합니다.

```bash
sudo apt install python3-fastapi python3-uvicorn python3-websockets
```

새 터미널마다 다음을 실행해야 합니다.

```bash
cd ~/Desktop/3DOF-Puma_Robot
source install/setup.bash
```

## RViz2 GUI 제어

```bash
ros2 launch puma_robot display.launch.py
```

- GUI 슬라이더: 관절 제어
- 왼쪽 드래그: 회전
- 가운데 버튼 드래그: 이동
- 마우스 휠: 확대·축소

## 웹 UI 제어

터미널 1 — RViz2와 관절 컨트롤러:

```bash
ros2 launch puma_robot display.launch.py use_gui:=false
```

터미널 2 — 웹 브리지:

```bash
ros2 run puma_robot ros2_web_bridge.py
```

웹페이지를 엽니다.

```text
http://127.0.0.1:5500/src/puma_robot/scripts/puma_web_ui.html
```

또는 파일을 직접 실행합니다.

```bash
xdg-open ~/Desktop/3DOF-Puma_Robot/src/puma_robot/scripts/puma_web_ui.html
```

화면에 `연결됨`이 표시되면 슬라이더를 움직여 RViz2를 제어할 수 있습니다.

## 참고

- 관절 단위: rad
- 관절 범위: `-π/2 ~ π/2`
- 브리지 상태 확인: `http://127.0.0.1:8005`
- 라이선스: Apache-2.0
