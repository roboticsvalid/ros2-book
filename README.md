# 로보틱스 실무에 바로 쓰는 ROS2 — 예제 코드

『로보틱스 실무에 바로 쓰는 ROS2』(로보틱스밸리드 ROBOTICS FIELD SERIES 03)의 예제 저장소입니다.
ROS2 Jazzy(Ubuntu 24.04)에서 로봇 없이 시뮬레이션만으로 노드·토픽부터 로봇팔 픽앤플레이스, SLAM, Nav2 순찰 로봇까지 따라 합니다.

## 받는 법

```
git clone https://github.com/roboticsvalid/ros2-book.git ~/ros2_book_code
```

또는 이 화면의 Code → Download ZIP.

## 폴더

| 폴더 | 내용 |
| --- | --- |
| `code/ch02` ~ `code/ch04` | 터틀심으로 배우는 토픽, 서비스, 파라미터, 액션 |
| `code/ch05` | 패키지 두 개(factory_interfaces, turtle_patrol). 작업공간의 `src`에 넣고 `colcon build` |
| `code/ch06` ~ `code/ch08` | TF2, URDF/xacro, Gazebo |
| `code/ch09` ~ `code/ch11` | 4축 로봇팔: ros2_control, FK/IK, 카메라로 물체 분류 |
| `code/ch12` ~ `code/ch16` | TurtleBot3 Burger: 오도메트리, 라이다, SLAM, Nav2, 순찰 |

파일 이름은 본문에서 쓰는 이름과 같습니다. 본문에 이름이 없는 짧은 예제는 `절번호_example번호.py`입니다.

## 실행 환경

- Ubuntu 24.04 + ROS2 Jazzy (Windows는 WSL2)
- `sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-turtlebot3* ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox`
- 자세한 설치는 책 0장.

## 책

- 저자: 은지원 (로보틱스밸리드) · [roboticsvalid.com](https://roboticsvalid.com)
- 파이썬 OpenCV 예제: [opencv-book](https://github.com/roboticsvalid/opencv-book) / 파이썬 YOLO 예제: [yolo-book](https://github.com/roboticsvalid/yolo-book)
