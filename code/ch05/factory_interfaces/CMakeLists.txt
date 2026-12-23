cmake_minimum_required(VERSION 3.8)
project(factory_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# msg, srv, action 파일을 파이썬·C++에서 쓸 수 있는 코드로 만들어 준다
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/InspectionResult.msg"
  "action/GoTo.action"
)

ament_package()
