cmake_minimum_required(VERSION 3.8)
project(unity_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(limo_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ComponentReadiness.msg"
  "msg/Readiness.msg"
  "msg/MissionState.msg"
  "msg/SafetyState.msg"
  "msg/LimoStatusSnapshot.msg"
  "msg/Event.msg"
  "msg/EventArray.msg"
  "msg/DetectionReference.msg"
  "msg/LiquidMask.msg"
  "msg/LiquidMaskArray.msg"
  "msg/LocalizedDetection.msg"
  "msg/LocalizedDetectionArray.msg"
  "msg/EventResponseState.msg"
  "msg/AudioEvent.msg"
  "msg/Map3dState.msg"
  "msg/Heartbeat.msg"
  "msg/NetworkState.msg"
  "msg/VelocitySource.msg"
  "srv/MissionCommand.srv"
  "srv/SetEstop.srv"
  "srv/ReleaseSafety.srv"
  "srv/SetEventStatus.srv"
  "srv/ExecuteEventStep.srv"
  "srv/ReleaseManualKeepout.srv"
  "srv/RetryEventResponse.srv"
  DEPENDENCIES builtin_interfaces std_msgs sensor_msgs geometry_msgs limo_msgs
)
ament_export_dependencies(rosidl_default_runtime)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_unity_interfaces_package test/test_unity_interfaces_package.py
  )
  ament_add_pytest_test(
    test_interface_contracts test/test_interface_contracts.py
  )
  ament_add_pytest_test(
    test_perception_event_contracts test/test_perception_event_contracts.py
  )
endif()

ament_package()
