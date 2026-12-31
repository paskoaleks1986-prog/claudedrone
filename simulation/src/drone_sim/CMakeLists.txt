cmake_minimum_required(VERSION 3.8)
project(drone_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++ зависимости
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Python поддержка
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

# Регистрируем ноды
install(PROGRAMS
  drone_sim/distance_sensor_forwarder.py
  RENAME distance_sensor_forwarder
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/sensor_monitor.py
  RENAME sensor_monitor
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/takeoff_node.py
  RENAME takeoff
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/stop_scan_node.py
  RENAME stop_scan
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/servo_cmd_node.py
  RENAME servo_cmd
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/sweep_node.py
  RENAME sweep
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/sweep_storage_node.py
  RENAME sweep_storage
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/safety_guard.py
  RENAME safety_guard
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/scan_points_node.py
  RENAME scan_points
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/tfluna_sweep_adapter.py
  RENAME tfluna_arc
  DESTINATION lib/${PROJECT_NAME}
)
# ── v5-krot Этап-1 мосты ──
install(PROGRAMS
  drone_sim/tof_ring_node.py
  RENAME tof_ring_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/wall_gt_node.py
  RENAME wall_gt_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/yaw_slave_node.py
  RENAME yaw_slave_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/vel_setpoint_mux.py
  RENAME vel_setpoint_mux
  DESTINATION lib/${PROJECT_NAME}
)
# ── teleop v1-контракт /drone/* (TASK-094, K-SIM-0001) ──
install(PROGRAMS
  drone_sim/teleop_node.py
  RENAME teleop
  DESTINATION lib/${PROJECT_NAME}
)
# ── crash-детект обучения: crash-ring contacts → /krot/collision (TASK-099) ──
install(PROGRAMS
  drone_sim/collision_node.py
  RENAME collision_node
  DESTINATION lib/${PROJECT_NAME}
)
# ── reset эпизода обучения: переспавн + возврат в полёт (TASK-100) ──
install(PROGRAMS
  drone_sim/reset_node.py
  RENAME reset_node
  DESTINATION lib/${PROJECT_NAME}
)
# ── полётные CSV-логи gt/odom/cmd/tof/events per эпизод (TASK-104, K-SIM-0003) ──
install(PROGRAMS
  drone_sim/flight_recorder.py
  RENAME flight_recorder
  DESTINATION lib/${PROJECT_NAME}
)

# ── лидар 360° на серве, ключ WORM_LIDAR=1 (TASK-206) ──
install(PROGRAMS
  drone_sim/worm_lidar_node.py
  RENAME worm_lidar_node
  DESTINATION lib/${PROJECT_NAME}
)

# ── высота по нижнему дальномеру для профиля worm (WORM1 B1-9) ──
install(PROGRAMS
  drone_sim/height_worm_node.py
  RENAME height_worm_node
  DESTINATION lib/${PROJECT_NAME}
)
# высота в трубах: дальномер вверх + барометр (TASK-223, только при WORM_ALT=1)
install(PROGRAMS
  drone_sim/worm_alt_node.py
  RENAME worm_alt_node
  DESTINATION lib/${PROJECT_NAME}
)

# ── профиль worm без GPS: команды наклона, сброс эпизода, рекордер (WORM1 B2-1) ──
install(PROGRAMS
  drone_sim/worm_cmd_node.py
  RENAME worm_cmd_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/worm_reset_node.py
  RENAME worm_reset_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  drone_sim/worm_recorder_node.py
  RENAME worm_recorder_node
  DESTINATION lib/${PROJECT_NAME}
)
# цель посадки от слоя картографа: заменитель из истины Gazebo (серия P, P-S1, TASK-213)
install(PROGRAMS
  drone_sim/worm_land_target_node.py
  RENAME worm_land_target_node
  DESTINATION lib/${PROJECT_NAME}
)

# Ресурсы — launch, models, worlds, config
install(DIRECTORY
  launch
  models
  worlds
  DESTINATION share/${PROJECT_NAME}
)
install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/../../config/drone_geometry.yaml
  ${CMAKE_CURRENT_SOURCE_DIR}/../../config/tof_model.yaml
  ${CMAKE_CURRENT_SOURCE_DIR}/../../config/layers.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

# WORM1 B1-6: wall_gt_node (pose_source=gz) — runtime-зависимость от Python-биндингов
# gz-transport (python3-gz-transport13, python3-gz-msgs10; см. package.xml exec_depend).
# CMake-пакета у них нет — проверяется импортом при старте узла.
#
# Юнит-тесты узлов krot: python3 -m pytest src/drone_sim/test (после source install/setup.bash).

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Всегда последняя строка!
ament_package()