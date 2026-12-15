# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(crawler_estimator_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/ekf_estimator.cpp
  src/process_model.cpp
  src/gyro_model.cpp
  src/motor_model.cpp
  src/inclinometer_model.cpp
  src/specific_force_model.cpp
  src/measurement_manager.cpp
  src/estimator_pipeline.cpp
  src/slip_detector.cpp
  src/slip_estimate.cpp
  src/slip_filter.cpp
  src/context_estimator.cpp
  src/timed_sensor_history.cpp
  src/sequential_ekf_estimator.cpp
  src/delay_distribution_provider.cpp
  src/static_delay_model.cpp
  src/sample_identity.cpp
  src/hardware_timing_model.cpp
  src/learned_delay_model.cpp
  src/time_offset_estimator.cpp
  src/timing_features.cpp
  src/discrete_delay_distribution.cpp
  src/fixed_lag_estimator.cpp
  src/gateway_observation_adapter.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC Eigen3::Eigen yaml-cpp
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/ 
  DESTINATION include
)

ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(Eigen3 yaml-cpp)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hull_geometry test/test_hull_geometry.cpp)
  target_link_libraries(test_hull_geometry ${PROJECT_NAME})
  ament_add_gtest(test_process_model test/test_process_model.cpp)
  target_link_libraries(test_process_model ${PROJECT_NAME})
  ament_add_gtest(test_gyro_model test/test_gyro_model.cpp)
  target_link_libraries(test_gyro_model ${PROJECT_NAME})
  ament_add_gtest(test_motor_model test/test_motor_model.cpp)
  target_link_libraries(test_motor_model ${PROJECT_NAME})
  ament_add_gtest(test_inclinometer_model test/test_inclinometer_model.cpp)
  target_link_libraries(test_inclinometer_model ${PROJECT_NAME})
  ament_add_gtest(test_specific_force_model test/test_specific_force_model.cpp)
  target_link_libraries(test_specific_force_model ${PROJECT_NAME})
  ament_add_gtest(test_measurement_manager test/test_measurement_manager.cpp)
  target_link_libraries(test_measurement_manager ${PROJECT_NAME})
  ament_add_gtest(test_estimator_pipeline test/test_estimator_pipeline.cpp)
  target_link_libraries(test_estimator_pipeline ${PROJECT_NAME})

  ament_add_gtest(test_slip_detector test/test_slip_detector.cpp)
  target_link_libraries(test_slip_detector ${PROJECT_NAME})

  ament_add_gtest(test_slip_filter test/test_slip_filter.cpp)
  target_link_libraries(test_slip_filter ${PROJECT_NAME})

  ament_add_gtest(test_context_estimator test/test_context_estimator.cpp)
  target_link_libraries(test_context_estimator ${PROJECT_NAME})
  ament_add_gtest(test_timed_sensor_history test/test_timed_sensor_history.cpp)
  target_link_libraries(test_timed_sensor_history ${PROJECT_NAME})

  ament_add_gtest(test_known_delay_fixed_lag test/test_known_delay_fixed_lag.cpp)
  target_link_libraries(test_known_delay_fixed_lag ${PROJECT_NAME})

  ament_add_gtest(test_discrete_delay_distribution test/test_discrete_delay_distribution.cpp)
  target_link_libraries(test_discrete_delay_distribution ${PROJECT_NAME})

  ament_add_gtest(test_probabilistic_fixed_lag test/test_probabilistic_fixed_lag.cpp)
  target_link_libraries(test_probabilistic_fixed_lag ${PROJECT_NAME})

  ament_add_gtest(test_sample_identity test/test_sample_identity.cpp)
  target_link_libraries(test_sample_identity ${PROJECT_NAME})

  ament_add_gtest(test_hardware_timing_model test/test_hardware_timing_model.cpp)
  target_link_libraries(test_hardware_timing_model ${PROJECT_NAME})

  ament_add_gtest(test_time_offsets test/test_time_offsets.cpp)
  target_link_libraries(test_time_offsets ${PROJECT_NAME})

  ament_add_gtest(test_time_offset_estimator test/test_time_offset_estimator.cpp)
  target_link_libraries(test_time_offset_estimator ${PROJECT_NAME})

  ament_add_gtest(test_timing_features test/test_timing_features.cpp)
  target_link_libraries(test_timing_features ${PROJECT_NAME})

  ament_add_gtest(test_learned_delay_model test/test_learned_delay_model.cpp)
  target_link_libraries(test_learned_delay_model ${PROJECT_NAME})

  ament_add_gtest(test_gateway_observation_adapter test/test_gateway_observation_adapter.cpp)
  target_link_libraries(test_gateway_observation_adapter ${PROJECT_NAME})
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
