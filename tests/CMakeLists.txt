add_executable(lazydash_tests
  test_robot_model.cpp
  test_backbone.cpp
  test_ik.cpp
  test_scene.cpp
  test_contacts.cpp
  test_verify.cpp
  test_task.cpp
  test_motion.cpp
  test_schedule.cpp
  test_result.cpp
  test_lab.cpp
)
target_link_libraries(lazydash_tests PRIVATE lazydash_json nlohmann_json::nlohmann_json Catch2::Catch2WithMain)
if(LAZYDASH_BUILD_BASELINES)
  target_sources(lazydash_tests PRIVATE test_dash.cpp test_smart.cpp)
  target_link_libraries(lazydash_tests PRIVATE lazydash_baselines_json)
endif()
target_compile_definitions(lazydash_tests PRIVATE
  LAZYDASH_SCENES="${PROJECT_SOURCE_DIR}/scenes"
  LAZYDASH_TEST_SCENES="${CMAKE_CURRENT_SOURCE_DIR}/scenes")

include(Catch)
catch_discover_tests(lazydash_tests)
