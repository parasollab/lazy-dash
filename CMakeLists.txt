cmake_minimum_required(VERSION 3.20)
project(lazydash VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# The Python module links the static libraries (lazydash, CoMotion, OMPL).
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(LAZYDASH_BUILD_TESTS "Build lazydash tests" ON)
option(LAZYDASH_BUILD_BASELINES "Build the baselines DaSH and SMART" ON)
option(LAZYDASH_BUILD_PYTHON "Build the lazydash Python module" ON)
set(LAZYDASH_COMOTION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src/external/comotion"
    CACHE PATH "CoMotion checkout (see src/external/bootstrap_comotion.sh)")

if(NOT EXISTS "${LAZYDASH_COMOTION_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "CoMotion not found at ${LAZYDASH_COMOTION_DIR}; run src/external/bootstrap_comotion.sh")
endif()

if(LAZYDASH_BUILD_PYTHON) # before CoMotion, so that both use the same Python
  find_package(Python 3.10 COMPONENTS Interpreter Development.Module QUIET)
endif()

# CoMotion is the backbone; build only its library.
set(COMOTION_BUILD_APPS OFF CACHE BOOL "" FORCE)
set(COMOTION_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(COMOTION_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory("${LAZYDASH_COMOTION_DIR}" "${CMAKE_BINARY_DIR}/comotion" EXCLUDE_FROM_ALL)

# nlohmann/json: a package found by CoMotion is only visible there, so look it up here too.
if(NOT TARGET nlohmann_json::nlohmann_json)
  find_package(nlohmann_json 3.11 REQUIRED)
endif()

# One library per folder; each uses only what it links. core: what all planners share.
add_library(lazydash_core
  src/core/Scene.cpp
  src/core/collision/BodyModels.cpp
  src/core/collision/MeshVerifier.cpp
  src/core/motion/ArcRepair.cpp
  src/core/motion/LazyRoadmap.cpp
  src/core/robot/ArmIk.cpp
  src/core/robot/Capabilities.cpp
  src/core/robot/Formation.cpp
  src/core/robot/GraspSet.cpp
  src/core/robot/IiwaIk.cpp
  src/core/robot/RobotModels.cpp
)
target_include_directories(lazydash_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(lazydash_core PUBLIC comotion::comotion)
target_compile_definitions(lazydash_core PRIVATE
  LAZYDASH_MODEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src/core/robot/models")
target_compile_options(lazydash_core PRIVATE -Wall -Wextra)

add_library(lazydash
  src/lazydash/LazyDash.cpp
  src/lazydash/conflict/MotionConflictResolution.cpp
  src/lazydash/conflict/TaskConflictDetection.cpp
  src/lazydash/constraint/TaskConstraints.cpp
  src/lazydash/hypergraph/TaskHypergraph.cpp
  src/lazydash/query/MotionQuery.cpp
  src/lazydash/query/TaskHeuristic.cpp
  src/lazydash/query/TaskQuery.cpp
  src/lazydash/schedule/TaskSchedule.cpp
  src/lazydash/schedule/TimedSchedule.cpp
  src/lazydash/transition/TransitionDuration.cpp
  src/lazydash/transition/TransitionSampler.cpp
)
add_library(lazydash::lazydash ALIAS lazydash)
target_link_libraries(lazydash PUBLIC lazydash_core)
target_compile_options(lazydash PRIVATE -Wall -Wextra)

# Scene and result files.
add_library(lazydash_json
  interface/json/ResultJson.cpp
  interface/json/SceneJson.cpp
)
target_include_directories(lazydash_json PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/interface")
target_link_libraries(lazydash_json PUBLIC lazydash PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(lazydash_json PRIVATE -Wall -Wextra)

foreach(program lazydash_solve check_scene)
  add_executable(${program} interface/cli/${program}.cpp)
  target_link_libraries(${program} PRIVATE lazydash_json)
endforeach()

if(LAZYDASH_BUILD_BASELINES)
  # HiGHS solves SMART's integer programs. Only its library is built; the function keeps
  # the settings for it from the rest of the project.
  include(FetchContent)
  function(lazydash_add_highs)
    set(CMAKE_POLICY_DEFAULT_CMP0077 NEW) # options follow the variables set here
    foreach(option BUILD_SHARED_LIBS BUILD_TESTING BUILD_EXAMPLES BUILD_CXX_EXE ZLIB)
      set(${option} OFF)
    endforeach()
    FetchContent_Declare(highs
      GIT_REPOSITORY https://github.com/ERGO-Code/HiGHS.git
      GIT_TAG v1.12.0
      GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(highs)
    set_target_properties(highs PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES # no warnings from its headers
      "$<TARGET_PROPERTY:highs,INTERFACE_INCLUDE_DIRECTORIES>")
  endfunction()
  lazydash_add_highs()

  # DaSH takes its task hypergraph, transition sampler, timing and conflict check from Lazy-DaSH.
  add_library(lazydash_dash
    baselines/dash/Dash.cpp
    baselines/dash/PlanExport.cpp
    baselines/dash/conflict/BodyConflicts.cpp
    baselines/dash/conflict/ScheduledCbs.cpp
    baselines/dash/constraint/SchedulingConstraints.cpp
    baselines/dash/hypergraph/ExtendedHypergraph.cpp
    baselines/dash/hypergraph/MotionHypergraph.cpp
    baselines/dash/hypergraph/TaskHypergraph.cpp
    baselines/dash/motion/Roadmap.cpp
    baselines/dash/motion/Sipp.cpp
    baselines/dash/query/GreedyQuery.cpp
    baselines/dash/query/HyperpathQuery.cpp
    baselines/dash/schedule/MotionSchedule.cpp
  )
  target_include_directories(lazydash_dash PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/baselines")
  target_link_libraries(lazydash_dash PUBLIC lazydash)
  target_compile_options(lazydash_dash PRIVATE -Wall -Wextra)

  add_library(lazydash_smart
    baselines/smart/ArmRoadmap.cpp
    baselines/smart/Mapf.cpp
    baselines/smart/ModeGraph.cpp
    baselines/smart/MotionChecks.cpp
    baselines/smart/Smart.cpp
    baselines/smart/TransitionSampler.cpp
    baselines/smart/Verify.cpp
  )
  target_include_directories(lazydash_smart PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/baselines")
  target_link_libraries(lazydash_smart PUBLIC lazydash_core PRIVATE highs::highs)
  target_compile_options(lazydash_smart PRIVATE -Wall -Wextra)

  add_library(lazydash_baselines_json
    interface/json/DashJson.cpp
    interface/json/SmartJson.cpp
  )
  target_link_libraries(lazydash_baselines_json
    PUBLIC lazydash_json lazydash_dash lazydash_smart PRIVATE nlohmann_json::nlohmann_json)
  target_compile_options(lazydash_baselines_json PRIVATE -Wall -Wextra)

  foreach(program dash_solve smart_solve)
    add_executable(${program} interface/cli/${program}.cpp)
    target_link_libraries(${program} PRIVATE lazydash_baselines_json)
  endforeach()
endif()

# Python module lazydash._core (nanobind, vendored by CoMotion's como-ompl).
set(LAZYDASH_NANOBIND_DIR "${LAZYDASH_COMOTION_DIR}/external/como-ompl/external/nanobind"
    CACHE PATH "nanobind source tree")
if(LAZYDASH_BUILD_PYTHON)
  if(Python_FOUND AND EXISTS "${LAZYDASH_NANOBIND_DIR}/CMakeLists.txt")
    add_subdirectory("${LAZYDASH_NANOBIND_DIR}" "${CMAKE_BINARY_DIR}/nanobind" EXCLUDE_FROM_ALL)
    nanobind_add_module(lazydash_python interface/python/src/module.cpp)
    target_link_libraries(lazydash_python PRIVATE lazydash_json)
    set_target_properties(lazydash_python PROPERTIES OUTPUT_NAME _core
      LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/interface/python/lazydash")
  else()
    message(STATUS "lazydash: Python module disabled (needs python3-dev and CoMotion's nanobind)")
  endif()
endif()

if(LAZYDASH_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.7.1)
  FetchContent_MakeAvailable(Catch2)
  enable_testing()
  add_subdirectory(tests)
endif()
