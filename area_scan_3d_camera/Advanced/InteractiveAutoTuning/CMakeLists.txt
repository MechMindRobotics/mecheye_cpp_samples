cmake_minimum_required(VERSION 3.5)

project(InteractiveAutoTuning)

set(CMAKE_CXX_STANDARD 17)

if(CMAKE_HOST_WIN32)
  find_package(MechEyeApi REQUIRED CONFIG PATHS "$ENV{MECHEYE_DIR}/API")
elseif(CMAKE_HOST_UNIX)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(MECHEYEAPI REQUIRED MechEyeApi)
endif()

include_directories(${MECHEYEAPI_INCLUDE_DIRS})
link_directories(${MECHEYEAPI_LIBRARY_DIRS})

add_executable(${PROJECT_NAME} InteractiveAutoTuning.cpp)
target_link_libraries(${PROJECT_NAME} ${MECHEYEAPI_LIBRARIES})
