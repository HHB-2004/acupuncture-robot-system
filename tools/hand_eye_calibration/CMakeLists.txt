cmake_minimum_required(VERSION 3.16)
project(HandEyeCalibration LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

add_executable(HandEyeCalibration
    main.cpp
    handeye_calib.cpp
)

# ===== OpenCV =====
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d highgui)
target_link_libraries(HandEyeCalibration PRIVATE ${OpenCV_LIBS})
target_include_directories(HandEyeCalibration PRIVATE ${OpenCV_INCLUDE_DIRS})

# ===== Eigen / JSON =====
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.2 REQUIRED)
target_link_libraries(HandEyeCalibration PRIVATE Eigen3::Eigen nlohmann_json::nlohmann_json)

# (可选) MSVC 用 UTF-8，消掉 C4819
if(MSVC)
  target_compile_options(HandEyeCalibration PRIVATE /utf-8)
endif()
