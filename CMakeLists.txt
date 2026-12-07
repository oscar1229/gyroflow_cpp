cmake_minimum_required(VERSION 3.16)
project(imu_stabilizer LANGUAGES CXX)

# A default single-config build is used for playback on the target board.
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc video)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.2 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavcodec libavformat libavutil)

add_library(vqf STATIC third_party/vqf/vqf.cpp)
target_include_directories(vqf PUBLIC third_party/vqf)

add_library(stabilizer
    src/input/config.cpp
    src/input/imu_json.cpp
    src/synchronization/time_offset.cpp
    src/motion/quaternion.cpp
    src/motion/optical_correction.cpp
    src/lens/fisheye.cpp
    src/mapping/rolling_shutter.cpp
    src/mapping/adaptive_zoom.cpp
    src/mapping/gyroflow_map.cpp
    src/sampling/lanczos4.cpp
    src/pipeline/online_stabilizer.cpp
    src/pipeline/gyroflow_smoothing.cpp
    src/pipeline/timing.cpp
)
target_include_directories(stabilizer PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(stabilizer PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json ${OpenCV_LIBS} vqf)
# Fused multiply-add changes the sampler's rounding relative to Rust's f32 operations.
target_compile_options(stabilizer PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)

add_executable(imu_stabilizer test/main.cpp src/video/video.cpp src/video/encoding.cpp)
target_link_libraries(imu_stabilizer PRIVATE stabilizer PkgConfig::FFMPEG)
target_compile_options(imu_stabilizer PRIVATE -Wall -Wextra -Wpedantic)

# Default to preview when its build dependencies are available.
set(display_default OFF)
if(NOT DEFINED EIS_VULKAN_DISPLAY)
    find_package(Vulkan QUIET)
    pkg_check_modules(SDL2 QUIET sdl2)
    find_program(GLSLANG_VALIDATOR glslangValidator)
    if(Vulkan_FOUND AND SDL2_FOUND AND GLSLANG_VALIDATOR)
        set(display_default ON)
    endif()
endif()
option(EIS_VULKAN_DISPLAY "Build the Vulkan display backend" ${display_default})
message(STATUS "Vulkan display backend (EIS_VULKAN_DISPLAY): ${EIS_VULKAN_DISPLAY}")
if(EIS_VULKAN_DISPLAY)
    find_package(Vulkan REQUIRED)
    pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
    find_program(GLSLANG_VALIDATOR glslangValidator)
    if(NOT GLSLANG_VALIDATOR)
        message(FATAL_ERROR "Install glslang-tools or configure with -DEIS_VULKAN_DISPLAY=OFF")
    endif()
    set(remap_header "${CMAKE_CURRENT_BINARY_DIR}/remap_spv.hpp")
    add_custom_command(OUTPUT "${remap_header}"
        COMMAND "${GLSLANG_VALIDATOR}" -V --vn remap_spv -o "${remap_header}"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/video/remap.comp"
        DEPENDS src/video/remap.comp VERBATIM)
    set(texture_header "${CMAKE_CURRENT_BINARY_DIR}/texture_remap_spv.hpp")
    add_custom_command(OUTPUT "${texture_header}"
        COMMAND "${GLSLANG_VALIDATOR}" -V -DTEXTURE_NV12=1 --vn texture_remap_spv -o "${texture_header}"
                "${CMAKE_CURRENT_SOURCE_DIR}/src/video/remap.comp"
        DEPENDS src/video/remap.comp VERBATIM)
    target_sources(imu_stabilizer PRIVATE src/video/vulkan_display.cpp "${remap_header}" "${texture_header}")
    foreach(variant IN ITEMS direct_remap direct_texture_remap atlas_remap direct_atlas_remap)
        set(defines)
        if(variant MATCHES "^direct_")
            list(APPEND defines -DDIRECT_OUTPUT=1)
        endif()
        if(variant MATCHES "atlas")
            list(APPEND defines -DDMA_ATLAS=1)
        endif()
        if(variant STREQUAL "direct_texture_remap")
            list(APPEND defines -DTEXTURE_NV12=1)
        endif()
        set(header "${CMAKE_CURRENT_BINARY_DIR}/${variant}_spv.hpp")
        add_custom_command(OUTPUT "${header}"
            COMMAND "${GLSLANG_VALIDATOR}" -V ${defines} --vn ${variant}_spv -o "${header}"
                    "${CMAKE_CURRENT_SOURCE_DIR}/src/video/remap.comp"
            DEPENDS src/video/remap.comp VERBATIM)
        target_sources(imu_stabilizer PRIVATE "${header}")
    endforeach()
    target_include_directories(imu_stabilizer PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
    target_compile_definitions(imu_stabilizer PRIVATE EIS_VULKAN_DISPLAY=1)
    target_link_libraries(imu_stabilizer PRIVATE Vulkan::Vulkan PkgConfig::SDL2)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(adaptive_zoom_test test/adaptive_zoom_test.cpp)
    target_link_libraries(adaptive_zoom_test PRIVATE stabilizer)
    add_test(NAME adaptive_zoom COMMAND adaptive_zoom_test "${CMAKE_CURRENT_SOURCE_DIR}/config/gopro6_online.json")

    add_executable(optical_correction_test test/optical_correction_test.cpp)
    target_link_libraries(optical_correction_test PRIVATE stabilizer)
    add_test(NAME optical_correction COMMAND optical_correction_test)

    add_executable(online_test test/online_test.cpp)
    target_link_libraries(online_test PRIVATE stabilizer)
    add_test(NAME online_lookahead COMMAND online_test "${CMAKE_CURRENT_BINARY_DIR}/online_test.json")

    add_executable(gyroflow_smoothing_test test/gyroflow_smoothing_test.cpp)
    target_link_libraries(gyroflow_smoothing_test PRIVATE stabilizer)
    add_test(NAME gyroflow_smoothing COMMAND gyroflow_smoothing_test)

    add_executable(run_config_test test/run_config_test.cpp)
    target_link_libraries(run_config_test PRIVATE stabilizer)
    add_test(NAME run_config COMMAND run_config_test "${CMAKE_CURRENT_SOURCE_DIR}/config/gopro6_online.json"
        "${CMAKE_CURRENT_BINARY_DIR}/run_config_test.json")

    add_executable(sampling_test test/sampling_test.cpp)
    target_link_libraries(sampling_test PRIVATE stabilizer)
    add_test(NAME sampling_exact COMMAND sampling_test "${CMAKE_CURRENT_SOURCE_DIR}/data/sampling_reference.json")
endif()
