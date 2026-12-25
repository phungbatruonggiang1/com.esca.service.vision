cmake_minimum_required(VERSION 3.16)
project(esca-vision VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)

pkg_check_modules(SDBUSCPP REQUIRED IMPORTED_TARGET sdbus-c++)

# TensorFlow Lite installs libtensorflow-lite.so and its headers under
# tensorflow/lite/, with no CMake config package, so look it up by name.
find_package(nlohmann_json 3 REQUIRED)
# The TFLite detector of the Pi 4 (Start/Detections) is optional; the DX
# pipelines (SDD-32) run plugins in worker processes.
find_library(TFLITE_LIB NAMES tensorflow-lite)
find_path(TFLITE_INCLUDE_DIR tensorflow/lite/interpreter.h)
find_library(ABSL_LOG_MESSAGE_LIB NAMES absl_log_internal_message)
find_library(ABSL_LOG_NULLGUARD_LIB NAMES absl_log_internal_nullguard)
find_library(ESCA_CAMCLIENT_LIB NAMES esca-camclient REQUIRED)
find_path(ESCA_CAM_INCLUDE_DIR esca/camera/stream.hpp REQUIRED)
set(HAVE_TFLITE OFF)
if(TFLITE_LIB AND TFLITE_INCLUDE_DIR AND ABSL_LOG_MESSAGE_LIB)
    set(HAVE_TFLITE ON)
    add_library(esca-visiondetect STATIC src/common/detector.cpp)
    target_include_directories(esca-visiondetect PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/src/common
        ${TFLITE_INCLUDE_DIR})
    target_link_libraries(esca-visiondetect PUBLIC
        ${TFLITE_LIB} ${ABSL_LOG_MESSAGE_LIB} ${ABSL_LOG_NULLGUARD_LIB} Threads::Threads)
else()
    message(STATUS "no TensorFlow Lite: the legacy detector is not built")
endif()

add_library(vision-pipeline STATIC src/pipeline/adas.cpp src/pipeline/pipelines.cpp)
target_include_directories(vision-pipeline PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/pipeline ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vision-pipeline PUBLIC PkgConfig::SDBUSCPP nlohmann_json::nlohmann_json Threads::Threads ${CMAKE_DL_LIBS})

add_executable(esca-vision-worker src/worker/worker.cpp)
target_include_directories(esca-vision-worker PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${ESCA_CAM_INCLUDE_DIR})
target_link_libraries(esca-vision-worker PRIVATE nlohmann_json::nlohmann_json ${CMAKE_DL_LIBS})
foreach(plugin motion replay)
    add_library(esca-vision-${plugin} MODULE src/plugins/${plugin}.cpp)
    set_target_properties(esca-vision-${plugin} PROPERTIES PREFIX "" OUTPUT_NAME ${plugin})
    target_include_directories(esca-vision-${plugin} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(esca-vision-${plugin} PRIVATE nlohmann_json::nlohmann_json)
endforeach()
install(TARGETS esca-vision-worker RUNTIME DESTINATION ${CMAKE_INSTALL_LIBEXECDIR}/esca)
install(TARGETS esca-vision-motion esca-vision-replay LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/esca/vision/plugins)

option(ESCA_VISION_TESTS "Build the tests" ON)
if(ESCA_VISION_TESTS)
    add_executable(adas-test test/adas_test.cpp)
    target_link_libraries(adas-test PRIVATE vision-pipeline)
    target_include_directories(adas-test PRIVATE test)
endif()

add_library(esca-visionclient SHARED src/client/client.cpp)
target_include_directories(esca-visionclient PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(esca-visionclient PUBLIC PkgConfig::SDBUSCPP Threads::Threads)
set_target_properties(esca-visionclient PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 0)

# --- esca-visiond: the service ----------------------------------------------
if(HAVE_TFLITE)
    add_executable(esca-visiond src/daemon/main.cpp src/daemon/service.cpp)
    target_compile_definitions(esca-visiond PRIVATE ESCA_VISION_TFLITE=1)
    target_link_libraries(esca-visiond PRIVATE esca-visiondetect)
    # --- esca-vision-detect: the benchmark, no service involved -------------
    add_executable(esca-vision-detect src/tools/detect.cpp)
    target_include_directories(esca-vision-detect PRIVATE ${ESCA_CAM_INCLUDE_DIR})
    target_link_libraries(esca-vision-detect PRIVATE esca-visiondetect ${ESCA_CAMCLIENT_LIB})
    install(TARGETS esca-vision-detect RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
else()
    add_executable(esca-visiond src/daemon/main.cpp)
endif()
target_include_directories(esca-visiond PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src/common ${ESCA_CAM_INCLUDE_DIR})
target_link_libraries(esca-visiond PRIVATE
    vision-pipeline PkgConfig::SDBUSCPP ${ESCA_CAMCLIENT_LIB} Threads::Threads)

# --- esca-visionctl: the service, no display involved -----------------------
add_executable(esca-visionctl src/tools/visionctl.cpp)
target_link_libraries(esca-visionctl PRIVATE esca-visionclient)

install(TARGETS esca-visionclient LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS esca-visiond RUNTIME DESTINATION ${CMAKE_INSTALL_SBINDIR})
install(TARGETS esca-visionctl RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/esca DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES data/vn.sparc.esca.Vision1.conf
        DESTINATION ${CMAKE_INSTALL_DATADIR}/dbus-1/system.d)
install(FILES data/esca-visiond.service
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/systemd/system)
