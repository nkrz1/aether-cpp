cmake_minimum_required(VERSION 3.20)
project(aether LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ONNX Runtime (prebuilt, Windows x64)
set(ORT_DIR "${CMAKE_SOURCE_DIR}/third_party/onnxruntime-win-x64-1.32.0")
if(NOT EXISTS "${ORT_DIR}/include/onnxruntime_cxx_api.h")
    message(FATAL_ERROR "ONNX Runtime not found in ${ORT_DIR}. See README.md (setup section).")
endif()

add_executable(aether src/main.cpp)
target_include_directories(aether PRIVATE
    "${CMAKE_SOURCE_DIR}/src"
    "${CMAKE_SOURCE_DIR}/src/io"
    "${CMAKE_SOURCE_DIR}/src/depth"
    "${CMAKE_SOURCE_DIR}/src/geometry"
    "${CMAKE_SOURCE_DIR}/src/spectral"
    "${CMAKE_SOURCE_DIR}/src/morphology"
    "${CMAKE_SOURCE_DIR}/src/rendering"
    "${CMAKE_SOURCE_DIR}/third_party"
    "${ORT_DIR}/include"
)
target_link_libraries(aether PRIVATE "${ORT_DIR}/lib/onnxruntime.lib")
target_compile_definitions(aether PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
if(MSVC)
    target_compile_options(aether PRIVATE /O2 /W3)
endif()

add_custom_command(TARGET aether POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${ORT_DIR}/lib/onnxruntime.dll" "$<TARGET_FILE_DIR:aether>")
