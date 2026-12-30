# ONNX Runtime C++ installation test (29.12.2026): opens mlp.onnx and prints the continue probability for the given inputs.
cmake_minimum_required(VERSION 3.16)
project(onnx_test CXX)
set(CMAKE_CXX_STANDARD 17)

# The CMake file of the prebuilt package points to lib64/ and include/onnxruntime/, the package has lib/ and include/
# (Sorunlar_Gunlugu.md, 29.12). So the library is found directly.
set(ONNXRUNTIME_ROOT "$ENV{HOME}/gp_packages/onnxruntime" CACHE PATH "Root of the prebuilt ONNX Runtime package")
find_path(ONNXRUNTIME_INCLUDE onnxruntime_cxx_api.h PATHS ${ONNXRUNTIME_ROOT}/include NO_DEFAULT_PATH REQUIRED)
find_library(ONNXRUNTIME_LIB onnxruntime PATHS ${ONNXRUNTIME_ROOT}/lib NO_DEFAULT_PATH REQUIRED)

add_executable(onnx_test onnx_test.cpp)
target_include_directories(onnx_test SYSTEM PRIVATE ${ONNXRUNTIME_INCLUDE})
target_link_libraries(onnx_test PRIVATE ${ONNXRUNTIME_LIB})
set_target_properties(onnx_test PROPERTIES BUILD_RPATH ${ONNXRUNTIME_ROOT}/lib)
