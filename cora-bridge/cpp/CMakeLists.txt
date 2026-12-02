cmake_minimum_required(VERSION 3.22)
project(cora_bridge_shim CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# The Cora SDK is the prebuilt .deb already extracted under
# prebuilt/cora-sdk-<arch>/opt/cora (see `make prepare-cora-sdk`). build.rs
# passes -DCORA_SDK_ROOT and also exports it in the environment; the env
# fallback lets configure recover the path if CMake wipes its cache
# mid-configure (CI restores a stale build dir, and the compiler-change reset
# drops command-line -D values on the re-run). We point at the SDK include/lib
# dirs directly rather than find_package(cora), which relies on
# CMAKE_PREFIX_PATH -- a -D value lost on that same re-run.
if(NOT CORA_SDK_ROOT)
  set(CORA_SDK_ROOT "$ENV{CORA_SDK_ROOT}")
endif()
set(CORA_SDK_ROOT "${CORA_SDK_ROOT}" CACHE PATH "Extracted Cora SDK root (opt/cora)" FORCE)
if(NOT CORA_SDK_ROOT OR NOT EXISTS "${CORA_SDK_ROOT}/include")
  message(FATAL_ERROR
    "CORA_SDK_ROOT must point at the extracted Cora SDK (opt/cora); got '${CORA_SDK_ROOT}'")
endif()

add_library(cora_bridge_shim STATIC src/bridge.cpp src/idr_rpc.cpp)

# Mirrors cora::framework's INTERFACE_INCLUDE_DIRECTORIES from coraConfig.
target_include_directories(cora_bridge_shim
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CORA_SDK_ROOT}/include
        ${CORA_SDK_ROOT}/include/cora/dds/generated)

target_link_directories(cora_bridge_shim PUBLIC ${CORA_SDK_ROOT}/lib)
target_link_libraries(cora_bridge_shim
    PUBLIC cora_framework fastrtps fastcdr)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS cora_bridge_shim ARCHIVE DESTINATION lib)
