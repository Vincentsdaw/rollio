add_executable(rollio-device-realsense src/main.cpp)
target_link_libraries(rollio-device-realsense PRIVATE rollio-common)

# Build metadata surfaced by `rollio-device-realsense --version`:
#   * ROLLIO_VERSION    -- release semver, passed in by the Makefile
#                          (defaults to the controller crate version); falls
#                          back to a dev marker for a bare cmake invocation.
#   * ROLLIO_BUILD_TYPE -- lowercased CMAKE_BUILD_TYPE (debug / release) to
#                          match the Rust binaries' wording.
#   * ROLLIO_BUILD_TIME -- ISO-8601 UTC; injected to agree with the Rust
#                          binaries + build-provenance manifest, else the
#                          configure-time timestamp.
if(NOT DEFINED ROLLIO_VERSION OR ROLLIO_VERSION STREQUAL "")
    set(ROLLIO_VERSION "0.0.0-dev")
endif()
# When no timestamp is injected, compute one and pin it in the cache so
# reruns of `make cpp-build` (which always re-invokes cmake configure)
# don't change the compile definition and needlessly relink the binary.
# A fresh build dir gets a fresh time; an injected -DROLLIO_BUILD_TIME
# always wins. Prefer local time with a numeric offset (matches the Rust
# binaries' `--version`); fall back to CMake's UTC stamp if `date` can't
# produce one.
if(NOT DEFINED ROLLIO_BUILD_TIME OR ROLLIO_BUILD_TIME STREQUAL "")
    execute_process(
        COMMAND date "+%Y-%m-%dT%H:%M:%S%:z"
        OUTPUT_VARIABLE _rollio_build_time_now
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _rollio_date_rc
    )
    if(NOT _rollio_date_rc EQUAL 0 OR _rollio_build_time_now STREQUAL ""
       OR _rollio_build_time_now MATCHES "%:z")
        string(TIMESTAMP _rollio_build_time_now "%Y-%m-%dT%H:%M:%SZ" UTC)
    endif()
    set(ROLLIO_BUILD_TIME "${_rollio_build_time_now}"
        CACHE STRING "Rollio build timestamp (ISO-8601)" FORCE)
endif()
string(TOLOWER "${CMAKE_BUILD_TYPE}" ROLLIO_BUILD_TYPE_LC)
if(ROLLIO_BUILD_TYPE_LC STREQUAL "")
    set(ROLLIO_BUILD_TYPE_LC "unknown")
endif()
target_compile_definitions(
    rollio-device-realsense
    PRIVATE
    ROLLIO_VERSION="${ROLLIO_VERSION}"
    ROLLIO_BUILD_TYPE="${ROLLIO_BUILD_TYPE_LC}"
    ROLLIO_BUILD_TIME="${ROLLIO_BUILD_TIME}"
)

# `realsense2` is the static target produced by
# third_party/librealsense/CMakeLists.txt (BUILD_SHARED_LIBS=OFF is forced
# in cameras/CMakeLists.txt before that add_subdirectory). Linking against
# it pulls the librealsense closure in statically; the only remaining
# runtime deps are libusb-1.0 and libudev, both standard Ubuntu apt
# packages and discoverable by dpkg-shlibdeps.
target_link_libraries(rollio-device-realsense PRIVATE realsense2)
target_compile_definitions(rollio-device-realsense PRIVATE ROLLIO_HAVE_REALSENSE=1)

if(ROLLIO_BUILD_CPP_TESTS)
    # Pure offline test: does not enumerate cameras or connect to IPC.
    add_executable(rollio-realsense-timing-tests tests/timing_diagnostics.cpp)
    add_test(NAME rollio-realsense-timing-tests COMMAND rollio-realsense-timing-tests)
    add_executable(rollio-device-realsense-tests tests/runtime.cpp)
    target_link_libraries(rollio-device-realsense-tests PRIVATE rollio-common)
    target_compile_definitions(
        rollio-device-realsense-tests
        PRIVATE
        ROLLIO_DEVICE_REALSENSE_BIN="$<TARGET_FILE:rollio-device-realsense>"
    )
    add_test(NAME rollio-device-realsense-tests COMMAND rollio-device-realsense-tests)
endif()
