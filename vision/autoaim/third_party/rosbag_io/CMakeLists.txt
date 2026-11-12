cmake_minimum_required(VERSION 3.21..4.3)
project(rosbag_io VERSION 0.1.0 LANGUAGES C CXX)

option(ROSBAG_IO_BUILD_TESTS "Build rosbag_io tests" ${PROJECT_IS_TOP_LEVEL})
option(ROSBAG_IO_BUILD_EXAMPLES "Build rosbag_io examples" ${PROJECT_IS_TOP_LEVEL})
set(ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/3rdparty_downloads"
    CACHE PATH "Directory used for downloaded rosbag_io dependencies"
)

# Keep compiler settings target-local so rosbag_io can be embedded without
# changing the language mode or architecture flags of its parent project.
set(CMAKE_COLOR_DIAGNOSTICS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(BUILD_SHARED_LIBS OFF)

# 3rdparty
include(FetchContent)
FetchContent_Declare(
    fast_cdr
    URL https://github.com/eProsima/Fast-CDR/archive/refs/tags/v2.4.0.zip
    URL_HASH SHA256=e13da776def76ad020df79acd9dc22682fe8f82d9605724c46ba4da224b34431
    SOURCE_DIR "${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/fast_cdr"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_Declare(
    zstd
    URL https://github.com/facebook/zstd/archive/10da6ba6de05e29169261fa4b68eb99239f770dd.zip
    URL_HASH SHA256=2623d3c06c0af72ab467ddc71b641946deb12e408f8af62833883f942b61c6bb
    SOURCE_DIR "${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/zstd"
    SOURCE_SUBDIR build/cmake
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_Declare(
    lz4
    URL https://github.com/lz4/lz4/archive/0774d05537f9762f838f7ab541b7765f1a729cb5.zip
    URL_HASH SHA256=b057ce75abf531cdb2aeedf3dce3aa9a336f8b22bf9e6d563b665cda483070d7
    SOURCE_DIR "${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/lz4"
    SOURCE_SUBDIR build/cmake
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_Declare(
    mcap_src
    URL https://github.com/foxglove/mcap/archive/refs/tags/releases/cpp/v2.1.3.zip
    URL_HASH SHA256=219c7a18b741647fa008c861a6b7ed3feaaa832f82d597460a0e6d6819c9daba
    SOURCE_DIR "${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/mcap"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_Declare(
    sqlite3_src
    URL https://sqlite.org/2026/sqlite-amalgamation-3530400.zip
    URL_HASH SHA3_256=628a44cfe82c66aed1ccbbe85a562d2e33ebe64b3288981ed76285612227934e
    SOURCE_DIR "${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/sqlite3"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
# Dependency tests are unrelated to rosbag_io's own test suite and can collide
# with a parent project's GoogleTest targets when embedded via add_subdirectory.
set(_ROSBAG_IO_PARENT_BUILD_TESTING "${BUILD_TESTING}")
set(BUILD_TESTING OFF)
set(ZSTD_BUILD_PROGRAMS OFF CACHE BOOL "Disable embedded zstd programs" FORCE)
set(ZSTD_BUILD_SHARED OFF CACHE BOOL "Build only the static zstd library" FORCE)
set(ZSTD_BUILD_STATIC ON CACHE BOOL "Build the static zstd library" FORCE)
set(ZSTD_BUILD_TESTS OFF CACHE BOOL "Disable embedded zstd tests" FORCE)
set(LZ4_BUILD_CLI OFF CACHE BOOL "Disable embedded lz4 command-line tool" FORCE)
FetchContent_MakeAvailable(fast_cdr zstd lz4 mcap_src sqlite3_src)
set(BUILD_TESTING "${_ROSBAG_IO_PARENT_BUILD_TESTING}")

if(ROSBAG_IO_BUILD_TESTS AND NOT TARGET GTest::gtest)
    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.18.0.zip
        URL_HASH SHA256=63b9c77751a5b8f492486005f67533fdc58682b67476fcb91650be5958d5195a
        SOURCE_DIR "${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/googletest"
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(googletest)
endif()

# SQLite3
add_library(sqlite3 STATIC
    "${sqlite3_src_SOURCE_DIR}/sqlite3.c"
)
set_target_properties(sqlite3 PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(sqlite3 PUBLIC
    "${sqlite3_src_SOURCE_DIR}"
)
target_compile_options(sqlite3 PRIVATE
    $<$<C_COMPILER_ID:MSVC>:/bigobj>
)
target_compile_definitions(sqlite3 PRIVATE
    SQLITE_THREADSAFE=1
    SQLITE_ENABLE_FTS5
    SQLITE_ENABLE_JSON1
    $<$<C_COMPILER_ID:MSVC>:_CRT_SECURE_NO_WARNINGS>
)

# add library
add_library(rosbag_io STATIC
    src/rosbag_io/rosbag_types.hpp
    src/rosbag_io/reader.hpp
    src/rosbag_io/reader.cpp
    src/rosbag_io/message_decoder.hpp
    src/rosbag_io/message_decoder.cpp
    src/rosbag_io/writer.hpp
    src/rosbag_io/writer.cpp
    src/rosbag_io/message/decoded_messages.hpp
    src/rosbag_io/message/ros1_messages.hpp
    src/rosbag_io/message/ros2_messages.hpp
    src/rosbag_io/storage/mcap_storage.cpp
    src/rosbag_io/storage/ros1_bag_reader.hpp
    src/rosbag_io/storage/ros1_bag_writer.hpp
    src/rosbag_io/storage/sqlite_storage.cpp
    src/rosbag_io/storage/sqlite_wrapper.cpp
    src/rosbag_io/serialization/common_macro.hpp
    src/rosbag_io/serialization/ros1_serialization.hpp
    src/rosbag_io/serialization/cdr_serialization.hpp
    src/rosbag_io/serialization/decoded_messages_serialization.hpp
    src/rosbag_io/serialization/ros1_messages_serialization.hpp
    src/rosbag_io/serialization/ros2_messages_serialization.hpp
    src/rosbag_io/converter/converter.cpp
    src/rosbag_io/converter/sqlite_to_mcap.cpp
    src/rosbag_io/converter/mcap_to_sqlite.cpp
    src/rosbag_io/converter/ros1_bag_to_sqlite.cpp
    src/rosbag_io/converter/ros1_bag_to_mcap.cpp
    src/rosbag_io/converter/sqlite_to_ros1_bag.cpp
    src/rosbag_io/converter/mcap_to_ros1_bag.cpp
)
set_target_properties(rosbag_io PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rosbag_io SYSTEM PUBLIC
    ${ROSBAG_IO_THIRD_PARTY_DOWNLOAD_DIR}/mcap/cpp/mcap/include
)
target_include_directories(rosbag_io PUBLIC
    src
)
target_link_libraries(rosbag_io PUBLIC
    fastcdr
    libzstd_static
    lz4_static
    sqlite3
)
target_compile_features(rosbag_io PUBLIC cxx_std_20)
# MCAP is compiled directly into rosbag_io as a static library. Its headers
# otherwise assume a DLL and mark declarations dllimport on MSVC, which causes
# unresolved external symbols when consumers link the static library.
target_compile_definitions(rosbag_io PUBLIC MCAP_PUBLIC=)
set_target_properties(rosbag_io PROPERTIES
    CXX_EXTENSIONS OFF
    LINKER_LANGUAGE CXX
)
if((CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    AND NOT EMSCRIPTEN)
    target_compile_options(rosbag_io PRIVATE -Wall -Wextra -Wpedantic)
elseif(MSVC)
    target_compile_options(rosbag_io
        PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8
        PUBLIC /bigobj
    )
    target_compile_definitions(rosbag_io PRIVATE
        _CRT_SECURE_NO_WARNINGS
    )
endif()

if(ROSBAG_IO_BUILD_EXAMPLES)
    # Examples
    add_executable(example_ros1_bag_reader examples/example_ros1_bag_reader.cpp)
    target_link_libraries(example_ros1_bag_reader PRIVATE rosbag_io)

    add_executable(example_ros1_bag_writer examples/example_ros1_bag_writer.cpp)
    target_link_libraries(example_ros1_bag_writer PRIVATE rosbag_io)

    add_executable(example_mcap_reader examples/example_mcap_reader.cpp)
    target_link_libraries(example_mcap_reader PRIVATE rosbag_io)

    add_executable(example_mcap_writer examples/example_mcap_writer.cpp)
    target_link_libraries(example_mcap_writer PRIVATE rosbag_io)

    add_executable(example_sqlite_reader examples/example_sqlite_reader.cpp)
    target_link_libraries(example_sqlite_reader PRIVATE rosbag_io)

    add_executable(example_sqlite_writer examples/example_sqlite_writer.cpp)
    target_link_libraries(example_sqlite_writer PRIVATE rosbag_io)

    add_executable(example_unified_roundtrip examples/example_unified_roundtrip.cpp)
    target_link_libraries(example_unified_roundtrip PRIVATE rosbag_io)

endif()

if(ROSBAG_IO_BUILD_TESTS)
    # Tests
    enable_testing()

    add_executable(ros1_serialization_test tests/ros1_serialization_test.cpp)
    target_link_libraries(ros1_serialization_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME ros1_serialization_test COMMAND ros1_serialization_test)

    add_executable(ros2_serialization_test tests/ros2_serialization_test.cpp)
    target_link_libraries(ros2_serialization_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME ros2_serialization_test COMMAND ros2_serialization_test)

    add_executable(cdr_serialization_test tests/cdr_serialization_test.cpp)
    target_link_libraries(cdr_serialization_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME cdr_serialization_test COMMAND cdr_serialization_test)

    add_executable(sqlite_storage_test tests/sqlite_storage_test.cpp)
    target_link_libraries(sqlite_storage_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME sqlite_storage_test COMMAND sqlite_storage_test)

    add_executable(converter_test tests/converter_test.cpp)
    target_link_libraries(converter_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME converter_test COMMAND converter_test)

    add_executable(unified_io_test tests/unified_io_test.cpp)
    target_link_libraries(unified_io_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME unified_io_test COMMAND unified_io_test)

    add_executable(message_decoder_test tests/message_decoder_test.cpp)
    target_link_libraries(message_decoder_test PRIVATE
        rosbag_io
        GTest::gtest
        GTest::gtest_main
    )
    add_test(NAME message_decoder_test COMMAND message_decoder_test)

    add_executable(rosbag_io_probe tests/rosbag_io_probe.cpp)
    target_link_libraries(rosbag_io_probe PRIVATE rosbag_io)

    # Compile representative public headers in isolation. This catches missing
    # direct includes that are commonly hidden by GCC's transitive headers but
    # fail when the same API is consumed with MSVC.
    function(rosbag_io_add_public_header_test test_name test_definition)
        add_library(${test_name} OBJECT tests/public_header_compile_test.cpp)
        target_compile_definitions(${test_name} PRIVATE ${test_definition})
        target_link_libraries(${test_name} PRIVATE rosbag_io)
    endfunction()

    rosbag_io_add_public_header_test(header_reader_compile_test TEST_READER_HEADER)
    rosbag_io_add_public_header_test(header_writer_compile_test TEST_WRITER_HEADER)
    rosbag_io_add_public_header_test(header_decoder_compile_test TEST_DECODER_HEADER)
    rosbag_io_add_public_header_test(header_converter_compile_test TEST_CONVERTER_HEADER)
    rosbag_io_add_public_header_test(header_sqlite_compile_test TEST_SQLITE_HEADER)
    rosbag_io_add_public_header_test(header_ros1_reader_compile_test TEST_ROS1_READER_HEADER)
    rosbag_io_add_public_header_test(header_ros1_writer_compile_test TEST_ROS1_WRITER_HEADER)
    rosbag_io_add_public_header_test(header_cdr_compile_test TEST_CDR_HEADER)
    rosbag_io_add_public_header_test(header_ros1_messages_compile_test TEST_ROS1_MESSAGES_HEADER)
    rosbag_io_add_public_header_test(header_ros2_messages_compile_test TEST_ROS2_MESSAGES_HEADER)

    if(ROSBAG_IO_BUILD_EXAMPLES)
        foreach(example_format IN ITEMS bag db3 mcap)
            add_test(
                NAME example_unified_roundtrip_${example_format}
                COMMAND example_unified_roundtrip
                "${CMAKE_CURRENT_BINARY_DIR}/example_roundtrip.${example_format}"
            )
        endforeach()
    endif()
endif()
