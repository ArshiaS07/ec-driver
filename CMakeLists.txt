# ec-driver: drives an EC66 robot arm from a PC and records what it does.

cmake_minimum_required(VERSION 3.25)
project(ec-driver VERSION 0.1.0 LANGUAGES CXX)

# Directory scope: the targets of this repository only, also when it is a subdirectory of another project.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(EC_WARNINGS_AS_ERRORS "Treat warnings in ec-driver's own targets as errors" ${PROJECT_IS_TOP_LEVEL})
option(EC_BUILD_APPS "Build what uses the network: the driver, the simulator and the programs (needs Asio and pl-record)"
       ${PROJECT_IS_TOP_LEVEL})
option(EC_BUILD_TESTS "Build the tests (needs GoogleTest)" ${PROJECT_IS_TOP_LEVEL})
set(EC_SANITIZERS "" CACHE STRING "Sanitizers for ec-driver's own targets, e.g. address,undefined")

# Linked PRIVATE into ec-driver's own targets.
add_library(ec_options INTERFACE)
if(MSVC)
    target_compile_options(ec_options INTERFACE /utf-8 /W4 $<$<BOOL:${EC_WARNINGS_AS_ERRORS}>:/WX>)
    target_compile_definitions(ec_options INTERFACE _WIN32_WINNT=0x0A00 NOMINMAX)  # Windows 10, and no macro min()
else()
    target_compile_options(ec_options INTERFACE
        -Wall -Wextra -Wshadow -Wdouble-promotion -Wpedantic -Wconversion
        $<$<BOOL:${EC_WARNINGS_AS_ERRORS}>:-Werror>)
endif()
if(EC_SANITIZERS)
    target_compile_options(ec_options INTERFACE
        -fsanitize=${EC_SANITIZERS} -fno-sanitize-recover=all -fno-omit-frame-pointer)
    target_link_options(ec_options INTERFACE -fsanitize=${EC_SANITIZERS})
endif()

if(EC_BUILD_TESTS)
    enable_testing()
    find_package(GTest CONFIG REQUIRED)
    include(GoogleTest)
endif()

# ec_add_library(<name> <source>...): the library ec::<name>, in the folder ec-<name>. Every source has its unit test
# beside it, <source>.test.cpp, and these become one program.
function(ec_add_library name)
    add_library(ec_${name} STATIC ${ARGN})
    add_library(ec::${name} ALIAS ec_${name})
    target_include_directories(ec_${name} PUBLIC ${PROJECT_SOURCE_DIR})
    target_compile_features(ec_${name} PUBLIC cxx_std_23)
    target_link_libraries(ec_${name} PRIVATE ec_options)

    if(EC_BUILD_TESTS)
        list(TRANSFORM ARGN REPLACE "\\.cpp$" ".test.cpp" OUTPUT_VARIABLE tests)
        add_executable(ec_${name}_test ${tests})
        target_link_libraries(ec_${name}_test PRIVATE ec::${name} ec_options GTest::gmock_main)
        target_compile_definitions(ec_${name}_test PRIVATE TESTDATA="${PROJECT_SOURCE_DIR}/testdata/")
        gtest_discover_tests(ec_${name}_test)
    endif()
endfunction()

add_subdirectory(ec-arm)
add_subdirectory(ec-protocol)
if(EC_BUILD_APPS)
    add_subdirectory(ec-sim)
    add_subdirectory(ec-driver)
    add_subdirectory(external/pl-record EXCLUDE_FROM_ALL SYSTEM)
    if(MSVC)  # its flags for warnings are those of GCC, which cl refuses
        set_target_properties(pl_record_warnings PROPERTIES INTERFACE_COMPILE_OPTIONS "")
    endif()
    add_subdirectory(apps)
endif()
