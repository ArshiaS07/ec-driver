# The programs, one source for each, and what they have in common.

find_package(asio CONFIG REQUIRED)
find_package(CLI11 CONFIG REQUIRED)

if(WIN32)
    set(system windows)
    set(manifest utf8.manifest)
else()
    set(system posix)
endif()
add_library(ec_apps STATIC drive.cpp files.cpp program.cpp terminal_${system}.cpp)
target_compile_definitions(ec_apps PRIVATE EC_VERSION="${PROJECT_VERSION}")
target_link_libraries(ec_apps PUBLIC ec::driver CLI11::CLI11 PRIVATE asio::asio ec_options)

set(programs call info monitor move plan play record sim)
foreach(name IN LISTS programs)
    add_executable(ec-${name} ${name}.cpp ${manifest})
    target_link_libraries(ec-${name} PRIVATE ec_apps ec_options)
endforeach()
target_compile_definitions(ec-record PRIVATE EC_VERSION="${PROJECT_VERSION}")
target_link_libraries(ec-record PRIVATE pl::record asio::asio)
target_link_libraries(ec-sim PRIVATE ec::sim)

if(EC_BUILD_TESTS)
    list(TRANSFORM programs APPEND ".test.cpp" OUTPUT_VARIABLE tests)
    add_executable(ec_apps_test running.cpp running_${system}.cpp ${tests} ${manifest})
    target_compile_definitions(ec_apps_test PRIVATE
        EC_PROGRAMS="${CMAKE_CURRENT_BINARY_DIR}" TESTDATA="${PROJECT_SOURCE_DIR}/testdata/")
    target_link_libraries(ec_apps_test PRIVATE
        ec::driver ec::sim pl::record asio::asio ec_options GTest::gmock_main)
    list(TRANSFORM programs PREPEND "ec-")
    add_dependencies(ec_apps_test ${programs})
    gtest_discover_tests(ec_apps_test)
endif()
