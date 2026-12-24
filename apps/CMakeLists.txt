# The programs, one source for each.

find_package(asio CONFIG REQUIRED)

add_executable(ec-record record.cpp)
target_compile_definitions(ec-record PRIVATE EC_VERSION="${PROJECT_VERSION}")
target_link_libraries(ec-record PRIVATE pl::record asio::asio ec_options)

if(EC_BUILD_TESTS)
    add_executable(ec_record_test record.test.cpp)
    target_compile_definitions(ec_record_test PRIVATE
        EC_RECORD="$<TARGET_FILE:ec-record>" TESTDATA="${PROJECT_SOURCE_DIR}/testdata/")
    target_link_libraries(ec_record_test PRIVATE
        ec::protocol pl::record asio::asio ec_options GTest::gmock_main)
    add_dependencies(ec_record_test ec-record)
    gtest_discover_tests(ec_record_test)
endif()
