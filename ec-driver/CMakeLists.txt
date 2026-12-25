# The arm on the network: two connections, and who may do what with them. The only library with
# threads.

find_package(asio CONFIG REQUIRED)
find_package(glaze CONFIG REQUIRED)

ec_add_library(driver client.cpp connection.cpp journal.cpp monitor.cpp robot.cpp)
target_link_libraries(ec_driver PUBLIC ec::protocol PRIVATE asio::asio glaze::glaze)
if(EC_BUILD_TESTS)
    target_link_libraries(ec_driver_test PRIVATE ec::sim asio::asio)
endif()
