# A simulated controller with its arm, for the tests and for trying programs without a robot.

find_package(asio CONFIG REQUIRED)
find_package(glaze CONFIG REQUIRED)

ec_add_library(sim answer.cpp controller.cpp drive.cpp server.cpp simulator.cpp)
target_link_libraries(ec_sim PUBLIC ec::protocol PRIVATE asio::asio glaze::glaze)
