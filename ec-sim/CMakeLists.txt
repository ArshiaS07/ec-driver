# A simulated controller with its arm, for the tests and for trying programs without a robot.

ec_add_library(sim drive.cpp)
target_link_libraries(ec_sim PUBLIC ec::protocol)
