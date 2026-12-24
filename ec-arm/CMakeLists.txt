# The arm as geometry. It has never heard of a network.

find_package(Eigen3 CONFIG REQUIRED)

ec_add_library(arm arm.cpp path_file.cpp trajectory.cpp)
target_link_libraries(ec_arm PUBLIC Eigen3::Eigen)
