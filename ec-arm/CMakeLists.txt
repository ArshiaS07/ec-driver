# The arm as geometry. It has never heard of a network.

find_package(Eigen3 CONFIG REQUIRED)
find_package(glaze CONFIG REQUIRED)

ec_add_library(arm arm.cpp arm_file.cpp frames_file.cpp path_file.cpp trajectory.cpp)
target_link_libraries(ec_arm PUBLIC Eigen3::Eigen PRIVATE glaze::glaze)
