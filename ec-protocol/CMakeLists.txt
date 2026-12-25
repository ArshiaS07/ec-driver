# What the controller says, and what one can say to it. No sockets, no threads, no waiting.

find_package(glaze CONFIG REQUIRED)

ec_add_library(protocol call.cpp calls.cpp motion.cpp obstacle.cpp pose.cpp state_decoder.cpp)
target_link_libraries(ec_protocol PUBLIC ec::arm PRIVATE glaze::glaze)
