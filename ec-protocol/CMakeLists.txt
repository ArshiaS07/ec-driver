# What the controller says, and what one can say to it. No sockets, no threads, no waiting.

ec_add_library(protocol state_decoder.cpp)
target_link_libraries(ec_protocol PUBLIC ec::arm)
