cmake_minimum_required(VERSION 3.10)
project(dc-microgrid-precharge C)

set(CMAKE_C_STANDARD 99)

# Include directory
include_directories(include)

# Create a library from your source code
add_library(vde_precharge src/vde_precharge_fsm.c)

# Build the example executable
add_executable(example_sim examples/example_main.c)

# Link the library to the example
target_link_libraries(example_sim vde_precharge)
