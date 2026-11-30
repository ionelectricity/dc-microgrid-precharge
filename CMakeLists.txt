cmake_minimum_required(VERSION 3.10)
project(dc-microgrid-precharge C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Warnings (host builds with GCC or Clang)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -pedantic)
endif()

# Include directory
include_directories(include)

# Create a library from your source code
add_library(vde_precharge src/vde_precharge_fsm.c src/vde_droop.c)

# Build the example executable
add_executable(example_sim examples/example_main.c)

# Link the library to the example
target_link_libraries(example_sim vde_precharge)

# Host unit tests (run with: ctest --test-dir build --output-on-failure)
enable_testing()

add_executable(test_fsm tests/test_fsm.c)
target_link_libraries(test_fsm vde_precharge)
add_test(NAME fsm COMMAND test_fsm)

add_executable(test_droop tests/test_droop.c)
target_link_libraries(test_droop vde_precharge)
add_test(NAME droop COMMAND test_droop)
