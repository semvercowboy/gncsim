cmake_minimum_required(VERSION 3.16)

project(gncsim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
enable_testing()

add_library(dynamics STATIC
    lib/dynamics/dynamics.cpp
)
target_include_directories(dynamics PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/dynamics
)

add_library(nav STATIC
    lib/nav/nav.cpp
)
target_include_directories(nav PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/nav
)
target_link_libraries(nav PUBLIC dynamics)

add_library(guidance STATIC
    lib/guidance/guidance.cpp
)
target_include_directories(guidance PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/guidance
)
target_link_libraries(guidance PUBLIC nav)

add_library(sim STATIC
    lib/sim/loads.cpp
    lib/sim/scenario.cpp
    lib/sim/sim.cpp
    lib/sim/telemetry.cpp
)
target_include_directories(sim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/sim
)
target_link_libraries(sim PUBLIC
    dynamics
    guidance
    nav
    Threads::Threads
)

add_executable(gncsim
    src/main.cpp
)
target_link_libraries(gncsim PRIVATE sim)

set_target_properties(gncsim PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
)

add_executable(gncsim_tests
    tests/gncsim_tests.cpp
)
target_link_libraries(gncsim_tests PRIVATE
    dynamics
    guidance
    nav
    sim
)
add_test(NAME gncsim_tests COMMAND gncsim_tests)

if(MSVC)
    target_compile_options(dynamics PRIVATE /W4)
    target_compile_options(nav PRIVATE /W4)
    target_compile_options(guidance PRIVATE /W4)
    target_compile_options(sim PRIVATE /W4)
    target_compile_options(gncsim PRIVATE /W4)
    target_compile_options(gncsim_tests PRIVATE /W4)
else()
    target_compile_options(dynamics PRIVATE -Wall -Wextra)
    target_compile_options(nav PRIVATE -Wall -Wextra)
    target_compile_options(guidance PRIVATE -Wall -Wextra)
    target_compile_options(sim PRIVATE -Wall -Wextra)
    target_compile_options(gncsim PRIVATE -Wall -Wextra)
    target_compile_options(gncsim_tests PRIVATE -Wall -Wextra)
endif()
