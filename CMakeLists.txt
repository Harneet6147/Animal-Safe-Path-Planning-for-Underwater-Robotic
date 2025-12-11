cmake_minimum_required(VERSION 3.14)
project(AnimalSafePlannerInteractive VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find OpenCV (for visualization)
find_package(OpenCV REQUIRED)

include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
)

# Interactive planner executable
set(INTERACTIVE_SOURCES
    src/main_interactive.cpp
    src/environment.cpp
    src/planner.cpp
    src/visualizer.cpp
    src/interactive_planner.cpp
)

add_executable(InteractivePlanner ${INTERACTIVE_SOURCES})

target_link_libraries(InteractivePlanner 
    ${OpenCV_LIBS}
)

# Optional: Keep the demo executable too
set(DEMO_SOURCES
    src/main.cpp
    src/environment.cpp
    src/planner.cpp
    src/visualizer.cpp
)

add_executable(DemoPlanner ${DEMO_SOURCES})

target_link_libraries(DemoPlanner 
    ${OpenCV_LIBS}
)

install(TARGETS InteractivePlanner DemoPlanner DESTINATION bin)