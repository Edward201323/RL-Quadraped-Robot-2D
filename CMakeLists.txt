cmake_minimum_required(VERSION 3.14)
project(QuadrupedRL CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(BUILD_APP "Build the SFML visual app" ON)

# --- Shared headless physics core (no SFML) -------------------------------
# Single source of truth for the dynamics: the SFML app links it now, and a future
# Python trainer can link the same library so the demo and training run identical
# physics (exactly as cartpole_core does in the pendulum project).
add_library(quadruped_core STATIC app/physics/quadruped.cpp)
target_include_directories(quadruped_core PUBLIC app)
set_target_properties(quadruped_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- SFML visualizer ------------------------------------------------------
if(BUILD_APP)
    find_package(SFML 2 REQUIRED COMPONENTS graphics window system)
    add_executable(QuadrupedRL
        app/main.cpp
        app/app.cpp
        app/control/gait.cpp
        app/render/ground.cpp
        app/render/robot.cpp
        app/render/hud.cpp
    )
    target_include_directories(QuadrupedRL PRIVATE app)
    target_link_libraries(QuadrupedRL PRIVATE quadruped_core sfml-graphics sfml-window sfml-system)
endif()
