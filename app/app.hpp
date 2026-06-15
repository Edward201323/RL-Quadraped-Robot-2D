#pragma once

#include <string>

#include <SFML/Graphics.hpp>

#include "control/gait.hpp"
#include "physics/quadruped.hpp"
#include "render/camera.hpp"
#include "render/hud.hpp"
#include "render/robot.hpp"

// Owns the window, the headless physics sim, the renderers, and the demo controller,
// and runs the main loop. Mirrors the structure of the pendulum app: the App wires a
// controller to the sim each frame, steps the physics by the real frame time, then
// draws the new state.
class App {
public:
    App(int argc, char** argv);
    void run();

private:
    void processEvents();
    void update(float dt);
    void render();

    void resetRobot();              // drop the robot back into its standing pose
    Vec2 mouseWorld() const;        // cursor position in physics-world meters
    std::string statusText() const;
    std::string controlsText() const;

    sf::RenderWindow window;
    sf::Clock clock;

    Quadruped sim;
    Robot robot;       // renderer
    Hud hud;
    Gait gait;         // scripted placeholder controller
    Camera camera;

    bool marching;     // Space toggles the leg-cycling demo
    bool dragging;     // left mouse button held => spring-drag the torso
    float renderScale; // surface pixels per logical unit (2.0 on a Retina viewport)
};
