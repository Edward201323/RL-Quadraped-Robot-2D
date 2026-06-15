#include "app.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "render/ground.hpp"
#include "render/hidpi.hpp"

namespace {
// Rendering constants. The camera converts physics meters to pixels at draw time.
constexpr float kPixelsPerMeter = 320.f;
constexpr float kGroundScreenFrac = 0.80f;  // ground line as a fraction of window height
constexpr float kCameraFollow = 4.f;        // how fast the camera eases toward the robot

constexpr float kShoveImpulse = 14.f;   // N*s sideways kick from Left/Right
constexpr float kDragSpring = 90.f;     // mouse-drag spring stiffness (1/s^2)
constexpr float kDragDamp = 9.f;        // mouse-drag damping (1/s)

sf::ContextSettings makeContextSettings() {
    sf::ContextSettings settings;
    settings.antialiasingLevel = 8;
    return settings;
}
}  // namespace

App::App(int /*argc*/, char** /*argv*/)
    : window(sf::VideoMode(1200, 740), "Quadruped Walking",
             sf::Style::Titlebar | sf::Style::Close, makeContextSettings()),
      sim(),
      marching(false),
      dragging(false),
      renderScale(1.f) {
    window.setFramerateLimit(60);

    // Render at the display's native (Retina) resolution instead of letting the OS
    // upscale a point-sized surface. The GL surface grows by `backingScale`, so we
    // stretch SFML's viewport by the same factor to cover it; the view's coordinate
    // space stays the window's point size, so all drawing/mouse math is unchanged.
    float backingScale = 1.f;
#ifdef __APPLE__
    window.setActive(true);  // make the GL context current so the shim can update it
    backingScale = enableHiDpiRendering(window.getSystemHandle());
#endif
    if (backingScale > 1.f) {
        sf::View view = window.getView();
        view.setViewport({0.f, 1.f - backingScale, backingScale, backingScale});
        window.setView(view);
    }
    // Text is rasterised at this scale so glyphs stay sharp on the enlarged surface.
    renderScale = backingScale;
    hud.setRenderScale(renderScale);

    camera.pixelsPerMeter = kPixelsPerMeter;
    camera.screenWidth = static_cast<float>(window.getSize().x);
    camera.groundScreenY = static_cast<float>(window.getSize().y) * kGroundScreenFrac;
    camera.centerX = sim.torsoPos().x;

    resetRobot();
    std::printf("Quadruped physics demo. Space: march  R: reset  Left/Right: shove  "
                "Drag: pull the robot.\n");
}

void App::resetRobot() {
    sim.reset(0.f);
    gait.reset();
    marching = false;
    camera.centerX = sim.torsoPos().x;
}

// Cursor position in physics-world meters (inverse of Camera::toScreen).
Vec2 App::mouseWorld() const {
    const sf::Vector2i m = sf::Mouse::getPosition(window);
    const float wx = camera.centerX + (m.x - camera.screenWidth * 0.5f) / camera.pixelsPerMeter;
    const float wy = (camera.groundScreenY - m.y) / camera.pixelsPerMeter;
    return {wx, wy};
}

void App::run() {
    while (window.isOpen()) {
        processEvents();
        const float dt = clock.restart().asSeconds();
        update(dt);
        render();
    }
}

void App::processEvents() {
    sf::Event event;
    while (window.pollEvent(event)) {
        if (event.type == sf::Event::Closed) {
            window.close();
        } else if (event.type == sf::Event::MouseButtonPressed &&
                   event.mouseButton.button == sf::Mouse::Left) {
            dragging = true;
        } else if (event.type == sf::Event::MouseButtonReleased &&
                   event.mouseButton.button == sf::Mouse::Left) {
            dragging = false;
        } else if (event.type == sf::Event::KeyPressed) {
            switch (event.key.code) {
                case sf::Keyboard::Space: marching = !marching; break;
                case sf::Keyboard::R: resetRobot(); break;
                case sf::Keyboard::Left:
                    // Ignore shoves once the robot has fallen/flipped — only an
                    // upright robot responds to the move controls.
                    if (!sim.isDone()) sim.applyTorsoImpulse({-kShoveImpulse, 0.f});
                    break;
                case sf::Keyboard::Right:
                    if (!sim.isDone()) sim.applyTorsoImpulse({+kShoveImpulse, 0.f});
                    break;
                case sf::Keyboard::Escape: window.close(); break;
                default: break;
            }
        }
    }
}

void App::update(float dt) {
    if (dt <= 0.f) return;

    // Mouse drag: a critically-ish damped spring pulling the torso toward the cursor,
    // applied as an impulse so it rides on top of the normal dynamics.
    if (dragging) {
        const Vec2 err = mouseWorld() - sim.torsoPos();
        const float torsoMass = sim.config().torsoMass;
        const Vec2 force = err * (kDragSpring * torsoMass) -
                           sim.torsoVel() * (kDragDamp * torsoMass);
        sim.applyTorsoImpulse(force * dt);
    }

    // Controller -> torques, then step the physics by the real frame time.
    gait.update(sim, dt, marching);
    sim.advance(dt);

    // Ease the camera toward the robot so it stays centered while the ground scrolls.
    const float a = std::min(1.f, kCameraFollow * dt);
    camera.centerX += (sim.torsoPos().x - camera.centerX) * a;
}

void App::render() {
    window.clear(sf::Color(206, 210, 218));

    drawGround(window, camera, hud.fontOrNull(), renderScale);
    robot.draw(window, camera, sim);

    hud.drawTextBox(window, statusText(), 24.f, 20.f,
                    sim.isDone() ? sf::Color(225, 130, 95)     // coral when fallen
                                 : sf::Color(120, 200, 150));  // green when upright
    hud.drawCornerHint(window, controlsText());

    window.display();
}

std::string App::statusText() const {
    int feet = 0;
    for (int leg = 0; leg < kNumLegs; ++leg) feet += sim.footContact(leg) ? 1 : 0;

    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "%s\nTorso height: %4.2f m\nForward speed: %+5.2f m/s\n"
                  "Feet down: %d / %d%s",
                  marching ? "Marching" : "Standing", sim.torsoPos().y, sim.torsoVel().x,
                  feet, kNumLegs, sim.isDone() ? "\nFALLEN -- press R" : "");
    return std::string(buf);
}

std::string App::controlsText() const {
    return "Space: March / Stand\nR: Reset\nLeft/Right: Shove\nDrag: Pull the robot";
}
