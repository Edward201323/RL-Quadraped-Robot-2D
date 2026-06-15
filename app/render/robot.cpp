#include "render/robot.hpp"

#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kStroke = 4.f;  // white shell thickness, matching the pendulum app

// Scale a colour's brightness (not its alpha) so far-side legs read as "behind"
// while still drawing fully opaque over whatever they overlap.
sf::Color dimmed(sf::Color c, float dim) {
    return sf::Color(static_cast<sf::Uint8>(c.r * dim),
                     static_cast<sf::Uint8>(c.g * dim),
                     static_cast<sf::Uint8>(c.b * dim));
}

// A capsule between two screen points: a rotated rectangle plus a disc at each end.
void capsule(sf::RenderWindow& window, sf::Vector2f a, sf::Vector2f b, float radius,
             sf::Color color) {
    const float dx = b.x - a.x, dy = b.y - a.y;
    const float len = std::sqrt(dx * dx + dy * dy);
    const float deg = std::atan2(dy, dx) * 180.f / kPi;

    sf::RectangleShape bar(sf::Vector2f(len, 2.f * radius));
    bar.setOrigin(0.f, radius);
    bar.setPosition(a);
    bar.setRotation(deg);
    bar.setFillColor(color);
    window.draw(bar);

    for (sf::Vector2f end : {a, b}) {
        sf::CircleShape cap(radius);
        cap.setOrigin(radius, radius);
        cap.setPosition(end);
        cap.setFillColor(color);
        window.draw(cap);
    }
}
}  // namespace

void Robot::drawLink(sf::RenderWindow& window, const Camera& camera, const Vec2& a,
                     const Vec2& b, float radiusMeters, float dim) const {
    const sf::Vector2f as = camera.toScreen(a);
    const sf::Vector2f bs = camera.toScreen(b);
    const float r = camera.toScreenLen(radiusMeters);
    capsule(window, as, bs, r, dimmed(sf::Color(255, 255, 255), dim));        // shell
    capsule(window, as, bs, std::max(1.f, r - kStroke),
            dimmed(sf::Color(120, 124, 132), dim));                          // inset
}

void Robot::drawJoint(sf::RenderWindow& window, const Camera& camera, const Vec2& p,
                      float radiusMeters, float dim) const {
    const sf::Vector2f s = camera.toScreen(p);
    const float r = camera.toScreenLen(radiusMeters);

    sf::CircleShape ring(r);
    ring.setOrigin(r, r);
    ring.setPosition(s);
    ring.setFillColor(dimmed(sf::Color(255, 255, 255), dim));
    window.draw(ring);

    const float ir = std::max(1.f, r - kStroke);
    sf::CircleShape core(ir);
    core.setOrigin(ir, ir);
    core.setPosition(s);
    core.setFillColor(dimmed(sf::Color(238, 150, 52), dim));  // amber joint
    window.draw(core);
}

void Robot::drawLeg(sf::RenderWindow& window, const Camera& camera, const Quadruped& robot,
                    int leg, float dim) const {
    const QuadrupedConfig& cfg = robot.config();
    const Body& thigh = robot.body(robot.thighIndex(leg));
    const Body& shin = robot.body(robot.shinIndex(leg));
    const float jointR = cfg.thighRadius * 1.15f;

    drawLink(window, camera, thigh.proximal(), thigh.distal(), cfg.thighRadius, dim);
    drawLink(window, camera, shin.proximal(), shin.distal(), cfg.shinRadius, dim);
    drawJoint(window, camera, thigh.proximal(), jointR, dim);   // hip
    drawJoint(window, camera, thigh.distal(), jointR * 0.92f, dim);  // knee
}

void Robot::draw(sf::RenderWindow& window, const Camera& camera, const Quadruped& robot) const {
    const QuadrupedConfig& cfg = robot.config();
    const float farDim = 0.62f;

    // Far legs first (front-far = 1, rear-far = 3), then the torso, then the near
    // legs on top — so each pair reads as one near and one far leg.
    drawLeg(window, camera, robot, 1, farDim);
    drawLeg(window, camera, robot, 3, farDim);

    const Body& torso = robot.body(robot.torsoIndex());
    drawLink(window, camera, torso.proximal(), torso.distal(), cfg.torsoRadius, 1.f);

    drawLeg(window, camera, robot, 0, 1.f);
    drawLeg(window, camera, robot, 2, 1.f);
}
