#pragma once

#include <SFML/Graphics.hpp>

#include "physics/quadruped.hpp"
#include "render/camera.hpp"

// Draws the quadruped in the white-capsule / orange-joint style of the sibling
// pendulum project: each link is a white rounded capsule with a darker inset, and
// every hip/knee is an orange joint disc. The two legs sharing each hip are drawn
// with one dimmed and behind the other to read as near/far depth in the side view.
class Robot {
public:
    void draw(sf::RenderWindow& window, const Camera& camera, const Quadruped& robot) const;

private:
    // One capsule: outer white shell + darker inset, between two world endpoints.
    void drawLink(sf::RenderWindow& window, const Camera& camera, const Vec2& a,
                  const Vec2& b, float radiusMeters, float dim) const;
    // One orange joint disc (white ring + orange fill) at a world point.
    void drawJoint(sf::RenderWindow& window, const Camera& camera, const Vec2& p,
                   float radiusMeters, float dim) const;
    // Draws a full leg (thigh + shin links, hip + knee joints) at the given dimming.
    void drawLeg(sf::RenderWindow& window, const Camera& camera, const Quadruped& robot,
                 int leg, float dim) const;
};
