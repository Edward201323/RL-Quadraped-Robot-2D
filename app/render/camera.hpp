#pragma once

#include <SFML/Graphics.hpp>

#include "physics/vec2.hpp"

// Maps physics-world meters (+y up) to screen pixels (+y down). The camera tracks
// the robot horizontally so a walking robot stays centered while the ground scrolls
// past; vertical placement is fixed to a chosen ground line on screen.
struct Camera {
    float pixelsPerMeter = 320.f;
    float centerX = 0.f;       // world x shown at the horizontal center of the view
    float groundScreenY = 0.f; // pixel row where world y = 0 (the ground) is drawn
    float screenWidth = 0.f;

    sf::Vector2f toScreen(const Vec2& world) const {
        return {screenWidth * 0.5f + (world.x - centerX) * pixelsPerMeter,
                groundScreenY - world.y * pixelsPerMeter};
    }
    float toScreenLen(float meters) const { return meters * pixelsPerMeter; }
};
