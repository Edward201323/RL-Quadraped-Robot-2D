#pragma once

#include <SFML/Graphics.hpp>

#include "render/camera.hpp"

// Draws the scrolling ground: a solid lower half, a bright surface line, and evenly
// spaced distance markers that slide past as the camera follows the robot — giving a
// clear sense of forward motion (the robot itself stays centered).
void drawGround(sf::RenderWindow& window, const Camera& camera);
