#pragma once

#include <SFML/Graphics.hpp>

#include "render/camera.hpp"

// Draws the scrolling ground: a solid lower half, a bright surface line, and a
// distance ruler that slides past as the camera follows the robot — giving a clear
// sense of forward motion (the robot itself stays centered). The ruler has labelled
// metre milestones (distance from the start, where the robot resets at x = 0) plus
// finer quarter-metre minor ticks. `font` may be null, in which case the milestone
// numbers are skipped and only the ticks are drawn. `renderScale` is the surface's
// pixels-per-logical-unit (2.0 on a Retina viewport); labels are rasterised at that
// multiple so they stay crisp instead of being magnified.
void drawGround(sf::RenderWindow& window, const Camera& camera, const sf::Font* font,
                float renderScale);
