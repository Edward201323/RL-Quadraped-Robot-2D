#include "render/ground.hpp"

#include <cmath>

void drawGround(sf::RenderWindow& window, const Camera& camera) {
    const float W = static_cast<float>(window.getSize().x);
    const float H = static_cast<float>(window.getSize().y);
    const float surfaceY = camera.groundScreenY;

    // Solid ground fill below the surface line.
    sf::RectangleShape soil(sf::Vector2f(W, std::max(0.f, H - surfaceY)));
    soil.setPosition(0.f, surfaceY);
    soil.setFillColor(sf::Color(70, 74, 82));
    window.draw(soil);

    // Bright surface line.
    sf::RectangleShape line(sf::Vector2f(W, 3.f));
    line.setPosition(0.f, surfaceY - 1.5f);
    line.setFillColor(sf::Color(150, 156, 168));
    window.draw(line);

    // Distance markers every metre. World x of the leftmost marker just off-screen,
    // snapped to a whole metre, then stepped across the view — so they scroll with
    // the camera instead of being pinned to the window.
    const float spacing = 1.f;  // metres between markers
    const float halfSpanMeters = (W * 0.5f) / camera.pixelsPerMeter + spacing;
    const float startX = std::floor(camera.centerX - halfSpanMeters);
    const float endX = camera.centerX + halfSpanMeters;
    for (float wx = startX; wx <= endX; wx += spacing) {
        const float sx = camera.toScreen(Vec2{wx, 0.f}).x;
        sf::RectangleShape tick(sf::Vector2f(2.f, 14.f));
        tick.setPosition(sx - 1.f, surfaceY);
        tick.setFillColor(sf::Color(110, 116, 128));
        window.draw(tick);
    }
}
