#include "render/ground.hpp"

#include <cmath>
#include <cstdio>

void drawGround(sf::RenderWindow& window, const Camera& camera, const sf::Font* font,
                float renderScale) {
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

    // Distance ruler. This is a sub-metre quadruped (~0.6 m torso, ~0.8 m foot span),
    // so the realistic scale is metre milestones with quarter-metre minor ticks: one
    // body length then spans a few ticks and short travels read clearly. Marker world
    // positions are snapped to the step and stepped across the view, so they scroll
    // with the camera instead of being pinned to the window.
    const float minorStep = 0.25f;  // metres between minor ticks
    const int majorEvery = 4;       // every 4th tick (= 1 m) is a labelled milestone

    // Cover one extra metre past each edge so ticks/labels scroll in smoothly.
    const float halfSpanMeters = (W * 0.5f) / camera.pixelsPerMeter + 1.f;
    const float startX = std::floor((camera.centerX - halfSpanMeters) / minorStep) * minorStep;
    const float endX = camera.centerX + halfSpanMeters;
    for (float wx = startX; wx <= endX; wx += minorStep) {
        const long step = std::lround(wx / minorStep);
        const bool major = (step % majorEvery) == 0;
        const float sx = camera.toScreen(Vec2{wx, 0.f}).x;

        const float tickW = major ? 3.f : 2.f;
        const float tickH = major ? 22.f : 10.f;
        sf::RectangleShape tick(sf::Vector2f(tickW, tickH));
        tick.setPosition(sx - tickW * 0.5f, surfaceY);
        tick.setFillColor(major ? sf::Color(150, 156, 168) : sf::Color(100, 106, 118));
        window.draw(tick);

        // Milestone label: metres from the start (the robot resets at x = 0).
        if (major && font) {
            char buf[16];
            std::snprintf(buf, sizeof(buf), "%ld m", std::lround(wx));
            // Rasterise at the surface resolution, then scale back so the label is
            // crisp rather than a magnified bitmap (see Hud::crispText).
            const float s = renderScale > 0.f ? renderScale : 1.f;
            sf::Text label(buf, *font, static_cast<unsigned>(std::lround(13 * s)));
            label.setScale(1.f / s, 1.f / s);
            label.setFillColor(sf::Color(170, 176, 188));
            const sf::FloatRect lb = label.getLocalBounds();
            label.setPosition(std::round(sx - (lb.left + lb.width * 0.5f) / s),
                              surfaceY + tickH + 4.f);
            window.draw(label);
        }
    }
}
