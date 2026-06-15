#include "render/hud.hpp"

#include <cmath>

namespace {
// Candidate system fonts, in preference order (monospace first so columns align).
const char* kFontPaths[] = {
    "/System/Library/Fonts/Menlo.ttc",
    "/System/Library/Fonts/SFNSMono.ttf",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/System/Library/Fonts/Helvetica.ttc",
};

// A w x h rounded rectangle (origin at its top-left) as a convex polygon.
sf::ConvexShape roundedRect(float w, float h, float r) {
    const int cps = 6;  // points per corner
    const float pi = 3.14159265358979323846f;
    const float cx[4] = {w - r, w - r, r, r};
    const float cy[4] = {r, h - r, h - r, r};
    const float a0[4] = {-90.f, 0.f, 90.f, 180.f};
    sf::ConvexShape s;
    s.setPointCount(cps * 4);
    int idx = 0;
    for (int c = 0; c < 4; ++c) {
        for (int i = 0; i < cps; ++i) {
            const float a = (a0[c] + 90.f * i / (cps - 1)) * pi / 180.f;
            s.setPoint(idx++, sf::Vector2f(cx[c] + r * std::cos(a), cy[c] + r * std::sin(a)));
        }
    }
    return s;
}
}  // namespace

Hud::Hud() : hasFont(false) {
    for (const char* path : kFontPaths) {
        if (font.loadFromFile(path)) {
            hasFont = true;
            break;
        }
    }
}

void Hud::drawTextBox(sf::RenderWindow& window, const std::string& text, float x, float y,
                      sf::Color outline) const {
    if (!hasFont) return;

    sf::Text label(text, font, 16);
    label.setFillColor(sf::Color(235, 238, 245));
    const sf::FloatRect b = label.getLocalBounds();
    const float padX = 14.f, padY = 12.f;
    const float w = b.width + 2.f * padX;
    const float h = b.height + 2.f * padY + b.top;

    sf::ConvexShape panel = roundedRect(w, h, 10.f);
    panel.setPosition(x, y);
    panel.setFillColor(sf::Color(40, 43, 50, 220));
    panel.setOutlineThickness(2.f);
    panel.setOutlineColor(outline);
    window.draw(panel);

    label.setPosition(x + padX, y + padY);
    window.draw(label);
}

void Hud::drawCornerHint(sf::RenderWindow& window, const std::string& text) const {
    if (!hasFont) return;
    sf::Text label(text, font, 14);
    label.setFillColor(sf::Color(180, 184, 192, 200));
    const sf::FloatRect b = label.getLocalBounds();
    const float margin = 18.f;
    label.setPosition(static_cast<float>(window.getSize().x) - b.width - margin, margin);
    window.draw(label);
}
