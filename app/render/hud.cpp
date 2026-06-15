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

// Build an sf::Text that stays crisp under a scaled-up render surface: rasterise the
// glyphs at `baseSize * scale` pixels, then shrink the text by 1/scale so it occupies
// `baseSize` logical pixels on screen but is drawn at the surface's native resolution.
sf::Text crispText(const std::string& s, const sf::Font& font, unsigned baseSize, float scale) {
    sf::Text t(s, font, static_cast<unsigned>(std::lround(baseSize * scale)));
    t.setScale(1.f / scale, 1.f / scale);
    return t;
}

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

    sf::Text label = crispText(text, font, 16, renderScale);
    label.setFillColor(sf::Color(235, 238, 245));
    // getLocalBounds() is in rasterised glyph pixels; divide by the scale to get the
    // on-screen (logical) size the panel must wrap.
    const sf::FloatRect b = label.getLocalBounds();
    const float bw = b.width / renderScale, bh = b.height / renderScale, bt = b.top / renderScale;
    const float padX = 14.f, padY = 12.f;
    const float w = bw + 2.f * padX;
    const float h = bh + 2.f * padY + bt;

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
    sf::Text label = crispText(text, font, 14, renderScale);
    label.setFillColor(sf::Color(180, 184, 192, 200));
    const float bw = label.getLocalBounds().width / renderScale;
    const float margin = 18.f;
    label.setPosition(static_cast<float>(window.getSize().x) - bw - margin, margin);
    window.draw(label);
}
