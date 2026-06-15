#pragma once

#include <string>

#include <SFML/Graphics.hpp>

// Heads-up overlay: a rounded status panel and a faint corner controls hint, in the
// same style as the pendulum app. Loads a system monospace font at construction; if
// none is found it silently skips text (the rest of the scene still draws).
class Hud {
public:
    Hud();

    // Rounded status panel with the given (multi-line) text, top-left at (x, y).
    void drawTextBox(sf::RenderWindow& window, const std::string& text, float x, float y,
                     sf::Color outline) const;

    // Faint right-aligned controls hint in the top-right corner.
    void drawCornerHint(sf::RenderWindow& window, const std::string& text) const;

    // The loaded font, or nullptr if none was found, so other renderers (e.g. the
    // ground ruler's milestone labels) can share it without owning a second copy.
    const sf::Font* fontOrNull() const { return hasFont ? &font : nullptr; }

    // Pixels-per-logical-unit of the render surface (2.0 on a Retina viewport). Glyphs
    // are rasterised at this multiple of their on-screen size and scaled back down, so
    // text is drawn 1:1 with the backing store instead of being magnified and blurred.
    void setRenderScale(float scale) { renderScale = scale > 0.f ? scale : 1.f; }

private:
    sf::Font font;
    bool hasFont;
    float renderScale = 1.f;
};
