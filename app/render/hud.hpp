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

private:
    sf::Font font;
    bool hasFont;
};
