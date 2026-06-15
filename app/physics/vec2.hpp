#pragma once

#include <cmath>

// Minimal 2D vector math for the headless physics core. Header-only and SFML-free
// so the dynamics stay a standalone library (the SFML app converts to sf::Vector2f
// only at draw time). Physics convention: +x is right, +y is UP, gravity is -y.
struct Vec2 {
    float x = 0.f;
    float y = 0.f;

    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    Vec2 operator-() const { return {-x, -y}; }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
};

inline Vec2 operator*(float s, const Vec2& v) { return {v.x * s, v.y * s}; }

inline float dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }

// 2D scalar cross products (z-components of the 3D cross). cross(a,b) gives the
// signed area; cross(w, v) rotates v by the angular velocity w (omega x r).
inline float cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }
inline Vec2 cross(float w, const Vec2& v) { return {-w * v.y, w * v.x}; }

inline float length(const Vec2& v) { return std::sqrt(v.x * v.x + v.y * v.y); }

// Rotate a local-frame offset into world by an angle (radians, CCW positive).
inline Vec2 rotate(const Vec2& v, float angle) {
    const float c = std::cos(angle), s = std::sin(angle);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}
