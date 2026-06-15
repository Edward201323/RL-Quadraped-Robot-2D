#pragma once

#include "physics/quadruped.hpp"

// A scripted placeholder controller — NOT a learned policy. It exists only so the
// graphics/physics demo does something: it commands each joint's position servo to
// hold the standing stance, and an optional "march" overlays phase-shifted sinusoids
// on those targets to cycle the legs in a trot pattern. A real walking controller is
// future work — this is exactly where an RL policy would plug in, emitting the joint
// target angles instead (just as the trained policy drove the cart in the pendulum
// project). The march is not tuned to actually travel; it shows the legs moving under
// real physics.
class Gait {
public:
    // Set every joint's servo target for this frame. `march` cycles the legs;
    // otherwise the robot just holds its standing pose.
    void update(Quadruped& robot, float dt, bool march);

    // Restart the gait phase (call on reset so motion begins from a clean cycle).
    void reset() { phase = 0.f; }

private:
    float phase = 0.f;  // gait cycle phase (rad), advanced while marching

    // March parameters.
    float frequency = 1.1f;    // gait cycles per second
    float strideAmp = 0.30f;   // hip fore/aft swing (rad)
    float liftAmp = 0.55f;     // knee flexion during the swing phase (rad)
};
