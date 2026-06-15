#pragma once

#include "physics/quadruped.hpp"

// A scripted placeholder controller — NOT a learned policy. It exists only so the
// graphics/physics demo does something believable: a PD loop holds each joint at a
// target angle (so the robot stands), and an optional "march" overlays phase-shifted
// sinusoids on those targets to cycle the legs in a trot pattern. A real walking
// controller is future work (this is where an RL policy would plug in, replacing the
// target/torque computation), exactly as the policy drove the cart in the pendulum
// project.
class Gait {
public:
    // Compute and apply a torque to every joint for this frame. `march` cycles the
    // legs; otherwise the robot just holds its standing pose.
    void update(Quadruped& robot, float dt, bool march);

    // Restart the gait phase (call on reset so motion begins from a clean cycle).
    void reset() { phase = 0.f; }

private:
    float phase = 0.f;  // gait cycle phase (rad), advanced while marching

    // PD gains per joint type. Output torque is clamped to the motor limits by the core.
    float kpHip = 260.f, kdHip = 14.f;
    float kpKnee = 180.f, kdKnee = 9.f;

    // March parameters.
    float frequency = 1.2f;    // gait cycles per second
    float strideAmp = 0.22f;   // hip fore/aft swing (rad)
    float liftAmp = 0.38f;     // knee flexion during swing (rad)
};
