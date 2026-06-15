#include "control/gait.hpp"

#include <cmath>

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;

// Per-leg phase offset for a trot: diagonal legs move together. Leg order is
// front-near(0), front-far(1), rear-near(2), rear-far(3); 0 and 3 step while 1 and 2
// are planted, then they swap.
const float kLegPhase[kNumLegs] = {0.f, kTwoPi * 0.5f, kTwoPi * 0.5f, 0.f};
}  // namespace

void Gait::update(Quadruped& robot, float dt, bool march) {
    if (march) phase += kTwoPi * frequency * dt;

    const QuadrupedConfig& cfg = robot.config();
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const float p = phase + kLegPhase[leg];

        // Hip swings fore/aft; knee flexes (lifts the foot) during the swing half of
        // the cycle so it clears the ground, then extends to plant and push.
        float hipTarget = cfg.standHipAngle;
        float kneeTarget = cfg.standKneeAngle;
        if (march) {
            hipTarget += strideAmp * std::sin(p);
            kneeTarget += liftAmp * std::max(0.f, std::sin(p));
        }

        const int hipJoint = 2 * leg;
        const int kneeJoint = 2 * leg + 1;

        const float hipTau = kpHip * (hipTarget - robot.jointAngle(hipJoint)) -
                             kdHip * robot.jointRate(hipJoint);
        const float kneeTau = kpKnee * (kneeTarget - robot.jointAngle(kneeJoint)) -
                              kdKnee * robot.jointRate(kneeJoint);

        robot.setJointTorque(hipJoint, hipTau);
        robot.setJointTorque(kneeJoint, kneeTau);
    }
}
