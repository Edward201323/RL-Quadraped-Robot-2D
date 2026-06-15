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

    for (int leg = 0; leg < kNumLegs; ++leg) {
        // Always start from the standing stance the IK produced for this leg.
        float hipTarget = robot.standHipTarget(leg);
        float kneeTarget = robot.standKneeTarget(leg);

        if (march) {
            const float p = phase + kLegPhase[leg];
            const float side = (leg < 2) ? +1.f : -1.f;  // swing sense by torso end
            // Hip swings fore/aft; knee tucks the foot up during the swing half of the
            // cycle so it clears the ground, then extends to plant.
            hipTarget += side * strideAmp * std::sin(p);
            kneeTarget -= side * liftAmp * std::max(0.f, std::sin(p));
        }

        robot.setJointTarget(2 * leg, hipTarget);
        robot.setJointTarget(2 * leg + 1, kneeTarget);
    }
}
