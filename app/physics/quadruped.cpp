#include "physics/quadruped.hpp"

#include <algorithm>
#include <cmath>

namespace {
// Solve the 2x2 system K * x = b (used for the revolute-joint point constraint).
Vec2 solve2x2(float k11, float k12, float k21, float k22, const Vec2& b) {
    const float det = k11 * k22 - k12 * k21;
    if (std::fabs(det) < 1e-12f) return {0.f, 0.f};
    const float inv = 1.f / det;
    return {inv * (k22 * b.x - k12 * b.y), inv * (k11 * b.y - k21 * b.x)};
}
}  // namespace

Quadruped::Quadruped(const QuadrupedConfig& config) : cfg(config) {
    bodies.resize(kNumBodies);
    joints.resize(kNumJoints);

    // Mass properties never change, so set them once here.
    initBody(bodies[0], cfg.torsoLength, cfg.torsoRadius, cfg.torsoMass);
    for (int leg = 0; leg < kNumLegs; ++leg) {
        initBody(bodies[thighIndex(leg)], cfg.thighLength, cfg.thighRadius, cfg.thighMass);
        initBody(bodies[shinIndex(leg)], cfg.shinLength, cfg.shinRadius, cfg.shinMass);

        // Front legs (0,1) hang off the torso's +x end, rear legs (2,3) off the -x end.
        const float sign = (leg < 2) ? +1.f : -1.f;
        const float halfThigh = cfg.thighLength * 0.5f;
        const float halfShin = cfg.shinLength * 0.5f;

        RevoluteJoint& hip = joints[2 * leg];
        hip.a = torsoIndex();
        hip.b = thighIndex(leg);
        hip.localAnchorA = {sign * cfg.hipOffset, 0.f};  // hip point on the torso
        hip.localAnchorB = {-halfThigh, 0.f};            // thigh's proximal (top) end

        RevoluteJoint& knee = joints[2 * leg + 1];
        knee.a = thighIndex(leg);
        knee.b = shinIndex(leg);
        knee.localAnchorA = {+halfThigh, 0.f};  // thigh's distal (knee) end
        knee.localAnchorB = {-halfShin, 0.f};   // shin's proximal (knee) end
    }

    computeStance();
    reset();
}

// Capsule mass properties: treat the link as a thin rectangle (its straight section
// extended by the end caps) for the rotational inertia — close enough at this scale
// and far cheaper than the exact capsule integral.
void Quadruped::initBody(Body& b, float length, float radius, float mass) {
    b.halfLen = length * 0.5f;
    b.radius = radius;
    b.invMass = 1.f / mass;
    const float effLen = length + 2.f * radius;
    const float inertia = mass * (effLen * effLen + (2.f * radius) * (2.f * radius)) / 12.f;
    b.invInertia = 1.f / inertia;
}

// Solve each leg's resting hip/knee angles by inverse kinematics so the foot lands at
// the configured stance point relative to its hip: front feet reach forward, rear
// feet reach back, all dropped below the hip — a wide, low, statically stable base.
// The knee is bent "outward" (front knees forward, rear knees back) for a natural,
// image-like silhouette. Angles are relative to a level torso.
void Quadruped::computeStance() {
    const float L1 = cfg.thighLength, L2 = cfg.shinLength;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const float side = (leg < 2) ? +1.f : -1.f;  // front reaches +x, rear -x
        const float fx = side * cfg.stanceReach;
        const float fy = -cfg.stanceDrop;

        float d = std::sqrt(fx * fx + fy * fy);
        d = std::min(d, L1 + L2 - 1e-3f);            // keep the target reachable
        d = std::max(d, std::fabs(L1 - L2) + 1e-3f);

        float cosKnee = (d * d - L1 * L1 - L2 * L2) / (2.f * L1 * L2);
        cosKnee = std::clamp(cosKnee, -1.f, 1.f);
        // Bend sign: front knees fold forward (+), rear knees fold back (-).
        const float kneeBend = side * std::acos(cosKnee);

        const float thigh = std::atan2(fy, fx) -
                            side * std::atan2(L2 * std::sin(std::fabs(kneeBend)),
                                              L1 + L2 * std::cos(kneeBend));
        standHip[leg] = thigh;
        standKnee[leg] = kneeBend;
    }
}

// Place the whole robot in its standing pose at horizontal position x. Each leg is
// laid out by forward kinematics from its IK'd resting angles, then the torso height
// is chosen so the feet rest on the ground.
void Quadruped::reset(float x) {
    const float H = cfg.groundHeight + cfg.shinRadius + cfg.stanceDrop + 0.002f;

    Body& torso = bodies[0];
    torso.pos = {x, H};
    torso.angle = 0.f;
    torso.vel = {0.f, 0.f};
    torso.angVel = 0.f;

    for (int leg = 0; leg < kNumLegs; ++leg) {
        const float sign = (leg < 2) ? +1.f : -1.f;
        const Vec2 hip = {x + sign * cfg.hipOffset, H};
        const float thighAngle = standHip[leg];                 // torso is level
        const float shinAngle = standHip[leg] + standKnee[leg];

        Body& thigh = bodies[thighIndex(leg)];
        thigh.angle = thighAngle;
        thigh.pos = hip + rotate({cfg.thighLength * 0.5f, 0.f}, thighAngle);
        thigh.vel = {0.f, 0.f};
        thigh.angVel = 0.f;

        const Vec2 knee = hip + rotate({cfg.thighLength, 0.f}, thighAngle);

        Body& shin = bodies[shinIndex(leg)];
        shin.angle = shinAngle;
        shin.pos = knee + rotate({cfg.shinLength * 0.5f, 0.f}, shinAngle);
        shin.vel = {0.f, 0.f};
        shin.angVel = 0.f;
    }

    for (auto& j : joints) { j.impulse = {0.f, 0.f}; j.motorImpulse = 0.f; }
    for (int i = 0; i < kNumJoints; ++i) jointTorque[i] = 0.f;
    // Start every servo holding the stance pose it was just placed in.
    for (int leg = 0; leg < kNumLegs; ++leg) {
        jointTarget[2 * leg] = standHip[leg];
        jointTarget[2 * leg + 1] = standKnee[leg];
    }
    for (int i = 0; i < kNumLegs; ++i) feetDown[i] = false;
}

void Quadruped::setJointTarget(int joint, float angle) {
    if (joint >= 0 && joint < kNumJoints) jointTarget[joint] = angle;
}
float Quadruped::getJointTarget(int joint) const {
    return (joint >= 0 && joint < kNumJoints) ? jointTarget[joint] : 0.f;
}

void Quadruped::setJointTorque(int joint, float torque) {
    if (joint >= 0 && joint < kNumJoints) jointTorque[joint] = torque;
}
float Quadruped::getJointTorque(int joint) const {
    return (joint >= 0 && joint < kNumJoints) ? jointTorque[joint] : 0.f;
}

// Relative joint angle: child orientation minus parent's (hip = thigh vs. torso,
// knee = shin vs. thigh).
float Quadruped::jointAngle(int joint) const {
    const RevoluteJoint& j = joints[joint];
    return bodies[j.b].angle - bodies[j.a].angle;
}
float Quadruped::jointRate(int joint) const {
    const RevoluteJoint& j = joints[joint];
    return bodies[j.b].angVel - bodies[j.a].angVel;
}

bool Quadruped::isDone() const {
    return bodies[0].pos.y < cfg.fallHeight || std::fabs(bodies[0].angle) > cfg.fallTilt;
}

// Apply gravity to every link and each joint motor's torque to the two links it
// couples (equal and opposite, so internal torques conserve angular momentum). The
// commanded torque is clamped to the joint's motor limit first.
void Quadruped::applyMotorsAndGravity(float h) {
    for (auto& b : bodies) b.vel += Vec2{0.f, -cfg.gravity} * h;

    for (int ji = 0; ji < kNumJoints; ++ji) {
        const bool isHip = (ji % 2 == 0);
        const float maxT = isHip ? cfg.hipMaxTorque : cfg.kneeMaxTorque;
        Body& parent = bodies[joints[ji].a];
        Body& child = bodies[joints[ji].b];

        // Motor torque (clamped to the limit) plus intrinsic viscous damping that
        // opposes the joint's relative rotation — the latter keeps the legs from
        // resonating like undamped springs.
        const float relRate = child.angVel - parent.angVel;
        const float tau = std::clamp(jointTorque[ji], -maxT, maxT) - cfg.jointDamping * relRate;
        child.angVel += child.invInertia * tau * h;
        parent.angVel -= parent.invInertia * tau * h;
    }
}

// Ground collision detection for this substep: test each capsule's two spine
// endpoints against the flat ground, emitting a contact wherever the capsule surface
// dips below it. Also records which feet (shin distal ends) are planted, for the HUD.
void Quadruped::collectContacts() {
    contacts.clear();
    for (int i = 0; i < kNumLegs; ++i) feetDown[i] = false;

    for (int bi = 0; bi < kNumBodies; ++bi) {
        const Body& b = bodies[bi];
        const Vec2 ends[2] = {b.proximal(), b.distal()};
        for (int e = 0; e < 2; ++e) {
            const Vec2 end = ends[e];
            const float sep = (end.y - b.radius) - cfg.groundHeight;
            if (sep >= 0.f) continue;  // capsule cap is above the ground

            Contact c;
            c.body = bi;
            c.point = {end.x, end.y - b.radius};  // lowest point of the cap
            c.normal = {0.f, 1.f};
            c.separation = sep;

            const Vec2 r = c.point - b.pos;
            const Vec2 n = c.normal;
            const Vec2 t = {n.y, -n.x};  // tangent (along the ground, +x)
            const float rn = cross(r, n);
            const float rt = cross(r, t);
            c.massNormal = 1.f / (b.invMass + b.invInertia * rn * rn);
            c.massTangent = 1.f / (b.invMass + b.invInertia * rt * rt);
            // Baumgarte: push out only the penetration beyond the allowed slop, and
            // cap the push-out speed so a deep impact can't fling the robot upward.
            c.bias = -cfg.baumgarte * (1.f / curH) * std::min(0.f, sep + cfg.slop);
            c.bias = std::min(c.bias, cfg.maxCorrectionVel);
            contacts.push_back(c);

            // Foot-planted flag (distal end of a shin).
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (bi == shinIndex(leg) && e == 1) feetDown[leg] = true;
            }
        }
    }
}

// Re-apply last step's accumulated impulses so resting joints/contacts start the new
// substep already stiff instead of re-converging from zero each time.
void Quadruped::warmStart() {
    for (auto& j : joints) {
        Body& A = bodies[j.a];
        Body& B = bodies[j.b];
        const Vec2 ra = rotate(j.localAnchorA, A.angle);
        const Vec2 rb = rotate(j.localAnchorB, B.angle);
        A.vel -= A.invMass * j.impulse;
        A.angVel -= A.invInertia * cross(ra, j.impulse);
        B.vel += B.invMass * j.impulse;
        B.angVel += B.invInertia * cross(rb, j.impulse);
    }
    for (auto& c : contacts) {
        Body& b = bodies[c.body];
        const Vec2 t = {c.normal.y, -c.normal.x};
        const Vec2 P = c.normalImpulse * c.normal + c.tangentImpulse * t;
        const Vec2 r = c.point - b.pos;
        b.vel += b.invMass * P;
        b.angVel += b.invInertia * cross(r, P);
    }
}

// Revolute joint: drive the relative velocity of the two anchor points to zero (with
// a small Baumgarte bias closing any positional drift). Standard 2x2 impulse solve.
void Quadruped::solveJoint(RevoluteJoint& j) {
    Body& A = bodies[j.a];
    Body& B = bodies[j.b];
    const Vec2 ra = rotate(j.localAnchorA, A.angle);
    const Vec2 rb = rotate(j.localAnchorB, B.angle);

    const Vec2 dv = (B.vel + cross(B.angVel, rb)) - (A.vel + cross(A.angVel, ra));
    const Vec2 posErr = (B.pos + rb) - (A.pos + ra);
    const Vec2 bias = posErr * (cfg.baumgarte / curH);  // pull anchors back together

    // Effective-mass matrix K (symmetric).
    const float k11 = A.invMass + B.invMass + A.invInertia * ra.y * ra.y +
                      B.invInertia * rb.y * rb.y;
    const float k12 = -A.invInertia * ra.x * ra.y - B.invInertia * rb.x * rb.y;
    const float k22 = A.invMass + B.invMass + A.invInertia * ra.x * ra.x +
                      B.invInertia * rb.x * rb.x;

    const Vec2 P = solve2x2(k11, k12, k12, k22, -(dv + bias));

    A.vel -= A.invMass * P;
    A.angVel -= A.invInertia * cross(ra, P);
    B.vel += B.invMass * P;
    B.angVel += B.invInertia * cross(rb, P);
    j.impulse += P;
}

// Angular position servo: drive the joint's relative angular velocity so the joint
// angle eases toward its target (a first-order approach at rate motorOmega), with the
// total motor impulse this substep clamped to maxTorque*h. Solving it as a velocity
// constraint (rather than an explicit torque) means it can hold the stance stiffly
// without pumping energy into the legs the way a stiff explicit PD does.
void Quadruped::solveMotor(RevoluteJoint& j, int jointIndex) {
    Body& A = bodies[j.a];
    Body& B = bodies[j.b];

    const float relAngle = B.angle - A.angle;
    const float err = relAngle - jointTarget[jointIndex];
    const float desiredRate = -cfg.motorOmega * err;   // first-order servo toward target
    const float relRate = B.angVel - A.angVel;

    const float invInertiaSum = A.invInertia + B.invInertia;
    if (invInertiaSum <= 0.f) return;
    const float mEff = 1.f / invInertiaSum;
    float impulse = mEff * (desiredRate - relRate);

    // Clamp the accumulated motor impulse to the torque budget for this substep.
    const bool isHip = (jointIndex % 2 == 0);
    const float maxImpulse = (isHip ? cfg.hipMaxTorque : cfg.kneeMaxTorque) * curH;
    const float old = j.motorImpulse;
    j.motorImpulse = std::clamp(old + impulse, -maxImpulse, maxImpulse);
    impulse = j.motorImpulse - old;

    B.angVel += B.invInertia * impulse;
    A.angVel -= A.invInertia * impulse;
}

// Ground contact: a non-penetration normal impulse (clamped >= 0) plus a Coulomb
// friction impulse along the ground, clamped to mu * normalImpulse. The ground is
// static, so only the one body's velocity is affected.
void Quadruped::solveContact(Contact& c) {
    Body& b = bodies[c.body];
    const Vec2 n = c.normal;
    const Vec2 t = {n.y, -n.x};
    const Vec2 r = c.point - b.pos;

    // Normal impulse (accumulated, clamped to be non-negative).
    {
        const Vec2 dv = b.vel + cross(b.angVel, r);
        const float vn = dot(dv, n);
        float dPn = c.massNormal * (-vn + c.bias);
        const float newImpulse = std::max(c.normalImpulse + dPn, 0.f);
        dPn = newImpulse - c.normalImpulse;
        c.normalImpulse = newImpulse;
        const Vec2 P = dPn * n;
        b.vel += b.invMass * P;
        b.angVel += b.invInertia * cross(r, P);
    }
    // Friction impulse (accumulated, clamped to the friction cone).
    {
        const Vec2 dv = b.vel + cross(b.angVel, r);
        const float vt = dot(dv, t);
        float dPt = c.massTangent * (-vt);
        const float maxPt = cfg.groundFriction * c.normalImpulse;
        const float newImpulse = std::clamp(c.tangentImpulse + dPt, -maxPt, maxPt);
        dPt = newImpulse - c.tangentImpulse;
        c.tangentImpulse = newImpulse;
        const Vec2 P = dPt * t;
        b.vel += b.invMass * P;
        b.angVel += b.invInertia * cross(r, P);
    }
}

// One integration substep: integrate forces, detect contacts, warm start, run the
// sequential-impulse velocity solver, then integrate the new velocities into poses.
void Quadruped::step(float h) {
    curH = h;
    applyMotorsAndGravity(h);
    collectContacts();
    for (auto& j : joints) j.motorImpulse = 0.f;  // fresh torque budget per substep
    warmStart();

    for (int it = 0; it < cfg.iterations; ++it) {
        for (int ji = 0; ji < kNumJoints; ++ji) {
            solveJoint(joints[ji]);
            solveMotor(joints[ji], ji);
        }
        for (auto& c : contacts) solveContact(c);
    }

    for (auto& b : bodies) {
        b.pos += b.vel * h;
        b.angle += b.angVel * h;
    }
}

void Quadruped::advance(float dt) {
    if (dt > cfg.maxDt) dt = cfg.maxDt;
    if (dt <= 0.f) return;
    const float h = dt / cfg.substeps;
    for (int i = 0; i < cfg.substeps; ++i) step(h);
}
