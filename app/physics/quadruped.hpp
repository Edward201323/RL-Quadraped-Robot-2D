#pragma once

#include <vector>

#include "physics/vec2.hpp"

// Headless planar-quadruped physics. No SFML, no rendering — the single source of
// truth for the dynamics, mirroring the cart-pole core in the sibling project so a
// future trainer and the SFML demo run identical physics.
//
// The model is a side-view (sagittal-plane) four-legged robot: a floating torso
// plus four independent two-link legs (thigh + shin), each attached to the torso by
// a motorized hip joint and bent at a motorized knee. Two legs share the front hip
// and two share the rear hip; the left/right split of each pair is purely visual
// depth (see the renderer) — physically all four legs live in the same plane.
//
// Dynamics are maximal-coordinate, impulse-based (Box2D-lite style): every link is
// a free rigid body, revolute joints and ground contacts are enforced by sequential
// impulses with Baumgarte position correction. Joint motors are exposed as torques
// (the actuators a control policy will eventually drive); gravity and Coulomb ground
// friction close the loop.
//
// Units are SI: meters, kilograms, seconds, Newtons, N*m. +x is right, +y is UP,
// gravity points down. The SFML app scales meters to pixels at draw time.

constexpr int kNumLegs = 4;
constexpr int kNumBodies = 1 + 2 * kNumLegs;  // torso + (thigh, shin) per leg
constexpr int kNumJoints = 2 * kNumLegs;      // hip + knee per leg

// One rigid body: a capsule (line segment of half-length `halfLen` along its local
// x-axis, inflated by `radius`). Pose is (position of center, angle); we cache the
// inverse mass/inertia since the solver always divides by them.
struct Body {
    Vec2 pos;            // world position of the capsule center (m)
    float angle = 0.f;   // orientation (rad), 0 = local x aligned with world +x
    Vec2 vel;            // linear velocity (m/s)
    float angVel = 0.f;  // angular velocity (rad/s)

    float invMass = 0.f;     // 1/m (0 => static/immovable)
    float invInertia = 0.f;  // 1/I about the center

    float halfLen = 0.f;  // half the capsule's straight section (m)
    float radius = 0.f;   // capsule radius (m), also the visual link thickness

    // Endpoints of the capsule's spine in world space (proximal = -x, distal = +x).
    Vec2 proximal() const { return pos - rotate({halfLen, 0.f}, angle); }
    Vec2 distal() const { return pos + rotate({halfLen, 0.f}, angle); }
};

// Revolute joint pinning a point on body A to a point on body B (the anchors must
// coincide), with an angular position-servo motor. Holds the warm-start impulse so
// resting joints stay stiff cheaply.
struct RevoluteJoint {
    int a = 0, b = 0;        // body indices
    Vec2 localAnchorA;       // anchor in A's local frame
    Vec2 localAnchorB;       // anchor in B's local frame
    Vec2 impulse;            // accumulated point-constraint impulse (warm start)
    float motorImpulse = 0.f;  // accumulated motor impulse this substep (clamp budget)
};

struct QuadrupedConfig {
    float gravity = 9.81f;  // m/s^2 (applied as -y)

    // Link geometry (capsule full length and radius) and mass.
    float torsoLength = 0.62f, torsoRadius = 0.07f, torsoMass = 7.0f;
    float thighLength = 0.30f, thighRadius = 0.045f, thighMass = 1.1f;
    float shinLength  = 0.32f, shinRadius  = 0.035f, shinMass  = 0.7f;

    // Hip attachment offset from the torso center along its local x-axis. Front legs
    // sit at +hipOffset, rear legs at -hipOffset.
    float hipOffset = 0.24f;

    // Standing stance, defined by where each foot is planted relative to its hip.
    // Front feet reach forward by +stanceReach, rear feet back by -stanceReach, and
    // all feet sit stanceDrop below the hip. This splays the legs into a low, wide
    // sawhorse base (foot well outside the hips) so the stance is statically stable
    // and a simple joint controller can hold it. The per-leg hip/knee angles are then
    // solved by inverse kinematics (see computeStance) — the bent, image-like pose.
    float stanceReach = 0.16f;  // |foot x| from its hip (m), front +, rear -
    float stanceDrop = 0.42f;   // foot depth below the hip (m)

    // Actuators are angular position servos at each joint: they drive the joint
    // toward a commanded target angle, capped by a maximum torque. This is the
    // control interface a policy gets (target angles = the action), and being solved
    // as a velocity constraint it can't pump energy the way an explicit stiff PD does.
    float motorOmega = 26.f;      // servo speed (1/s): how fast it closes angle error
    float hipMaxTorque = 220.f;   // N*m — control authority; sized to hold the stance
    float kneeMaxTorque = 180.f;  // N*m. Hips are stronger, as on real legged robots.

    // Ground at y = groundHeight; everything below is solid. Coulomb friction.
    float groundHeight = 0.f;
    float groundFriction = 1.1f;

    // Intrinsic viscous damping at every joint (N*m per rad/s of relative rotation).
    // Independent of the controller — it bleeds energy out of the leg linkage so the
    // legs settle instead of resonating like springs.
    float jointDamping = 0.8f;

    // Solver / integration.
    float maxDt = 0.05f;       // dt cap so one long frame can't explode the solver (s)
    int substeps = 8;          // integration substeps per advance()
    int iterations = 20;       // velocity-solver iterations per substep
    float baumgarte = 0.2f;    // position-correction fraction folded into velocity bias
    float slop = 0.005f;       // allowed penetration before correction kicks in (m)
    float maxCorrectionVel = 0.2f;  // cap on contact push-out speed (m/s) — no launches

    // isDone() failure thresholds: torso center too low, or tipped too far.
    float fallHeight = 0.28f;  // torso center below this => fallen (m)
    float fallTilt = 1.0f;     // |torso angle| past this => fallen (rad, ~57 deg)
};

class Quadruped {
public:
    explicit Quadruped(const QuadrupedConfig& config = QuadrupedConfig());

    // Drop the robot into its standing pose at horizontal position x, at rest, with
    // feet just touching the ground (feet placed by forward kinematics from the
    // resting joint angles, then the whole robot raised so the lowest foot sits on
    // the ground).
    void reset(float x = 0.f);

    // Control input: the target angle for each joint's position servo, persisted
    // until changed. Indexing: joint = 2*leg + (0 hip | 1 knee). The servo drives the
    // joint toward this angle within its torque limit. (This is the action a policy
    // would output.) reset() initializes every target to the standing stance.
    void setJointTarget(int joint, float angle);
    float getJointTarget(int joint) const;

    // Optional additive feedforward torque per joint (default 0), applied on top of
    // the servo — e.g. for a torque-based control experiment.
    void setJointTorque(int joint, float torque);
    float getJointTorque(int joint) const;

    // Integrate forward by dt seconds (capped at maxDt, then substepped).
    void advance(float dt);

    // Add a linear impulse to the torso center (for interactive shoves / mouse drag).
    void applyTorsoImpulse(const Vec2& impulse) {
        bodies[0].vel += bodies[0].invMass * impulse;
    }

    // --- State accessors (for rendering and, later, an observation vector) -------
    const Body& body(int i) const { return bodies[i]; }
    int bodyCount() const { return kNumBodies; }

    // Convenience indices into the body array.
    int torsoIndex() const { return 0; }
    int thighIndex(int leg) const { return 1 + 2 * leg; }
    int shinIndex(int leg) const { return 2 + 2 * leg; }

    // Torso pose / twist — the floating base a balance policy cares about most.
    Vec2 torsoPos() const { return bodies[0].pos; }
    float torsoAngle() const { return bodies[0].angle; }
    Vec2 torsoVel() const { return bodies[0].vel; }

    // Relative joint angle and rate (child relative to parent), for PD control and
    // observations. joint = 2*leg + (0 hip | 1 knee).
    float jointAngle(int joint) const;
    float jointRate(int joint) const;

    // World position of a leg's foot (the shin's distal endpoint).
    Vec2 footPos(int leg) const { return bodies[shinIndex(leg)].distal(); }
    bool footContact(int leg) const { return feetDown[leg]; }

    // Resting hip/knee target angles (relative) for a leg, solved by inverse
    // kinematics from the stance in the config. A controller holds the robot up by
    // driving the joints toward these (and perturbs them to walk).
    float standHipTarget(int leg) const { return standHip[leg]; }
    float standKneeTarget(int leg) const { return standKnee[leg]; }

    // True once the torso has fallen (too low or tipped past the tilt limit).
    bool isDone() const;

    QuadrupedConfig& config() { return cfg; }
    const QuadrupedConfig& config() const { return cfg; }

private:
    // One resolved ground-contact point (capsule endpoint vs. the ground plane).
    struct Contact {
        int body = 0;
        Vec2 point;          // world contact point
        Vec2 normal;         // surface normal (+y, points out of the ground)
        float separation = 0.f;  // negative => penetrating
        float normalImpulse = 0.f;   // warm-start accumulators
        float tangentImpulse = 0.f;
        float massNormal = 0.f, massTangent = 0.f;
        float bias = 0.f;
    };

    void initBody(Body& b, float length, float radius, float mass);
    void computeStance();               // IK the per-leg resting hip/knee angles
    void step(float h);                 // one substep
    void collectContacts();             // ground collision detection for this substep
    void applyMotorsAndGravity(float h);
    void warmStart();
    void solveJoint(RevoluteJoint& j);
    void solveMotor(RevoluteJoint& j, int jointIndex);
    void solveContact(Contact& c);

    QuadrupedConfig cfg;
    std::vector<Body> bodies;            // [0] torso, then per-leg thigh/shin
    std::vector<RevoluteJoint> joints;   // hip + knee per leg
    std::vector<Contact> contacts;       // rebuilt each substep
    float jointTarget[kNumJoints] = {};  // servo target angle per joint (rad)
    float jointTorque[kNumJoints] = {};  // optional feedforward torque per joint (N*m)
    bool feetDown[kNumLegs] = {};        // foot-in-contact flags (for rendering)
    float standHip[kNumLegs] = {};       // IK'd resting hip angle per leg (rad)
    float standKnee[kNumLegs] = {};      // IK'd resting knee angle per leg (rad)
    float curH = 0.f;                    // substep size, shared with the solver
};
