// ===========================================================================
//  world.hpp — the whole engine, assembled: bodies + the simulation step
// ---------------------------------------------------------------------------
//  Introduced in: Chapter 16, grown through Chapter 18 (sleeping)
//
//  This is where four parts finally meet. A World owns a set of rigid bodies
//  (Part III), each with a collider (Part IV), and its step() runs the complete
//  loop:
//
//     1. apply gravity to velocities
//     2. broadphase  → candidate pairs        (Ch 12)
//     3. narrowphase → contacts               (Ch 13–15)
//        ...and group touching bodies into islands, waking any that were
//        disturbed                            (Ch 18)
//     4. warm-start + solve impulses          (Ch 16–17)
//     5. integrate positions                  (Ch 11)
//     6. put still islands to sleep           (Ch 18)
//
//  Bodies are stored as parallel arrays (rigid body, collider, awake flag) so
//  the solver can take the rigid bodies directly.
// ===========================================================================
#pragma once

#include "rigidbody.hpp"
#include "collider.hpp"
#include "solver.hpp"
#include "joint.hpp"

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace p3d {

class World {
public:
    // --- Scene ------------------------------------------------------------
    std::vector<RigidBody> rbs;         // the bodies
    std::vector<Collider>  colliders;   // one shape+material per body
    std::vector<char>      awake;       // 0 = sleeping, 1 = awake (char = simple bool);
                                        // meaningless for static bodies
    std::vector<Real>      sleepTimer;  // seconds a body has been nearly still
    std::vector<std::unique_ptr<Joint>> joints;   // bilateral constraints (Ch 19)

    // --- Tunables ---------------------------------------------------------
    Vec3 gravity{0, -9.81f, 0};
    SolverConfig solver{};
    bool sleepingEnabled{true};
    Real linearSleepSpeed{0.08f};       // below this (and angular) a body may sleep
    Real angularSleepSpeed{0.15f};
    Real timeToSleep{0.6f};

    // Add a body; returns its index. Give the RigidBody its mass/inertia to match
    // the collider first (see the makeBody helper below, used by the chapters).
    int add(const RigidBody& rb, const Collider& col) {
        rbs.push_back(rb);
        colliders.push_back(col);
        awake.push_back(1);
        sleepTimer.push_back(0);
        return static_cast<int>(rbs.size()) - 1;
    }

    // Advance the whole simulation by dt.
    void step(Real dt);

    // Wake a body, and with it (on the next step) everything it touches. Call this
    // after you poke a body from outside: a new velocity or an impulse applied to a
    // sleeping body does nothing until it is awake to feel it.
    void wake(int i) { awake[i] = 1; sleepTimer[i] = 0; }

    // Where to DRAW body i. The app steps physics at a fixed 120 Hz but draws whenever
    // the screen is ready, usually part-way between two steps. `alpha` says how far:
    // 0 = the previous step, 1 = the current one. Blending the two poses hides the
    // mismatch, which otherwise shows up as a faint stutter. This affects drawing
    // only; the physics never sees the blended pose.
    Mat4 renderTransform(int i, Real alpha) const;

    // The contacts solved this step (for drawing / stats).
    const std::vector<ContactConstraint>& contacts() const { return constraints_; }
    int awakeCount() const;

private:
    std::vector<ContactConstraint> constraints_;

    // Every body's pose at the start of the latest step, for renderTransform().
    struct Pose { Vec3 position; Quat orientation; };
    std::vector<Pose> previous_;

    // Everything the narrowphase found this step, including contacts inside
    // sleeping piles. Only the ones that matter become constraints_.
    std::vector<Contact> found_;

    // Which body pairs touch, this step and last, as sorted lists of pair keys.
    // Comparing the two is how we notice that a body has lost its support.
    std::vector<uint64_t> touching_, prevTouching_;

    // Islands: groups of moving bodies connected by contacts or joints, kept as a
    // union-find forest. island_[i] is a parent link; follow it to the root and
    // you have the island's representative body.
    std::vector<int> island_;
    int  findIsland(int i);
    void joinIslands(int a, int b);

    // Warm-start cache: for each body pair, the impulses each contact point ended
    // with last frame, so we can re-apply them as a head start this frame.
    struct Cached { Vec3 point; Real n, t1, t2; Vec3 roll; };
    std::unordered_map<uint64_t, std::vector<Cached>> cache_;

    // Body pairs connected by a joint don't collide (a hinge's door and frame
    // overlap at the pivot; letting them contact would fight the joint).
    std::unordered_set<uint64_t> jointedPairs_;

    // A body the simulation has to do work for: able to move, and not asleep.
    bool isActive(int i) const { return !rbs[i].isStatic() && awake[i]; }

    void findContacts();
    int  collidePair(int i, int j, Contact out[8]) const;
    void buildIslands();
    void wakeDisturbed(Real dt);
    void buildConstraints();
    void seedFromCache();
    void updateCache();
    void updateSleeping(Real dt);
};

// Convenience: build a RigidBody already fitted to a collider's shape at a mass.
// (Static bodies: pass mass <= 0.)
inline RigidBody makeBody(const Collider& col, const Vec3& pos, Real mass) {
    RigidBody b;
    b.position = pos;
    if (mass <= 0) { b.makeStatic(); }
    else { b.setMass(mass); b.setInertia(col.inertiaTensor(mass)); }
    return b;
}

}  // namespace p3d
