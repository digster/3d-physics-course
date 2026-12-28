// ===========================================================================
//  world.cpp — the full simulation step
// ===========================================================================
#include "world.hpp"

#include "broadphase.hpp"
#include "narrowphase.hpp"
#include "sat.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

namespace p3d {

// A stable key for a body pair (order-independent).
static uint64_t pairKey(int a, int b) {
    const uint32_t lo = static_cast<uint32_t>(a < b ? a : b);
    const uint32_t hi = static_cast<uint32_t>(a < b ? b : a);
    return (static_cast<uint64_t>(hi) << 32) | lo;
}
// ...and back again.
static int keyLow(uint64_t key)  { return static_cast<int>(key & 0xffffffffu); }
static int keyHigh(uint64_t key) { return static_cast<int>(key >> 32); }

int World::awakeCount() const {
    int n = 0;
    for (size_t i = 0; i < rbs.size(); ++i)
        if (isActive(static_cast<int>(i))) ++n;
    return n;
}

// Dispatch to the right narrowphase test based on the two collider types. Fills
// `out` with contacts whose a/b indices and B→A normal are already correct, and
// returns the count.
int World::collidePair(int i, int j, Contact out[8]) const {
    using T = Collider::Type;
    const Collider& ci = colliders[i];
    const Collider& cj = colliders[j];
    const RigidBody& bi = rbs[i];
    const RigidBody& bj = rbs[j];

    if (ci.type == T::Sphere && cj.type == T::Sphere) {
        Contact c;
        if (collideSphereSphere(bi.position, ci.radius, bj.position, cj.radius, c)) {
            c.a = i; c.b = j; out[0] = c; return 1;
        }
        return 0;
    }
    if (ci.type == T::Sphere && cj.type == T::Box) {
        Contact c;
        if (collideSphereBox(bi.position, ci.radius, bj.position, bj.orientation, cj.half, c)) {
            c.a = i; c.b = j; out[0] = c; return 1;    // sphere is A, box is B
        }
        return 0;
    }
    if (ci.type == T::Box && cj.type == T::Sphere) {
        Contact c;
        if (collideSphereBox(bj.position, cj.radius, bi.position, bi.orientation, ci.half, c)) {
            c.a = j; c.b = i; out[0] = c; return 1;    // keep sphere as A, box as B
        }
        return 0;
    }
    // Box vs box.
    Contact m[8];
    const int k = collideBoxBox(bi.position, bi.orientation, ci.half,
                                bj.position, bj.orientation, cj.half, m, 8);
    for (int c = 0; c < k; ++c) { m[c].a = i; m[c].b = j; out[c] = m[c]; }
    return k;
}

// Stages 2 and 3: broadphase, then narrowphase on every surviving pair. Sleeping
// bodies are included. We won't SOLVE their contacts, but we have to know they
// exist, or we could not notice when one disappears.
void World::findContacts() {
    found_.clear();
    std::swap(touching_, prevTouching_);
    touching_.clear();
    const int n = static_cast<int>(rbs.size());

    std::vector<AABB> boxes(n);
    for (int i = 0; i < n; ++i) boxes[i] = colliders[i].aabb(rbs[i].position, rbs[i].orientation);

    // Sweep-and-prune needs no tuning: a grid wants a cell size to match the bodies,
    // and we don't know what the scene will hold. Any of the three would give the
    // same result.
    Contact tmp[8];
    for (const BroadPair& pr : broadphaseSweep(boxes)) {
        const int i = pr.first, j = pr.second;
        if (rbs[i].isStatic() && rbs[j].isStatic()) continue;   // two walls never collide
        if (jointedPairs_.count(pairKey(i, j))) continue;       // jointed bodies don't collide

        const int k = collidePair(i, j, tmp);
        if (k == 0) continue;
        touching_.push_back(pairKey(i, j));
        found_.insert(found_.end(), tmp, tmp + k);
    }
    std::sort(touching_.begin(), touching_.end());
}

// ---------------------------------------------------------------------------
//  Islands
// ---------------------------------------------------------------------------
// Follow parent links to the root, flattening the path as we go so that the next
// lookup is nearly free.
int World::findIsland(int i) {
    while (island_[i] != i) {
        island_[i] = island_[island_[i]];
        i = island_[i];
    }
    return i;
}

// Merge two bodies' islands. Static bodies never join one: every pile in the scene
// touches the same floor, and that must not make them all one island.
void World::joinIslands(int a, int b) {
    if (a < 0 || b < 0 || rbs[a].isStatic() || rbs[b].isStatic()) return;
    island_[findIsland(a)] = findIsland(b);
}

void World::buildIslands() {
    island_.resize(rbs.size());
    for (size_t i = 0; i < island_.size(); ++i) island_[i] = static_cast<int>(i);
    for (uint64_t key : touching_) joinIslands(keyLow(key), keyHigh(key));
    for (const auto& j : joints)   joinIslands(j->bodyA, j->bodyB);
}

// Wake whatever was disturbed since last step. Two things disturb a sleeper:
//   1. It lost a contact. Its support may be gone, so it has to feel gravity again.
//      (Skip this check and boxes hang in mid-air when you pull out the one below.)
//   2. Something awake is in its island: a body landed on it, or a neighbour was
//      woken. An island is awake or asleep as a whole, never in between.
void World::wakeDisturbed(Real dt) {
    // Gravity (stage 1) skipped the sleepers, so a body woken now is handed the
    // pull it missed. Otherwise its first awake step would be weightless.
    auto wakeNow = [&](int i) {
        if (rbs[i].isStatic() || awake[i]) return;
        wake(i);
        rbs[i].linearVelocity += gravity * dt;
    };

    std::vector<uint64_t> lost;
    std::set_difference(prevTouching_.begin(), prevTouching_.end(),
                        touching_.begin(), touching_.end(), std::back_inserter(lost));
    for (uint64_t key : lost) { wakeNow(keyLow(key)); wakeNow(keyHigh(key)); }

    const int n = static_cast<int>(rbs.size());
    std::vector<char> hasAwake(n, 0);                       // indexed by island root
    for (int i = 0; i < n; ++i) if (isActive(i)) hasAwake[findIsland(i)] = 1;
    for (int i = 0; i < n; ++i) if (hasAwake[findIsland(i)]) wakeNow(i);
}

// Turn the contacts that involve an awake body into solver constraints. This is
// where a sleeping pile becomes cheap: none of its contacts get past here.
void World::buildConstraints() {
    constraints_.clear();
    for (const Contact& f : found_) {
        if (!isActive(f.a) && !isActive(f.b)) continue;
        ContactConstraint cc;
        cc.a = f.a; cc.b = f.b;
        cc.point = f.point; cc.normal = f.normal; cc.penetration = f.penetration;
        cc.restitution = combineRestitution(colliders[f.a].restitution, colliders[f.b].restitution);
        cc.friction    = combineFriction(colliders[f.a].friction, colliders[f.b].friction);
        cc.rollingFriction = combineRollingFriction(colliders[f.a].rollingFriction,
                                                    colliders[f.b].rollingFriction);
        constraints_.push_back(cc);
    }
}

// Seed each fresh contact with the impulse the nearest cached contact ended with
// last frame. Matching by proximity is crude but works: contacts barely move
// between frames on a settled stack.
void World::seedFromCache() {
    if (!solver.warmStart) return;
    for (ContactConstraint& c : constraints_) {
        auto it = cache_.find(pairKey(c.a, c.b));
        if (it == cache_.end()) continue;
        Real best = 0.04f * 0.04f;   // squared match tolerance
        const Cached* match = nullptr;
        for (const Cached& cc : it->second) {
            const Real d2 = lengthSq(cc.point - c.point);
            if (d2 < best) { best = d2; match = &cc; }
        }
        if (match) {
            c.normalImpulse = match->n;
            c.tangent1Impulse = match->t1;
            c.tangent2Impulse = match->t2;
            c.rollingImpulse = match->roll;
        }
    }
}

void World::updateCache() {
    std::unordered_map<uint64_t, std::vector<Cached>> next;
    // Sleeping pairs were not solved, so carry their impulses over untouched. When
    // the pile wakes it can pick up exactly where it left off.
    for (uint64_t key : touching_) {
        if (isActive(keyLow(key)) || isActive(keyHigh(key))) continue;
        auto it = cache_.find(key);
        if (it != cache_.end()) next[key] = std::move(it->second);
    }
    for (const ContactConstraint& c : constraints_)
        next[pairKey(c.a, c.b)].push_back(
            {c.point, c.normalImpulse, c.tangent1Impulse, c.tangent2Impulse, c.rollingImpulse});
    cache_ = std::move(next);
}

// Stage 6. Every awake body keeps a "how long have I been still?" timer, but the
// decision to sleep belongs to the ISLAND: it nods off only once its most
// restless member has been still for long enough.
void World::updateSleeping(Real dt) {
    if (!sleepingEnabled) return;
    const int n = static_cast<int>(rbs.size());

    std::vector<Real> islandRest(n, std::numeric_limits<Real>::max());   // by island root
    for (int i = 0; i < n; ++i) {
        if (!isActive(i)) continue;
        const bool still = length(rbs[i].linearVelocity) < linearSleepSpeed &&
                           length(rbs[i].angularVelocity()) < angularSleepSpeed;
        sleepTimer[i] = still ? sleepTimer[i] + dt : 0;
        Real& shortest = islandRest[findIsland(i)];
        shortest = std::min(shortest, sleepTimer[i]);
    }
    for (int i = 0; i < n; ++i) {
        if (!isActive(i) || islandRest[findIsland(i)] <= timeToSleep) continue;
        awake[i] = 0;
        rbs[i].linearVelocity = Vec3{};      // freeze it cleanly
        rbs[i].angularMomentum = Vec3{};
    }
}

Mat4 World::renderTransform(int i, Real alpha) const {
    const RigidBody& b = rbs[i];
    // A body added since the last step has no previous pose to blend from.
    if (i >= static_cast<int>(previous_.size())) return b.transform();
    const Pose& p = previous_[i];
    return translation(lerp(p.position, b.position, alpha)) *
           toMat4(slerp(p.orientation, b.orientation, alpha));
}

void World::step(Real dt) {
    const int n = static_cast<int>(rbs.size());

    // Remember where everything is now, so drawing can blend toward where it ends up.
    previous_.resize(rbs.size());
    for (int i = 0; i < n; ++i) previous_[i] = {rbs[i].position, rbs[i].orientation};

    // Sleeping may have been switched off while bodies were asleep.
    if (!sleepingEnabled)
        for (int i = 0; i < n; ++i) if (!awake[i]) wake(i);

    // 1. Gravity → velocities (awake dynamic bodies only).
    for (int i = 0; i < n; ++i)
        if (isActive(i)) rbs[i].linearVelocity += gravity * dt;

    // Jointed pairs are exempt from collision (looked up in findContacts).
    jointedPairs_.clear();
    for (const auto& j : joints)
        if (j->bodyA >= 0 && j->bodyB >= 0) jointedPairs_.insert(pairKey(j->bodyA, j->bodyB));

    // 2–3. Find contacts, then work out who is awake and what needs solving.
    findContacts();
    buildIslands();
    wakeDisturbed(dt);
    buildConstraints();

    // A joint is live if either of its bodies is. (Both ends are always in the same
    // island, so a sleeping ragdoll sleeps whole.)
    std::vector<Joint*> liveJoints;
    for (const auto& j : joints)
        if (isActive(j->bodyA) || isActive(j->bodyB)) liveJoints.push_back(j.get());

    // 4. Warm start, prepare, then iterate the impulse solve — contacts AND
    //    joints share the same loop (joints are just constraints we never clamp).
    seedFromCache();
    prepareContacts(constraints_, rbs, solver, dt);
    for (Joint* j : liveJoints) j->prepare(rbs, dt);
    if (solver.warmStart) {
        warmStartContacts(constraints_, rbs);
        for (Joint* j : liveJoints) j->warmStart(rbs);
    }
    for (int it = 0; it < solver.iterations; ++it) {
        for (Joint* j : liveJoints) j->solve(rbs);
        solveVelocities(constraints_, rbs);
    }

    // 5. Integrate positions with the freshly solved velocities.
    for (int i = 0; i < n; ++i)
        if (isActive(i)) rbs[i].integratePosition(dt);

    // 6. Cache impulses for next frame's warm start, then update sleeping.
    updateCache();
    updateSleeping(dt);
}

}  // namespace p3d
