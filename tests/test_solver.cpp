// ===========================================================================
//  test_solver.cpp — Part V: the contact solver and the World
// ---------------------------------------------------------------------------
//  These pin down the behaviours the whole part promises: bounces scale with
//  restitution, boxes come to rest (and sleep), stacks stay standing, friction
//  stops sliding, and an isolated collision conserves momentum.
// ===========================================================================
#include <doctest/doctest.h>
#include "physics/world.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <utility>
#include <vector>

using namespace p3d;

// Build a world with a static floor whose top surface is at y = 0.
static World floorWorld(Real floorRestitution = 0.2f, Real floorFriction = 0.6f) {
    World w;
    Collider fl = Collider::box({20, 0.5f, 20}, floorRestitution, floorFriction);
    w.add(makeBody(fl, {0, -0.5f, 0}, 0), fl);
    return w;
}

// Drop a ball and return the highest point its centre reaches after the bounce.
static Real bounceHeight(Real restitution) {
    World w = floorWorld(0.0f);
    w.sleepingEnabled = false;
    Collider bc = Collider::sphere(0.5f, restitution, 0.3f);
    const int ball = w.add(makeBody(bc, {0, 3.0f, 0}, 1.0f), bc);

    bool bounced = false;
    Real apex = 0;
    for (int i = 0; i < 700; ++i) {
        w.step(1.0f / 120.0f);
        if (w.rbs[ball].linearVelocity.y > 0.1f) bounced = true;
        if (bounced && w.rbs[ball].linearVelocity.y <= 0)
            apex = std::max(apex, w.rbs[ball].position.y);
    }
    return apex;
}

TEST_CASE("Bounce height grows with restitution") {
    const Real dead   = bounceHeight(0.0f);
    const Real bouncy = bounceHeight(0.5f);
    const Real superball = bounceHeight(0.9f);
    CHECK(dead < 0.7f);                    // e=0: basically doesn't bounce
    CHECK(bouncy > dead + 0.3f);           // e=0.5: a real bounce
    CHECK(superball > bouncy + 0.4f);      // e=0.9: much higher
    CHECK(superball < 3.0f);               // ...but never higher than it fell
}

TEST_CASE("A box comes to rest on the floor and falls asleep") {
    World w = floorWorld();
    Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.1f, 0.6f);
    const int box = w.add(makeBody(bc, {0, 1.2f, 0}, 1.0f), bc);
    for (int i = 0; i < 400; ++i) w.step(1.0f / 120.0f);
    CHECK(std::fabs(w.rbs[box].position.y - 0.5f) < 0.02f);   // resting on the surface
    CHECK(length(w.rbs[box].linearVelocity) < 0.05f);         // and still
    CHECK(w.awake[box] == 0);                                 // ...and asleep
}

TEST_CASE("A stack of boxes settles, stays standing, and sleeps") {
    // Sleeping enabled (the default): once the stack settles it freezes, which
    // is exactly how a real engine keeps piles stable and cheap (Chapter 18).
    World w = floorWorld(0.0f, 0.8f);
    Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.05f, 0.8f);
    int top = -1;
    for (int k = 0; k < 4; ++k) top = w.add(makeBody(bc, {0, 0.5f + k * 1.0f, 0}, 1.0f), bc);
    for (int i = 0; i < 600; ++i) w.step(1.0f / 120.0f);
    // The top box stays near its start height (3.5) and doesn't slide off.
    CHECK(w.rbs[top].position.y > 3.3f);              // didn't collapse
    CHECK(std::fabs(w.rbs[top].position.x) < 0.15f);  // didn't drift sideways
    CHECK(w.awake[top] == 0);                         // settled and asleep
}

TEST_CASE("Friction brings a sliding box to a stop") {
    World w = floorWorld(0.0f, 0.9f);
    w.sleepingEnabled = false;
    Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.0f, 0.9f);
    const int box = w.add(makeBody(bc, {0, 0.5f, 0}, 1.0f), bc);
    w.rbs[box].linearVelocity = {4.0f, 0, 0};
    for (int i = 0; i < 400; ++i) w.step(1.0f / 120.0f);
    CHECK(std::fabs(w.rbs[box].linearVelocity.x) < 0.2f);   // friction stopped it
}

TEST_CASE("An isolated collision conserves linear momentum") {
    // No gravity, no floor: one ball strikes another. Total momentum is fixed.
    World w;
    w.gravity = {0, 0, 0};
    w.sleepingEnabled = false;
    Collider bc = Collider::sphere(0.5f, 0.5f, 0.0f);   // frictionless so only normal impulses
    const int a = w.add(makeBody(bc, {-2, 0, 0}, 1.0f), bc);
    const int b = w.add(makeBody(bc, { 2, 0, 0}, 1.0f), bc);
    w.rbs[a].linearVelocity = {3.0f, 0, 0};             // a heads toward b

    const Vec3 p0 = w.rbs[a].linearVelocity * w.rbs[a].mass() + w.rbs[b].linearVelocity * w.rbs[b].mass();
    for (int i = 0; i < 300; ++i) w.step(1.0f / 120.0f);
    const Vec3 p1 = w.rbs[a].linearVelocity * w.rbs[a].mass() + w.rbs[b].linearVelocity * w.rbs[b].mass();
    CHECK(length(p1 - p0) < 0.05f);                     // momentum unchanged by the internal collision
    CHECK(w.rbs[b].linearVelocity.x > 0.5f);            // b was actually knocked forward
}

TEST_CASE("Tall towers stand on the solver alone, without sleeping") {
    // This is Chapter 17's scene 1, run for 20 simulated seconds. Sleeping is OFF,
    // so nothing can hide a stack that is slowly walking itself over.
    for (int boxes : {5, 7, 10}) {
        CAPTURE(boxes);
        World w = floorWorld(0.0f, 0.7f);
        w.solver.iterations = 12;
        w.sleepingEnabled = false;
        Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.0f, 0.7f);
        int top = -1;
        for (int k = 0; k < boxes; ++k) top = w.add(makeBody(bc, {0, 0.5f + k, 0}, 1.0f), bc);
        for (int i = 0; i < 2400; ++i) w.step(1.0f / 120.0f);
        CHECK(w.rbs[top].position.y > boxes - 0.5f - 0.1f);
        CHECK(std::fabs(w.rbs[top].position.x) < 0.1f);
        CHECK(std::fabs(w.rbs[top].position.z) < 0.1f);
    }
}

TEST_CASE("Tumbling onto a ledge never creates energy") {
    // Inelastic boxes dropped at random angles, many of them catching the slab's
    // rim on an edge. Total energy may only go down.
    std::mt19937 rng(3);
    std::uniform_real_distribution<Real> u(-1, 1);
    int gained = 0;
    for (int trial = 0; trial < 150; ++trial) {
        World w;
        w.sleepingEnabled = false;
        Collider slab = Collider::box({3, 0.3f, 3}, 0.0f, 0.5f);
        w.add(makeBody(slab, {0, 0, 0}, 0), slab);
        Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.0f, 0.5f);
        const int b = w.add(makeBody(bc, {3.3f * u(rng), 2, 3.3f * u(rng)}, 1.0f), bc);
        w.rbs[b].orientation = normalize(Quat{u(rng), u(rng), u(rng), u(rng)});
        auto energy = [&] { return w.rbs[b].kineticEnergy() + 9.81f * w.rbs[b].position.y; };
        const Real e0 = energy();
        Real most = e0;
        for (int i = 0; i < 120; ++i) { w.step(1.0f / 120.0f); most = std::max(most, energy()); }
        if (most > e0 * 1.02f) ++gained;
    }
    CHECK(gained == 0);
}

// Two unit cubes, one resting on the other, settled and asleep.
struct SleepingPair { World w; int lower, upper; };
static SleepingPair sleepingPair(Real friction) {
    SleepingPair s{floorWorld(0.0f, friction), 0, 0};
    Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.0f, friction);
    s.lower = s.w.add(makeBody(bc, {0, 0.5f, 0}, 1.0f), bc);
    s.upper = s.w.add(makeBody(bc, {0, 1.5f, 0}, 1.0f), bc);
    for (int i = 0; i < 240; ++i) s.w.step(1.0f / 120.0f);
    return s;
}

TEST_CASE("A sleeping pile costs the solver nothing") {
    SleepingPair s = sleepingPair(0.5f);
    REQUIRE(s.w.awakeCount() == 0);
    s.w.step(1.0f / 120.0f);
    CHECK(s.w.contacts().empty());          // nothing handed to the solver...
    CHECK(s.w.awakeCount() == 0);           // ...and the floor did not wake anyone
}

TEST_CASE("A sleeping body wakes and falls when its support goes away") {
    SUBCASE("the support is moved out from under it") {
        SleepingPair s = sleepingPair(0.5f);
        REQUIRE(s.w.awake[s.upper] == 0);
        s.w.rbs[s.lower].position = {5, 0.5f, 0};
        for (int i = 0; i < 240; ++i) s.w.step(1.0f / 120.0f);
        CHECK(std::fabs(s.w.rbs[s.upper].position.y - 0.5f) < 0.02f);
    }
    SUBCASE("the support is knocked away") {
        SleepingPair s = sleepingPair(0.05f);
        s.w.wake(s.lower);
        s.w.rbs[s.lower].linearVelocity = {4, 0, 0};
        for (int i = 0; i < 360; ++i) s.w.step(1.0f / 120.0f);
        CHECK(std::fabs(s.w.rbs[s.upper].position.y - 0.5f) < 0.02f);
    }
}

TEST_CASE("An island sleeps and wakes as one") {
    // A stack of four, asleep. Poking only the bottom box must wake all of them.
    World w = floorWorld(0.0f, 0.8f);
    Collider bc = Collider::box({0.5f, 0.5f, 0.5f}, 0.0f, 0.8f);
    std::vector<int> ids;
    for (int k = 0; k < 4; ++k) ids.push_back(w.add(makeBody(bc, {0, 0.5f + k, 0}, 1.0f), bc));
    // A bystander on the same floor. Sharing a static floor must not link islands.
    const int bystander = w.add(makeBody(bc, {8, 0.5f, 0}, 1.0f), bc);
    for (int i = 0; i < 240; ++i) w.step(1.0f / 120.0f);
    REQUIRE(w.awakeCount() == 0);

    w.wake(ids[0]);
    w.step(1.0f / 120.0f);
    for (int id : ids) CHECK(w.awake[id] == 1);
    CHECK(w.awake[bystander] == 0);

    // While any member moves, nobody in the island may nod off.
    for (int i = 0; i < 240; ++i) {
        w.step(1.0f / 120.0f);
        int awakeNow = 0;
        for (int id : ids) awakeNow += w.awake[id];
        CHECK((awakeNow == 0 || awakeNow == 4));
    }
    CHECK(w.awakeCount() == 0);             // and it all settles again
}

TEST_CASE("A falling body wakes the pile it lands on") {
    SleepingPair s = sleepingPair(0.5f);
    Collider ball = Collider::sphere(0.4f, 0.0f, 0.5f);
    s.w.add(makeBody(ball, {0, 4.0f, 0}, 1.0f), ball);
    bool pileWoke = false;
    for (int i = 0; i < 240; ++i) { s.w.step(1.0f / 120.0f); pileWoke |= (s.w.awake[s.lower] == 1); }
    CHECK(pileWoke);
}

TEST_CASE("Switching sleeping off wakes everyone") {
    SleepingPair s = sleepingPair(0.5f);
    s.w.sleepingEnabled = false;
    s.w.step(1.0f / 120.0f);
    CHECK(s.w.awakeCount() == 2);
}

TEST_CASE("Drawing blends between the last two steps") {
    World w;
    w.gravity = {0, 0, 0};
    Collider bc = Collider::box({0.5f, 0.5f, 0.5f});
    const int b = w.add(makeBody(bc, {0, 0, 0}, 1.0f), bc);
    w.rbs[b].linearVelocity = {12, 0, 0};                    // 0.1 m per step
    w.rbs[b].setAngularVelocity({0, 12, 0});                 // 0.1 rad per step
    w.step(1.0f / 120.0f);

    auto xAt = [&](Real alpha) { return transformPoint(w.renderTransform(b, alpha), {0, 0, 0}).x; };
    CHECK(xAt(0.0f) == doctest::Approx(0.0f));
    CHECK(xAt(0.5f) == doctest::Approx(0.05f));
    CHECK(xAt(1.0f) == doctest::Approx(0.1f));
    // Half the turn as well: +x has swung 0.05 rad toward -z.
    const Vec3 dir = transformDir(w.renderTransform(b, 0.5f), {1, 0, 0});
    CHECK(dir.z == doctest::Approx(-std::sin(0.05f)).epsilon(1e-3));

    // Added between steps: drawn where it is, not blended from nowhere.
    const int late = w.add(makeBody(bc, {7, 0, 0}, 1.0f), bc);
    CHECK(transformPoint(w.renderTransform(late, 0.0f), {0, 0, 0}).x == doctest::Approx(7.0f));
}

TEST_CASE("Rolling resistance stops a ball in the distance theory predicts") {
    // A ball rolling without slipping at v. Rolling resistance is a torque of up to
    // (coefficient x normal force) against the roll. Working it through for a solid
    // ball (I = 2/5 m r^2) gives a deceleration of 5/7 * coefficient * g / r.
    auto roll = [](Real coefficient, Real seconds) {
        World w = floorWorld(0.0f, 0.8f);
        w.sleepingEnabled = false;
        Collider bc = Collider::sphere(0.5f, 0.0f, 0.8f);
        bc.rollingFriction = coefficient;
        const int ball = w.add(makeBody(bc, {-8, 0.5f, 0}, 1.0f), bc);
        w.rbs[ball].linearVelocity = {1, 0, 0};
        w.rbs[ball].setAngularVelocity({0, 0, -1.0f / 0.5f});   // rolling toward +x
        for (int i = 0; i < int(seconds * 120); ++i) w.step(1.0f / 120.0f);
        return std::pair<Real, Real>{w.rbs[ball].position.x + 8, w.rbs[ball].linearVelocity.x};
    };
    const Real expected = 1.0f / (2 * (5.0f / 7.0f) * 0.01f * 9.81f / 0.5f);   // v^2 / 2a, 3.6 m
    const auto [distance, speed] = roll(0.01f, 12);
    CHECK(distance == doctest::Approx(expected).epsilon(0.1));
    CHECK(std::fabs(speed) < 0.01f);

    CHECK(roll(0.0f, 12).second > 0.95f);       // without it, a ball rolls forever
}
