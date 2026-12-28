// ===========================================================================
//  test_collision.cpp — Part IV: AABBs, broadphase, narrowphase, SAT, GJK/EPA
// ---------------------------------------------------------------------------
//  The headline guarantees: the three broadphases return the SAME candidate set
//  (a fast method that disagreed with brute force would be a silent bug), and
//  GJK/EPA agrees with SAT on shapes both can handle.
// ===========================================================================
#include <doctest/doctest.h>
#include "physics/aabb.hpp"
#include "physics/broadphase.hpp"
#include "physics/narrowphase.hpp"
#include "physics/sat.hpp"
#include "physics/gjk.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <vector>

using namespace p3d;

static bool close(Real a, Real b, Real eps = 1e-3f) { return std::fabs(a - b) <= eps; }
static bool close(const Vec3& a, const Vec3& b, Real eps = 1e-3f) {
    return close(a.x, b.x, eps) && close(a.y, b.y, eps) && close(a.z, b.z, eps);
}

// Eight world-space corners of an oriented box (for GJK support tests).
static std::vector<Vec3> boxVerts(const Vec3& pos, const Quat& rot, const Vec3& half) {
    std::vector<Vec3> v;
    for (int sx=-1;sx<=1;sx+=2) for (int sy=-1;sy<=1;sy+=2) for (int sz=-1;sz<=1;sz+=2)
        v.push_back(pos + rotate(rot, {sx*half.x, sy*half.y, sz*half.z}));
    return v;
}

TEST_CASE("AABB overlap needs all three axes") {
    const AABB a{{0,0,0},{2,2,2}};
    CHECK(a.overlaps(AABB{{1,1,1},{3,3,3}}));      // clearly overlapping
    CHECK_FALSE(a.overlaps(AABB{{3,0,0},{4,2,2}})); // gap on x only → apart
    CHECK_FALSE(a.overlaps(AABB{{0,5,0},{2,6,2}})); // gap on y only → apart
}

TEST_CASE("A rotated box has a larger world AABB than its half-extents") {
    const AABB axisAligned = aabbOfBox({0,0,0}, Quat::identity(), {1,1,1});
    CHECK(close(axisAligned.extent(), Vec3{1,1,1}));
    // 45° about z: the box pokes out to sqrt(2) on x and y.
    const AABB rotated = aabbOfBox({0,0,0}, Quat::fromAxisAngle({0,0,1}, radians(45)), {1,1,1});
    CHECK(rotated.extent().x > 1.3f);
    CHECK(rotated.extent().x < 1.5f);
}

TEST_CASE("All three broadphases return the same candidate set") {
    // A random cloud of AABBs; the fast methods must agree with brute force.
    std::mt19937 rng(99);
    std::uniform_real_distribution<Real> p(-8, 8), s(0.2f, 1.0f);
    std::vector<AABB> boxes;
    for (int i = 0; i < 200; ++i) {
        const Vec3 c{p(rng), p(rng), p(rng)};
        boxes.push_back(AABB::fromCenterHalf(c, Vec3(s(rng))));
    }
    auto brute = broadphaseBrute(boxes);
    auto sweep = broadphaseSweep(boxes);
    auto grid  = broadphaseGrid(boxes, 1.5f);
    // They also agree on the ORDER (sorted by body index), which keeps the solver
    // deterministic and lets you swap one for another without changing a result.
    CHECK(sweep == brute);
    CHECK(grid  == brute);
    CHECK(brute.size() > 0);   // the test would be meaningless with no overlaps
}

TEST_CASE("Narrowphase sphere contacts") {
    Contact c;
    // Sphere–sphere: centres 1.5 apart, radii 1 → overlap 0.5, normal B→A = -x.
    REQUIRE(collideSphereSphere({0,0,0},1, {1.5f,0,0},1, c));
    CHECK(close(c.penetration, 0.5f));
    CHECK(close(c.normal, Vec3{-1,0,0}));

    // Sphere–plane floor: centre 0.3 above, r 1 → penetration 0.7, normal +y.
    REQUIRE(collideSpherePlane({0,0.3f,0},1, {0,1,0},0, c));
    CHECK(close(c.penetration, 0.7f));
    CHECK(close(c.normal, Vec3{0,1,0}));

    // Sphere–box: just outside the +x face → shallow contact, normal +x.
    REQUIRE(collideSphereBox({1.8f,0,0},1, {0,0,0}, Quat::identity(), {1,1,1}, c));
    CHECK(close(c.penetration, 0.2f));
    CHECK(close(c.normal, Vec3{1,0,0}));

    // Clearly separated → no contact.
    CHECK_FALSE(collideSphereSphere({0,0,0},1, {5,0,0},1, c));
}

TEST_CASE("SAT box-box produces a face manifold") {
    Contact m[8];
    // B stacked on A, overlapping 0.4 in y → 4-point manifold, normal B→A = -y.
    const int n = collideBoxBox({0,0,0}, Quat::identity(), {1,1,1},
                                {0,1.6f,0}, Quat::identity(), {1,1,1}, m, 8);
    CHECK(n == 4);
    CHECK(close(m[0].normal, Vec3{0,-1,0}));
    CHECK(close(m[0].penetration, 0.4f));

    // Far apart → no contacts.
    CHECK(collideBoxBox({0,0,0}, Quat::identity(), {1,1,1},
                        {5,0,0}, Quat::identity(), {1,1,1}, m, 8) == 0);
}

TEST_CASE("GJK agrees with SAT, and EPA recovers the depth") {
    const Quat I = Quat::identity();
    // Overlapping axis-aligned boxes.
    auto A = boxVerts({0,0,0}, I, {1,1,1});
    auto B = boxVerts({1.5f,0,0}, I, {1,1,1});
    CHECK(gjkIntersect(A, B));
    Penetration p = gjkEpa(A, B);
    CHECK(p.hit);
    CHECK(close(p.depth, 0.5f, 1e-2f));
    CHECK(close(p.normal, Vec3{-1,0,0}, 1e-2f));   // B→A, matching Contact

    // Separated boxes → GJK says no, EPA reports no hit.
    auto C = boxVerts({5,0,0}, I, {1,1,1});
    CHECK_FALSE(gjkIntersect(A, C));
    CHECK_FALSE(gjkEpa(A, C).hit);

    // A rotated overlap: GJK/EPA depth must match SAT's for the same pose.
    const Quat r45 = Quat::fromAxisAngle({0,1,0}, radians(45));
    auto D = boxVerts({1.6f,0,0}, r45, {1,1,1});
    Penetration pe = gjkEpa(A, D);
    Contact m[8];
    const int sn = collideBoxBox({0,0,0}, I, {1,1,1}, {1.6f,0,0}, r45, {1,1,1}, m, 8);
    REQUIRE(pe.hit);
    REQUIRE(sn > 0);
    CHECK(close(pe.depth, m[0].penetration, 2e-2f));   // same penetration depth
}

TEST_CASE("SAT keeps a full face manifold when stacked boxes are a hair off square") {
    // Two flush cubes whose orientations differ by rounding-sized angles. Several
    // of the nine edge x edge axes are then almost exactly the face normal, and
    // must not win on noise: a one-point "edge" contact here topples stacks.
    std::mt19937 rng(11);
    std::uniform_real_distribution<Real> u(-1, 1);
    int collapsed = 0;
    for (int i = 0; i < 2000; ++i) {
        const Quat qa = Quat::fromAxisAngle({u(rng), u(rng), u(rng)}, 1e-3f * u(rng));
        const Quat qb = Quat::fromAxisAngle({u(rng), u(rng), u(rng)}, 1e-3f * u(rng));
        Contact m[8];
        const int n = collideBoxBox({0,0,0}, qa, {0.5f,0.5f,0.5f},
                                    {0.01f * u(rng), 0.995f, 0.01f * u(rng)}, qb, {0.5f,0.5f,0.5f}, m, 8);
        if (n < 3) ++collapsed;
    }
    CHECK(collapsed == 0);
}

TEST_CASE("SAT edge-edge contacts lie on both boxes") {
    // A small box against a wide slab, in random poses. Whatever the contact, its
    // point has to be on (or within the overlap of) both boxes, never out in the
    // empty space between their centres.
    std::mt19937 rng(5);
    std::uniform_real_distribution<Real> u(-1, 1);
    const Vec3 slab{3, 0.3f, 3}, small{0.5f, 0.5f, 0.5f};
    auto inside = [](const Vec3& local, const Vec3& half, Real tol) {
        return std::fabs(local.x) <= half.x + tol && std::fabs(local.y) <= half.y + tol &&
               std::fabs(local.z) <= half.z + tol;
    };
    int edgeContacts = 0, stray = 0;
    for (int i = 0; i < 20000; ++i) {
        const Vec3 p{3.6f * u(rng), 0.9f * u(rng), 3.6f * u(rng)};
        const Quat q = normalize(Quat{u(rng), u(rng), u(rng), u(rng)});
        Contact m[8];
        const int n = collideBoxBox({0,0,0}, Quat::identity(), slab, p, q, small, m, 8);
        if (n != 1) continue;
        ++edgeContacts;
        const Real tol = 0.02f + m[0].penetration;
        if (!inside(m[0].point, slab, tol) ||
            !inside(rotate(conjugate(q), m[0].point - p), small, tol)) ++stray;
    }
    CHECK(edgeContacts > 100);                  // the poses really do hit edges
    CHECK(stray <= edgeContacts / 200);         // at most 0.5%, near-degenerate poses
}

TEST_CASE("Broadphases cope with a huge floor and runaway bodies") {
    // The scene every physics demo has: one enormous floor and many small bodies.
    // Plus a body that was flung absurdly far away, as happens when a sim blows up.
    std::mt19937 rng(4);
    std::uniform_real_distribution<Real> p(-20, 20), h(0, 3);
    std::vector<AABB> boxes;
    boxes.push_back(AABB::fromCenterHalf({0, -0.5f, 0}, {4000, 0.5f, 4000}));
    for (int i = 0; i < 150; ++i) boxes.push_back(AABB::fromCenterHalf({p(rng), h(rng), p(rng)}, Vec3(0.5f)));
    boxes.push_back(AABB::fromCenterHalf({1e12f, 0, -1e12f}, Vec3(0.5f)));

    const auto start = std::chrono::steady_clock::now();
    const auto grid = broadphaseGrid(boxes, 2.0f);
    const auto elapsed = std::chrono::steady_clock::now() - start;

    CHECK(grid == broadphaseBrute(boxes));
    CHECK(broadphaseSweep(boxes) == broadphaseBrute(boxes));
    // The floor covers 16 million cells. Filing it into every one took seconds and
    // gigabytes; the point of a broadphase is to be nearly free.
    CHECK(elapsed < std::chrono::milliseconds(500));
}

TEST_CASE("EPA's contact point is where the shapes actually touch") {
    // Two boxes in random overlapping poses. The point must lie on or inside both.
    std::mt19937 rng(21);
    std::uniform_real_distribution<Real> u(-1, 1);
    const Vec3 half{0.8f, 0.5f, 0.6f};
    int hits = 0, stray = 0;
    for (int i = 0; i < 5000; ++i) {
        const Quat qa = normalize(Quat{u(rng), u(rng), u(rng), u(rng)});
        const Quat qb = normalize(Quat{u(rng), u(rng), u(rng), u(rng)});
        const Vec3 pb{1.2f * u(rng), 1.2f * u(rng), 1.2f * u(rng)};
        const Penetration p = gjkEpa(boxVerts({0,0,0}, qa, half), boxVerts(pb, qb, half));
        if (!p.hit) continue;
        ++hits;
        auto inside = [&](const Vec3& local) {
            const Real tol = 1e-3f;
            return std::fabs(local.x) <= half.x + tol && std::fabs(local.y) <= half.y + tol &&
                   std::fabs(local.z) <= half.z + tol;
        };
        if (!inside(rotate(conjugate(qa), p.point)) || !inside(rotate(conjugate(qb), p.point - pb))) ++stray;
    }
    CHECK(hits > 1000);
    CHECK(stray == 0);
}

TEST_CASE("Box-plane contacts: flat, on an edge, on a tip, and deeply sunk") {
    const Vec3 half{0.5f, 0.5f, 0.5f}, up{0, 1, 0};
    Contact c[4];
    // Flat and 0.1 deep: the four bottom corners.
    REQUIRE(collideBoxPlane({0, 0.4f, 0}, Quat::identity(), half, up, 0, c) == 4);
    for (const Contact& k : c) {
        CHECK(close(k.penetration, 0.1f));
        CHECK(close(k.normal, up));
        CHECK(close(k.point.y, -0.1f));
    }
    // Balanced on an edge (45 degrees about z), then on a tip.
    const Quat onEdge = Quat::fromAxisAngle({0, 0, 1}, radians(45));
    CHECK(collideBoxPlane({0, 0.6f, 0}, onEdge, half, up, 0, c) == 2);
    const Quat onTip = Quat::fromAxisAngle({1, 0, -1}, std::acos(1 / std::sqrt(3.0f)));
    CHECK(collideBoxPlane({0, 0.8f, 0}, onTip, half, up, 0, c) == 1);
    // Hovering: nothing.
    CHECK(collideBoxPlane({0, 0.6f, 0}, Quat::identity(), half, up, 0, c) == 0);
    // Sunk so deep that all eight corners are below. We can only report four, and they
    // must be the deepest, or the box is pushed out by its top.
    REQUIRE(collideBoxPlane({0, -2, 0}, Quat::identity(), half, up, 0, c) == 4);
    for (const Contact& k : c) CHECK(close(k.penetration, 2.5f));
}

TEST_CASE("A sphere whose centre is inside a box leaves by the nearest face") {
    Contact c;
    // Centre 0.1 from the top of a wide flat box; the sides are much farther away.
    REQUIRE(collideSphereBox({0.3f, 0.4f, 0}, 0.25f, {0, 0, 0}, Quat::identity(), {2, 0.5f, 2}, c));
    CHECK(close(c.normal, Vec3{0, 1, 0}));
    CHECK(close(c.penetration, 0.35f));           // 0.1 to the face, plus the radius
    CHECK(close(c.point, Vec3{0.3f, 0.5f, 0}));

    // The same box turned on its side: the way out turns with it.
    const Quat turned = Quat::fromAxisAngle({0, 0, 1}, radians(90));
    REQUIRE(collideSphereBox(rotate(turned, {0.3f, 0.4f, 0}), 0.25f, {0, 0, 0}, turned, {2, 0.5f, 2}, c));
    CHECK(close(c.normal, rotate(turned, {0, 1, 0})));
    CHECK(close(c.penetration, 0.35f));
}
