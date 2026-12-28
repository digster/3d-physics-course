// ===========================================================================
//  test_render.cpp — the SDL-free parts of the software renderer
// ---------------------------------------------------------------------------
//  You can't unit-test "does it look right", but you can test the facts that make
//  it look right: every triangle faces outward, and big triangles are cut down
//  before they are depth-sorted.
// ===========================================================================
#include <doctest/doctest.h>
#include "common/math/math.hpp"
#include "common/render/camera.hpp"
#include "common/render/mesh.hpp"
#include "common/render/triangle_split.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

using namespace p3d;

// Volume enclosed by a closed mesh: the sum of signed tetrahedra from the origin.
// It is positive only if the triangles are wound to face outward.
static Real signedVolume(const Mesh& m) {
    Real v = 0;
    for (int t = 0; t < m.triangleCount(); ++t) {
        const Vec3& a = m.positions[m.indices[t * 3 + 0]];
        const Vec3& b = m.positions[m.indices[t * 3 + 1]];
        const Vec3& c = m.positions[m.indices[t * 3 + 2]];
        v += dot(a, cross(b, c)) / Real(6);
    }
    return v;
}

TEST_CASE("Every primitive's triangles face outward") {
    // The renderer culls triangles that face away and lights the rest by their
    // normal. Wind one backwards and you see the far inside wall, lit from below.
    struct Case { std::string name; Mesh mesh; };
    const Case cases[] = {
        {"box",      mesh::box({1, 0.5f, 2})},
        {"sphere",   mesh::sphere(1.0f)},
        {"cylinder", mesh::cylinder(0.6f, 2.2f)},
    };
    for (const Case& c : cases) {
        CAPTURE(c.name);
        int inward = 0;
        for (int t = 0; t < c.mesh.triangleCount(); ++t) {
            const Vec3& p0 = c.mesh.positions[c.mesh.indices[t * 3 + 0]];
            const Vec3& p1 = c.mesh.positions[c.mesh.indices[t * 3 + 1]];
            const Vec3& p2 = c.mesh.positions[c.mesh.indices[t * 3 + 2]];
            const Vec3 normal = cross(p1 - p0, p2 - p0);
            if (lengthSq(normal) < 1e-12f) continue;             // sphere poles
            // These shapes are convex and centred on the origin, so "outward" is
            // simply "away from the origin".
            if (dot(normal, p0 + p1 + p2) <= 0) ++inward;
        }
        CHECK(inward == 0);
    }
}

TEST_CASE("Primitives enclose the volume they should") {
    CHECK(signedVolume(mesh::box({1, 0.5f, 2})) == doctest::Approx(8.0f));
    CHECK(signedVolume(mesh::sphere(1.0f, 48, 64)) == doctest::Approx(4.18879f).epsilon(0.01));
    CHECK(signedVolume(mesh::cylinder(0.5f, 2.0f, 96)) == doctest::Approx(1.5708f).epsilon(0.01));
}

TEST_CASE("The ground plane faces up") {
    const Mesh m = mesh::plane(4.0f, 3);
    for (int t = 0; t < m.triangleCount(); ++t) {
        const Vec3& p0 = m.positions[m.indices[t * 3 + 0]];
        const Vec3 n = cross(m.positions[m.indices[t * 3 + 1]] - p0, m.positions[m.indices[t * 3 + 2]] - p0);
        CHECK(n.y > 0);
    }
}

struct Tri { Vec3 a, b, c; };

TEST_CASE("Splitting a triangle keeps its area and facing, and bounds its edges") {
    const Vec3 a{-12, 0, -12}, b{-12, 0, 12}, c{12, 0, 12};
    const Vec3 whole = cross(b - a, c - a);
    Real area = 0, longest = 0;
    int flipped = 0;
    splitTriangle(a, b, c, 1.0f, [&](const Vec3& p, const Vec3& q, const Vec3& r) {
        const Vec3 n = cross(q - p, r - p);
        area += length(n);
        if (dot(n, whole) <= 0) ++flipped;
        longest = std::max({longest, distance(p, q), distance(q, r), distance(r, p)});
    });
    CHECK(area == doctest::Approx(length(whole)).epsilon(1e-3));
    CHECK(longest <= 1.0f);
    CHECK(flipped == 0);

    // A small triangle passes straight through, and a broken one terminates.
    int pieces = 0;
    auto count = [&](const Vec3&, const Vec3&, const Vec3&) { ++pieces; };
    splitTriangle({0,0,0}, {0.5f,0,0}, {0,0.5f,0}, 1.0f, count);
    CHECK(pieces == 1);
    const Real nan = std::numeric_limits<Real>::quiet_NaN();
    splitTriangle({nan,0,0}, {nan,0,0}, {nan,0,0}, 1.0f, count);
    CHECK(pieces == 2);
}

// What fraction of the visible points on boxes standing on a 24 m floor would the
// painter's algorithm wrongly cover with floor? For each point, find the floor piece directly
// behind it on the line of sight; that piece must sort as FARTHER than the face.
static Real fractionPaintedOver(Real maxEdge) {
    OrbitCamera cam;                              // Chapter 16's default view
    cam.target = {0, 1.5f, 0}; cam.distance = 14; cam.pitch = radians(10);
    const Mat4 view = cam.viewMatrix();
    const Vec3 eye = cam.position();
    auto depth = [&](const Tri& t) {
        return (transformPoint(view, t.a).z + transformPoint(view, t.b).z + transformPoint(view, t.c).z) / Real(3);
    };
    auto split = [&](const Mesh& m, const Vec3& at) {
        std::vector<Tri> out;
        for (int t = 0; t < m.triangleCount(); ++t)
            splitTriangle(at + m.positions[m.indices[t * 3]], at + m.positions[m.indices[t * 3 + 1]],
                          at + m.positions[m.indices[t * 3 + 2]], maxEdge,
                          [&](const Vec3& a, const Vec3& b, const Vec3& c) { out.push_back({a, b, c}); });
        return out;
    };
    auto contains = [](const Tri& t, const Vec3& p) {   // both in the plane y = 0
        auto side = [&](const Vec3& u, const Vec3& v) { return cross(v - u, p - u).y; };
        const Real s0 = side(t.a, t.b), s1 = side(t.b, t.c), s2 = side(t.c, t.a);
        return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
    };
    const std::vector<Tri> floor = split(mesh::plane(24.0f), {});

    int wrong = 0, total = 0;
    for (int gx = -4; gx <= 4; ++gx)
        for (int gz = -4; gz <= 4; ++gz)
            for (const Tri& face : split(mesh::box({0.5f, 0.5f, 0.5f}), {gx * 2.0f, 0.5f, gz * 2.0f})) {
                const Vec3 p = (face.a + face.b + face.c) / Real(3);
                if (dot(cross(face.b - face.a, face.c - face.a), eye - p) <= 0) continue;   // culled
                const Vec3 onFloor = eye + (p - eye) * (eye.y / (eye.y - p.y));
                for (const Tri& f : floor)
                    if (contains(f, onFloor)) { ++total; if (depth(f) > depth(face)) ++wrong; break; }
            }
    return Real(wrong) / Real(total);
}

TEST_CASE("A big floor no longer paints over the bodies standing on it") {
    CHECK(fractionPaintedOver(1000.0f) > 0.3f);        // unsplit: nearly half of it vanished
    CHECK(fractionPaintedOver(kMaxSortEdge) < 0.01f);  // a stray point where box meets floor
}
