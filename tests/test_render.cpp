// ===========================================================================
//  test_render.cpp — the SDL-free parts of the software renderer
// ---------------------------------------------------------------------------
//  You can't unit-test "does it look right", but you can test the facts that make
//  it look right: every triangle faces outward, and big triangles are cut down
//  before they are depth-sorted.
// ===========================================================================
#include <doctest/doctest.h>
#include "common/math/math.hpp"
#include "common/render/mesh.hpp"

#include <string>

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
