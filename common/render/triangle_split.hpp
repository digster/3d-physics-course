// ===========================================================================
//  triangle_split.hpp — cutting big triangles down before we depth-sort them
// ---------------------------------------------------------------------------
//  Introduced in: Chapter 4 (Camera & Projection), needed from Chapter 16 on
//
//  Our renderer decides what covers what with the PAINTER'S ALGORITHM: sort every
//  triangle by its average depth, then paint far to near. One depth per triangle
//  is a fair summary of a small triangle and a terrible one of a big triangle.
//  Picture a ball standing at the back of a 24 m floor. The floor is one triangle
//  stretching from your feet to the horizon, so its AVERAGE depth is somewhere in
//  the middle, nearer than the ball. The floor is painted last, over the ball, and
//  the ball vanishes.
//
//  The cure is to cut large triangles into pieces about the size of the bodies.
//  Then the bit of floor under the ball has its own depth and sorts correctly.
//
//  (A GPU avoids all this with a depth buffer: it remembers the nearest depth seen
//  at every PIXEL. SDL's 2D renderer has none, hence the painter's algorithm.)
// ===========================================================================
#pragma once

#include "../math/vec3.hpp"
#include <algorithm>

namespace p3d {

// Longest triangle edge, in metres, that we trust with a single depth value. About
// the size of the bodies in our demos.
inline constexpr Real kMaxSortEdge = 1.0f;

// Halve the longest edge until every edge is at most `maxEdge`, calling
// emit(a, b, c) for each final piece. Winding is preserved. Because an edge is
// always cut at its midpoint, two neighbouring triangles cut their shared edge in
// the same places, so no cracks open between them.
template <class Emit>
void splitTriangle(const Vec3& a, const Vec3& b, const Vec3& c, Real maxEdge, Emit&& emit) {
    const Real ab = distanceSq(a, b), bc = distanceSq(b, c), ca = distanceSq(c, a);
    const Real longest = std::max(ab, std::max(bc, ca));
    // The "not greater" form also stops on a NaN, which would otherwise recurse forever.
    if (!(longest > maxEdge * maxEdge)) { emit(a, b, c); return; }

    if (longest == ab) {
        const Vec3 mid = (a + b) * Real(0.5);
        splitTriangle(a, mid, c, maxEdge, emit);
        splitTriangle(mid, b, c, maxEdge, emit);
    } else if (longest == bc) {
        const Vec3 mid = (b + c) * Real(0.5);
        splitTriangle(a, b, mid, maxEdge, emit);
        splitTriangle(a, mid, c, maxEdge, emit);
    } else {
        const Vec3 mid = (c + a) * Real(0.5);
        splitTriangle(a, b, mid, maxEdge, emit);
        splitTriangle(mid, b, c, maxEdge, emit);
    }
}

}  // namespace p3d
