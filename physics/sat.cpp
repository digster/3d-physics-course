// ===========================================================================
//  sat.cpp — SAT overlap test + face-clipping contact manifold for OBBs
// ===========================================================================
#include "sat.hpp"

#include <algorithm>   // std::max
#include <array>
#include <cmath>
#include <vector>

namespace p3d {

namespace {

// A convenient bundle: a box's world axes and half-extents.
struct Obb {
    Vec3 pos;
    Vec3 axis[3];     // the three unit world-space axes
    Real half[3];
};

Obb makeObb(const Vec3& pos, const Quat& rot, const Vec3& half) {
    Obb o;
    o.pos = pos;
    o.axis[0] = rotate(rot, {1, 0, 0});
    o.axis[1] = rotate(rot, {0, 1, 0});
    o.axis[2] = rotate(rot, {0, 0, 1});
    o.half[0] = half.x; o.half[1] = half.y; o.half[2] = half.z;
    return o;
}

// How far the box extends along a (unit) axis L: the sum of each half-extent
// projected onto L. This is the box's "radius" along L, used by SAT.
Real projectedRadius(const Obb& b, const Vec3& L) {
    return b.half[0] * std::fabs(dot(b.axis[0], L)) +
           b.half[1] * std::fabs(dot(b.axis[1], L)) +
           b.half[2] * std::fabs(dot(b.axis[2], L));
}

// The face of `b` most anti-parallel to `dir` (i.e. facing back toward `dir`).
// Returns its four world-space corners, in order. Used to pick the incident face.
std::array<Vec3, 4> mostAntiParallelFace(const Obb& b, const Vec3& dir) {
    int best = 0; Real bestDot = 1e9f; Real sign = 1;
    for (int i = 0; i < 3; ++i) {
        const Real d = dot(b.axis[i], dir);
        if (d < bestDot) { bestDot = d; best = i; sign = 1; }        // +axis face
        if (-d < bestDot) { bestDot = -d; best = i; sign = -1; }     // -axis face
    }
    const int u = (best + 1) % 3, v = (best + 2) % 3;
    const Vec3 c = b.pos + b.axis[best] * (sign * b.half[best]);     // face centre
    const Vec3 eu = b.axis[u] * b.half[u];
    const Vec3 ev = b.axis[v] * b.half[v];
    return {c - eu - ev, c + eu - ev, c + eu + ev, c - eu + ev};
}

// Sutherland–Hodgman: clip a convex polygon to the half-space dot(n, p) <= d.
std::vector<Vec3> clipToPlane(const std::vector<Vec3>& poly, const Vec3& n, Real d) {
    std::vector<Vec3> out;
    const int m = static_cast<int>(poly.size());
    for (int i = 0; i < m; ++i) {
        const Vec3& cur = poly[i];
        const Vec3& nxt = poly[(i + 1) % m];
        const Real dc = dot(n, cur) - d, dn = dot(n, nxt) - d;
        const bool inCur = dc <= 0, inNxt = dn <= 0;
        if (inCur) out.push_back(cur);
        if (inCur != inNxt) out.push_back(lerp(cur, nxt, dc / (dc - dn)));
    }
    return out;
}

// The best (shallowest) axis found so far within one family of axes.
struct Candidate {
    Real overlap{1e9f};
    Vec3 axis{};          // unit length, sign not yet decided
    int  i{-1}, j{-1};    // which box axis (faces), or which pair of edges (edge x edge)
};

// Should `challenger` replace `best`, given that they come from DIFFERENT
// families? Only when it is shallower by a clear margin (5% plus half a
// millimetre), never on a hair.
//
// This looks like a detail; it decides whether stacks stand up. When one box
// rests flat on another, several edge x edge axes point almost exactly along the
// face normal, so their overlaps agree with the face's to six or seven digits and
// rounding noise picks the winner. Let an edge win and the four-point manifold
// collapses to a single point for that step. The box rocks on it, the solver's
// warm-start cache no longer matches, and a tower topples in seconds.
bool clearlyShallower(const Candidate& challenger, const Candidate& best) {
    return challenger.overlap < Real(0.95) * best.overlap - Real(0.0005);
}

// Where do two crossing edges touch? `n` is the unit direction from A toward B.
// Edge `i` of A is the one farthest along +n, edge `j` of B the one farthest
// along -n. We find the closest points of the two SEGMENTS and return the point
// halfway between them.
Vec3 edgeContactPoint(const Obb& A, int i, const Obb& B, int j, const Vec3& n) {
    // The midpoint of each supporting edge: start at the box centre and step to
    // the extreme side along every axis except the edge's own.
    Vec3 midA = A.pos, midB = B.pos;
    for (int k = 0; k < 3; ++k) {
        if (k != i) midA += A.axis[k] * (dot(A.axis[k], n) > 0 ? A.half[k] : -A.half[k]);
        if (k != j) midB += B.axis[k] * (dot(B.axis[k], n) < 0 ? B.half[k] : -B.half[k]);
    }

    // Points on the edges are midA + u*s and midB + v*t. Setting the derivative of
    // their squared distance to zero gives two linear equations in s and t.
    const Vec3 u = A.axis[i], v = B.axis[j], w = midA - midB;
    const Real uv = dot(u, v), uw = dot(u, w), vw = dot(v, w);
    const Real denom = Real(1) - uv * uv;      // sin^2 of the angle between the edges

    // Clamp to the real edges. As the edges approach parallel, `denom` heads for
    // zero and the unclamped answer shoots off toward infinity, which the solver
    // would read as an enormous lever arm.
    Real s = (denom > Real(1e-4)) ? (uv * vw - uw) / denom : Real(0);
    s = clamp(s, -A.half[i], A.half[i]);
    const Real t = clamp(uv * s + vw, -B.half[j], B.half[j]);
    s = clamp(uv * t - uw, -A.half[i], A.half[i]);
    return (midA + u * s + midB + v * t) * Real(0.5);
}

}  // namespace

int collideBoxBox(const Vec3& posA, const Quat& rotA, const Vec3& halfA,
                  const Vec3& posB, const Quat& rotB, const Vec3& halfB,
                  Contact out[], int maxOut) {
    const Obb A = makeObb(posA, rotA, halfA);
    const Obb B = makeObb(posB, rotB, halfB);
    const Vec3 t = B.pos - A.pos;                 // from A toward B

    // The three families of candidate axes, kept apart so we can prefer faces.
    Candidate faceA, faceB, edge;

    // Test one axis. Returns false the moment a separating axis is found.
    auto test = [&](Vec3 L, Candidate& family, int i, int j) -> bool {
        const Real len2 = lengthSq(L);
        if (len2 < 1e-6f) return true;            // (near-)parallel edges: no axis here
        L = L * (Real(1) / std::sqrt(len2));
        const Real overlap = projectedRadius(A, L) + projectedRadius(B, L) - std::fabs(dot(t, L));
        if (overlap < 0) return false;            // a gap exists → not colliding
        if (overlap < family.overlap) family = {overlap, L, i, j};
        return true;
    };

    for (int i = 0; i < 3; ++i) if (!test(A.axis[i], faceA, i, -1)) return 0;   // A's 3 faces
    for (int i = 0; i < 3; ++i) if (!test(B.axis[i], faceB, i, -1)) return 0;   // B's 3 faces
    for (int i = 0; i < 3; ++i)                                                 // 9 edge crosses
        for (int j = 0; j < 3; ++j)
            if (!test(cross(A.axis[i], B.axis[j]), edge, i, j)) return 0;

    // The shallowest axis is the contact normal, but a family only takes over from
    // the previous one when it is CLEARLY shallower (see clearlyShallower). The
    // same rule between A's and B's faces stops the reference face flip-flopping.
    enum class Kind { FaceA, FaceB, Edge };
    Kind kind = Kind::FaceA;
    Candidate best = faceA;
    if (clearlyShallower(faceB, best)) { best = faceB; kind = Kind::FaceB; }
    if (clearlyShallower(edge, best))  { best = edge;  kind = Kind::Edge; }

    // Orient the axis to point from A toward B, then the contact normal (B→A) is
    // simply its negation (the direction to push A out).
    const Vec3 aToB = (dot(best.axis, t) < 0) ? -best.axis : best.axis;
    const Vec3 normalBtoA = -aToB;

    int count = 0;
    if (maxOut <= 0) return 0;

    if (kind == Kind::Edge) {
        // Edge–edge: two edges cross at a single point, so one contact is exact.
        out[0].normal = normalBtoA;
        out[0].penetration = best.overlap;
        out[0].point = edgeContactPoint(A, best.i, B, best.j, aToB);
        return 1;
    }

    // Face case. The REFERENCE face is on whichever box owns the best axis; the
    // INCIDENT face is the other box's face that most faces back toward it. We
    // clip the incident face against the reference face's side planes.
    const Obb& ref = (kind == Kind::FaceA) ? A : B;
    const Obb& inc = (kind == Kind::FaceA) ? B : A;
    // Reference face outward normal (points away from the reference box).
    const Vec3 refNormal = (kind == Kind::FaceA) ? aToB : -aToB;

    // The reference face's centre and the two axes that span it.
    const int r = best.i, ru = (r + 1) % 3, rv = (r + 2) % 3;
    const Vec3 refCenter = ref.pos + refNormal * ref.half[r];

    // Incident face polygon, then clip it to the reference face's four sides.
    const std::array<Vec3, 4> incFace = mostAntiParallelFace(inc, refNormal);
    std::vector<Vec3> poly(incFace.begin(), incFace.end());
    poly = clipToPlane(poly,  ref.axis[ru], dot(ref.axis[ru], refCenter) + ref.half[ru]);
    poly = clipToPlane(poly, -ref.axis[ru], -dot(ref.axis[ru], refCenter) + ref.half[ru]);
    poly = clipToPlane(poly,  ref.axis[rv], dot(ref.axis[rv], refCenter) + ref.half[rv]);
    poly = clipToPlane(poly, -ref.axis[rv], -dot(ref.axis[rv], refCenter) + ref.half[rv]);

    // Keep the clipped points that lie on/behind the reference face (penetrating).
    for (const Vec3& p : poly) {
        if (count >= maxOut) break;
        const Real depth = dot(refNormal, refCenter - p);   // >0 means below the face
        if (depth < -1e-4f) continue;
        out[count].normal = normalBtoA;
        out[count].penetration = std::max(Real(0), depth);
        out[count].point = p;
        ++count;
    }

    // Degenerate fallback (clipping produced nothing): one central contact.
    if (count == 0) {
        out[0].normal = normalBtoA;
        out[0].penetration = best.overlap;
        out[0].point = (A.pos + B.pos) * Real(0.5);
        count = 1;
    }
    return count;
}

}  // namespace p3d
