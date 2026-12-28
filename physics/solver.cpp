// ===========================================================================
//  solver.cpp — preparing, warm-starting, and iterating contact impulses
// ===========================================================================
#include "solver.hpp"

#include <algorithm>   // std::max
#include <cmath>

namespace p3d {

// Effective mass of a constraint along unit direction `d`: how much a unit
// impulse there actually changes the relative velocity, accounting for BOTH
// bodies' linear mass and their rotational resistance (r × d fed through the
// inverse inertia). Small effective mass = hard to move; we invert it so the
// solver multiplies rather than divides.
static Real effectiveMass(Real invMassA, Real invMassB,
                          const Mat3& invIA, const Mat3& invIB,
                          const Vec3& rA, const Vec3& rB, const Vec3& d) {
    const Vec3 rnA = cross(rA, d);
    const Vec3 rnB = cross(rB, d);
    const Real k = invMassA + invMassB +
                   dot(d, cross(invIA * rnA, rA)) +
                   dot(d, cross(invIB * rnB, rB));
    return (k > 0) ? Real(1) / k : Real(0);   // k == 0 only if neither body can move
}

// How fast the two bodies move relative to each other at the contact point (A minus
// B). Same meaning as A.velocityAtPoint(p) - B.velocityAtPoint(p): centre velocity
// plus spin (ω × r, with ω = I⁻¹ L), but using the inverse inertias we cached.
static Vec3 relativeVelocity(const RigidBody& A, const RigidBody& B, const ContactConstraint& c) {
    const Vec3 velA = A.linearVelocity + cross(c.invIA * A.angularMomentum, c.rA);
    const Vec3 velB = B.linearVelocity + cross(c.invIB * B.angularMomentum, c.rB);
    return velA - velB;
}

void prepareContacts(std::vector<ContactConstraint>& cs, std::vector<RigidBody>& bodies,
                     const SolverConfig& cfg, Real dt) {
    // Contacts share bodies (a box on the floor has four of them), so compute each
    // body's world inverse inertia the first time a contact asks for it.
    std::vector<Mat3> invInertia(bodies.size());
    std::vector<char> ready(bodies.size(), 0);
    auto invInertiaOf = [&](int i) -> const Mat3& {
        if (!ready[i]) { invInertia[i] = bodies[i].invInertiaWorld(); ready[i] = 1; }
        return invInertia[i];
    };

    for (ContactConstraint& c : cs) {
        RigidBody& A = bodies[c.a];
        RigidBody& B = bodies[c.b];
        c.invIA = invInertiaOf(c.a);
        c.invIB = invInertiaOf(c.b);

        c.rA = c.point - A.position;
        c.rB = c.point - B.position;

        // Two tangent directions spanning the plane the friction acts in.
        const Vec3 ref = (std::fabs(c.normal.x) < 0.9f) ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
        c.t1 = normalize(cross(c.normal, ref));
        c.t2 = cross(c.normal, c.t1);

        c.normalMass = effectiveMass(A.invMass, B.invMass, c.invIA, c.invIB, c.rA, c.rB, c.normal);
        c.t1Mass     = effectiveMass(A.invMass, B.invMass, c.invIA, c.invIB, c.rA, c.rB, c.t1);
        c.t2Mass     = effectiveMass(A.invMass, B.invMass, c.invIA, c.invIB, c.rA, c.rB, c.t2);

        if (c.rollingFriction > 0) c.rollingMass = inverse(c.invIA + c.invIB);

        // Restitution: bounce back a fraction of the closing speed, but only if
        // the bodies are actually approaching fast enough — otherwise resting
        // contacts would jitter with tiny phantom bounces.
        const Real vn = dot(relativeVelocity(A, B, c), c.normal);
        Real restitutionBias = 0;
        if (vn < -cfg.restitutionThreshold) restitutionBias = -c.restitution * vn;

        // Baumgarte: gently feed a bit of the leftover penetration back as a
        // separating velocity, so overlaps are pushed out over a few frames.
        const Real correction = std::max(Real(0), c.penetration - cfg.slop);
        const Real baumgarteBias = (cfg.baumgarte / dt) * correction;

        // Take the LARGER of the two, not their sum. Summing lets position
        // correction pile on top of a real bounce and inject energy (a ball
        // would rebound higher than it fell); the max keeps restitution honest
        // while still pushing deep overlaps apart.
        c.velocityBias = std::max(restitutionBias, baumgarteBias);
    }
}

void warmStartContacts(std::vector<ContactConstraint>& cs, std::vector<RigidBody>& bodies) {
    for (ContactConstraint& c : cs) {
        // Re-apply the total impulse this contact ended with last time. Because
        // stacks change little frame-to-frame, this is an excellent first guess.
        const Vec3 P = c.normal * c.normalImpulse +
                       c.t1 * c.tangent1Impulse +
                       c.t2 * c.tangent2Impulse;
        bodies[c.a].applyImpulse(P, c.point);
        bodies[c.b].applyImpulse(-P, c.point);
        bodies[c.a].applyAngularImpulse(c.rollingImpulse);
        bodies[c.b].applyAngularImpulse(-c.rollingImpulse);
    }
}

void solveVelocities(std::vector<ContactConstraint>& cs, std::vector<RigidBody>& bodies) {
    for (ContactConstraint& c : cs) {
        RigidBody& A = bodies[c.a];
        RigidBody& B = bodies[c.b];

        // --- Normal impulse: stop approaching, add the restitution bounce -----
        {
            const Real vn = dot(relativeVelocity(A, B, c), c.normal);
            Real dLambda = (c.velocityBias - vn) * c.normalMass;
            // The accumulated normal impulse can only PUSH (>= 0) — a contact
            // never pulls bodies together. We clamp the total, not the delta.
            const Real oldImpulse = c.normalImpulse;
            c.normalImpulse = std::max(Real(0), oldImpulse + dLambda);
            dLambda = c.normalImpulse - oldImpulse;
            const Vec3 P = c.normal * dLambda;
            A.applyImpulse(P, c.point);
            B.applyImpulse(-P, c.point);
        }

        // --- Friction: oppose sliding, but clamped to the Coulomb cone --------
        // The friction impulse can be at most μ times the normal impulse; beyond
        // that the surfaces slip. We solve each tangent direction and clamp.
        const Real maxFriction = c.friction * c.normalImpulse;
        auto solveFriction = [&](const Vec3& t, Real tMass, Real& accum) {
            const Real vt = dot(relativeVelocity(A, B, c), t);
            Real dLambda = -vt * tMass;
            const Real oldImpulse = accum;
            accum = clamp(oldImpulse + dLambda, -maxFriction, maxFriction);
            dLambda = accum - oldImpulse;
            const Vec3 P = t * dLambda;
            A.applyImpulse(P, c.point);
            B.applyImpulse(-P, c.point);
        };
        solveFriction(c.t1, c.t1Mass, c.tangent1Impulse);
        solveFriction(c.t2, c.t2Mass, c.tangent2Impulse);

        // --- Rolling resistance: oppose turning, clamped the same way ---------
        // Ask for the twist that would stop the two bodies turning against each
        // other, then allow at most (coefficient x normal impulse) of it. A slow
        // ball is held still; a fast one only loses a little speed each step.
        if (c.rollingFriction > 0) {
            const Vec3 spin = c.invIA * A.angularMomentum - c.invIB * B.angularMomentum;
            const Vec3 old = c.rollingImpulse;
            Vec3 total = old - c.rollingMass * spin;
            const Real limit = c.rollingFriction * c.normalImpulse;
            const Real size = length(total);
            if (size > limit) total = total * (limit / size);
            c.rollingImpulse = total;
            A.applyAngularImpulse(total - old);
            B.applyAngularImpulse(old - total);
        }
    }
}

}  // namespace p3d
