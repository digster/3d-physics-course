// ===========================================================================
//  Chapter 14 — Narrowphase II: SAT & Manifolds
// ---------------------------------------------------------------------------
//  Goal: collide two ORIENTED boxes. The Separating-Axis Theorem gives the
//  contact normal (the axis of shallowest overlap among 15 candidates), and
//  clipping the two touching faces gives a MANIFOLD — several contact points, not
//  just one. A manifold is what lets a box rest flat instead of teetering on a
//  single point (crucial for the stable stacking of Part V).
//
//  Scenes:
//    1  Two boxes, one sliding through the other. Watch the manifold's points
//       appear, slide, and vanish, and the normal flip to the shallowest axis.
//    2  A little stack settling on the floor (box-plane + box-box), with the
//       manifolds drawn — again only crude positional separation, not Part V.
//    3  A tilted box lowered corner-first onto a flat one: the edge-edge case,
//       where SAT's separating axis is a cross-product of edges, not a face.
//
//  Engine: physics/sat.hpp, physics/narrowphase.hpp. Companion page:
//  docs/chapters/14-sat.html
// ===========================================================================
#include "common/app.hpp"
#include "common/render/debug_draw.hpp"
#include "physics/sat.hpp"
#include "physics/narrowphase.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace p3d;

struct Box { Vec3 pos, vel; Quat rot; Vec3 half; Real invMass; };

struct SatDemo : App {
    std::vector<Box> boxes;
    std::vector<Contact> contacts;
    Real t = 0;
    Mesh unit = mesh::box({1, 1, 1});

    SatDemo() {
        camera.target   = {0, 1.2f, 0};
        camera.distance = 10;
        camera.pitch    = radians(14);
    }

    std::string caption() const override { return "Ch14: SAT & Manifolds"; }

    static Box make(const Vec3& p, const Vec3& h, const Quat& r = Quat::identity(), Real invMass = 1) {
        return {p, Vec3{}, r, h, invMass};
    }

    void onReset() override {
        boxes.clear(); contacts.clear(); t = 0;
        const int v = sceneVariant();
        if (v == 2) {
            // A stack: a big static base, then a few axis-aligned boxes to settle.
            boxes.push_back(make({0, 0.4f, 0}, {2.0f, 0.4f, 2.0f}, Quat::identity(), 0));
            boxes.push_back(make({-0.2f, 1.6f, 0.1f}, {0.7f, 0.5f, 0.7f}));
            boxes.push_back(make({0.15f, 2.9f, -0.1f}, {0.6f, 0.5f, 0.6f}));
            boxes.push_back(make({0.0f, 4.1f, 0.05f}, {0.5f, 0.45f, 0.5f}));
        } else {
            // Scenes 1 & 3 are kinematic: two boxes we drive by hand and inspect.
            const Quat tilt = (v == 3) ? Quat::fromAxisAngle({0, 0, 1}, radians(45)) : Quat::identity();
            boxes.push_back(make({0, 0.9f, 0}, {1.0f, 0.9f, 1.0f}, Quat::identity(), 0));  // fixed target
            boxes.push_back(make({0, 0.9f, 0}, {0.7f, 0.7f, 0.7f}, tilt, 0));               // driven
        }
    }

    void fixedUpdate(Real dt) override {
        t += dt;
        const int v = sceneVariant();

        if (v == 1) {                 // slide box[1] left-right through box[0]
            boxes[1].pos = {2.4f * std::sin(t * 0.6f), 0.9f, 0};
        } else if (v == 3) {          // lower the tilted box corner-first onto box[0]
            boxes[1].pos = {0, 2.6f + 1.4f * std::sin(t * 0.5f), 0};
        } else {                      // scene 2: gravity + crude positional settle
            for (Box& b : boxes) if (b.invMass > 0) { b.vel.y -= 9.81f * dt; b.pos += b.vel * dt; }
        }

        collectContacts();
        if (v == 2)
            for (int pass = 0; pass < 6; ++pass) { resolve(); collectContacts(); }
    }

    void collectContacts() {
        contacts.clear();
        const int n = static_cast<int>(boxes.size());
        Contact m[8];
        // Box vs box (SAT) for every pair.
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
                const int k = collideBoxBox(boxes[i].pos, boxes[i].rot, boxes[i].half,
                                            boxes[j].pos, boxes[j].rot, boxes[j].half, m, 8);
                for (int c = 0; c < k; ++c) { m[c].a = i; m[c].b = j; contacts.push_back(m[c]); }
            }
        // Box vs floor plane (scene 2 only; scenes 1/3 have a static base box).
        if (sceneVariant() == 2)
            for (int i = 0; i < n; ++i) if (boxes[i].invMass > 0) {
                const int k = collideBoxPlane(boxes[i].pos, boxes[i].rot, boxes[i].half, {0, 1, 0}, 0, m);
                for (int c = 0; c < k; ++c) { m[c].a = i; m[c].b = -1; contacts.push_back(m[c]); }
            }
    }

    // Crude separation, just enough to watch a stack settle: move overlapping boxes
    // apart and cancel their approach speed. Real collision response is Part V.
    void resolve() {
        constexpr Real kSlop = 0.005f;   // leave a sliver of overlap, so contacts persist
        for (size_t i = 0; i < contacts.size();) {
            // The points of one manifold sit next to each other and all describe the
            // SAME overlap, so push the pair apart once, by its deepest point.
            // (Pushing once per point would overshoot fourfold.)
            const Contact* deepest = &contacts[i];
            size_t next = i;
            for (; next < contacts.size() && contacts[next].a == contacts[i].a &&
                   contacts[next].b == contacts[i].b; ++next)
                if (contacts[next].penetration > deepest->penetration) deepest = &contacts[next];
            separate(*deepest, std::max(Real(0), deepest->penetration - kSlop));
            i = next;
        }
    }

    void separate(const Contact& c, Real depth) {
        Box& a = boxes[c.a];
        Box* b = (c.b < 0) ? nullptr : &boxes[c.b];            // null = the floor plane
        const Real wa = a.invMass, wb = b ? b->invMass : 0;    // the floor never moves
        if (wa + wb <= 0) return;

        // Share the move by inverse mass: a static box (0) stays put.
        const Vec3 move = c.normal * (depth / (wa + wb));
        a.pos += move * wa;
        if (b) b->pos -= move * wb;

        // Without this, a resting box keeps gaining speed "through" its support until
        // one step carries it deep inside, and SAT ejects it out of the side.
        const Real closing = dot(a.vel - (b ? b->vel : Vec3{}), c.normal);
        if (closing < 0) {
            const Vec3 stop = c.normal * (closing / (wa + wb));
            a.vel -= stop * wa;
            if (b) b->vel += stop * wb;
        }
    }

    void render(Renderer3D& r, Real) override {
        debug::grid(r, 5, 10);
        const Color cols[2] = {palette::teal, palette::amber};
        for (size_t i = 0; i < boxes.size(); ++i) {
            const Box& b = boxes[i];
            r.drawMesh(unit, translation(b.pos) * toMat4(b.rot) * scaling(b.half),
                       (b.invMass == 0 && sceneVariant() != 2) ? cols[i % 2]
                       : (i == 0 ? palette::slate : cols[i % 2]));
        }

        // Draw the manifold: a dot per contact point, plus one big normal arrow
        // at the manifold's centre so the SAT axis is obvious.
        if (!contacts.empty()) {
            Vec3 centre{};
            for (const Contact& c : contacts) { centre += c.point; debug::point(r, c.point, 0.06f, palette::coral); }
            centre = centre * (Real(1) / contacts.size());
            debug::arrow(r, centre, centre + contacts[0].normal * 1.0f, palette::lime);
        }
    }

    std::vector<std::string> hudLines() const override {
        char buf[80];
        std::snprintf(buf, sizeof(buf), "contact points in manifold: %d", int(contacts.size()));
        return {buf, "coral dots = manifold, green arrow = SAT normal",
                "1 slide-through   2 stack   3 tilted (edge-edge)"};
    }

    // Run by --selftest (see App::selfCheck): is the physics still doing its job?
    std::string selfCheck() const override {
        for (const Box& b : boxes) if (!isFinite(b.pos)) return "a box's position is not a number";
        if (sceneVariant() == 2) {
            if (boxes[3].pos.y < 2.5f) return "the little stack collapsed";
            if (contacts.size() < 12) return "a resting box lost part of its four-point manifold";
        }
        return {};
    }
};

int main(int argc, char** argv) { return SatDemo{}.run(argc, argv); }
