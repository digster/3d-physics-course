// ===========================================================================
//  Chapter 18 — Resting Contact & Sleeping
// ---------------------------------------------------------------------------
//  Goal: the finishing touches that make a big pile behave — and stay cheap.
//    * RESTING CONTACT — a body sitting still on the ground is really being held
//      up by a continuous stream of tiny impulses fighting gravity. Warm starting
//      and a little position slop keep that quiet instead of buzzing.
//    * SLEEPING — a body that has barely moved for a while is put to SLEEP: we
//      stop integrating and solving it until something disturbs it. A settled pile
//      of hundreds of boxes then costs almost nothing, and stops its last twitch.
//    * ISLANDS — bodies that touch, directly or through others, sleep and wake as
//      one group. A pile can't be half asleep.
//
//  Sleeping bodies are drawn dim blue; awake ones bright amber. Watch the HUD's
//  awake-count drop to zero, all at once, a few seconds after the last body lands. (One
//  ball still rolling keeps its whole island up.)
//    Scenes: 1 a pile settling; 2 a settled pile that a falling body re-wakes;
//    3 sleeping OFF. It looks the same, but watch "contacts solved" in the HUD: the
//    engine goes on doing all the work of holding up a pile that isn't moving.
//  Key S also toggles sleeping. Companion page: docs/chapters/18-resting.html
// ===========================================================================
#include "common/app.hpp"
#include "common/render/debug_draw.hpp"
#include "physics/world.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace p3d;

struct RestingDemo : App {
    World world;
    Mesh cube = mesh::box({1, 1, 1});
    Mesh ball = mesh::sphere(1.0f, 10, 14);
    std::mt19937 rng{5};
    Real dropTimer = 0;

    static constexpr int kStatic = 5;       // floor + 4 walls
    static constexpr int kMaxBodies = 40;   // what the bin comfortably holds
    int spawned = 0;

    RestingDemo() {
        camera.target   = {0, 1.0f, 0};
        camera.distance = 13;
        camera.pitch    = radians(34);   // look down INTO the bin
    }

    std::string caption() const override { return "Ch18: Resting Contact & Sleeping"; }

    void addBin() {
        Collider fl = Collider::box({3.0f, 0.5f, 3.0f}, 0.1f, 0.7f);
        world.add(makeBody(fl, {0, -0.5f, 0}, 0), fl);
        for (int s = -1; s <= 1; s += 2) {
            Collider wx = Collider::box({0.3f, 1.6f, 3.0f}, 0.2f, 0.6f);
            world.add(makeBody(wx, {s * 3.0f, 1.1f, 0}, 0), wx);
            Collider wz = Collider::box({3.0f, 1.6f, 0.3f}, 0.2f, 0.6f);
            world.add(makeBody(wz, {0, 1.1f, s * 3.0f}, 0), wz);
        }
    }

    // Is there room for a new body at `pos`? Two bodies that START overlapped are
    // shoved apart violently by the position correction, hard enough to throw one
    // over the wall. Dropping one at a time is not enough by itself: 0.12 s after a
    // drop, the last body has fallen only 7 cm.
    bool spotIsClear(const Vec3& pos) const {
        for (const RigidBody& b : world.rbs)
            if (!b.isStatic() && distance(b.position, pos) < 1.5f) return false;
        return true;
    }

    // Drop one body from up high, at a random clear spot. Returns false if it found
    // none this time; the caller simply tries again on the next step.
    bool dropBody() {
        std::uniform_real_distribution<Real> px(-2.2f, 2.2f);
        std::uniform_real_distribution<Real> pick(0, 1);
        const Vec3 pos{px(rng), 5.0f, px(rng)};
        if (!spotIsClear(pos)) return false;
        if (pick(rng) < 0.5f) {
            Collider c = Collider::box({0.42f, 0.42f, 0.42f}, 0.1f, 0.6f);
            world.add(makeBody(c, pos, 1.0f), c);
        } else {
            Collider c = Collider::sphere(0.42f, 0.2f, 0.5f);
            world.add(makeBody(c, pos, 1.0f), c);
        }
        ++spawned;
        dropTimer = 0;
        return true;
    }

    void onReset() override {
        world = World{};
        world.solver.iterations = 10;
        world.sleepingEnabled = (sceneVariant() != 3);   // scene 3 turns sleeping off
        dropTimer = 0; spawned = 0;
        rng.seed(5);                                     // same scene after every reset
        addBin();
    }

    void fixedUpdate(Real dt) override {
        world.step(dt);
        dropTimer += dt;
        const int fill = (sceneVariant() == 2) ? 14 : kMaxBodies;
        // Fill the bin one body at a time...
        if (spawned < fill) {
            if (dropTimer > 0.12f) dropBody();
        }
        // ...then, in scene 2, wait until the whole pile has fallen asleep, let you see
        // it for a second, and lob in one more to wake it.
        else if (sceneVariant() == 2 && spawned < kMaxBodies) {
            if (world.awakeCount() > 0) dropTimer = 0;
            else if (dropTimer > 1.0f)  dropBody();
        }
    }

    void render(Renderer3D& r, Real alpha) override {
        debug::grid(r, 7, 14);
        const int n = static_cast<int>(world.rbs.size());
        for (int i = 0; i < n; ++i) {
            const RigidBody& b = world.rbs[i];
            const Collider& c = world.colliders[i];
            // Body 0 is the floor, 1..4 the walls. Walls are outlines, so the near one
            // never hides the pile.
            if (i > 0 && i < kStatic) {
                const AABB box = c.aabb(b.position, b.orientation);
                debug::aabb(r, box.min, box.max, Color::bytes(90, 98, 120));
                continue;
            }
            Color col;
            if (b.isStatic())      col = Color::bytes(48, 54, 68);
            else if (world.awake[i]) col = palette::amber;     // awake = bright
            else                     col = Color::bytes(70, 96, 150);   // asleep = dim blue
            const Mat4 m = world.renderTransform(i, alpha);
            if (c.type == Collider::Type::Sphere) r.drawMesh(ball, m * scaling(Vec3(c.radius)), col);
            else                                  r.drawMesh(cube, m * scaling(c.half), col);
        }
    }

    std::vector<std::string> hudLines() const override {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "awake: %d / %d dynamic bodies    sleeping=%s (S)",
                      world.awakeCount(), int(world.rbs.size()) - kStatic,
                      world.sleepingEnabled ? "ON" : "off");
        char buf2[96];
        std::snprintf(buf2, sizeof(buf2), "contacts solved this step: %d", int(world.contacts().size()));
        return {buf, buf2, "amber = awake, dim blue = asleep",
                "1 pile settles & sleeps   2 drop wakes the island   3 sleeping OFF"};
    }

    void onKey(SDL_Keycode key) override {
        if (key == SDLK_S) world.sleepingEnabled = !world.sleepingEnabled;
    }

    // Run by --selftest (see App::selfCheck): is the physics still doing its job?
    std::string selfCheck() const override {
        for (const RigidBody& b : world.rbs) {
            if (!isFinite(b.position)) return "a body's position is not a number";
            if (b.position.y < -1 || std::fabs(b.position.x) > 3.1f || std::fabs(b.position.z) > 3.1f)
                return "a body was thrown out of the bin";
        }
        if (sceneVariant() == 1 && simTime() > 14 && world.awakeCount() > 0) return "the pile never fell asleep";
        if (sceneVariant() == 2 && simTime() > 14 && spawned <= 14) return "the pile never slept, so nothing was dropped on it";
        if (sceneVariant() == 3 && world.awakeCount() != spawned) return "a body fell asleep with sleeping off";
        return {};
    }
};

int main(int argc, char** argv) { return RestingDemo{}.run(argc, argv); }
