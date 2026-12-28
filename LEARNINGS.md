# Learnings

Hard-won, project-specific gotchas. Read before you trip over the same wire.

## Build / toolchain

- **Clang + default `= {}` argument with an NSDMI type.** A constructor like
  `explicit App(Config cfg = {})` fails to compile when `Config` has a member
  with a default initializer that is a non-trivial type (e.g. `std::string title
  = "..."`) *and* the default arg is used inside the enclosing class. Fix: give a
  separate default constructor that delegates — `App() : App(Config{}) {}` — as in
  `common/app.hpp`.

- **doctest under CMake 4.x.** doctest's bundled `CMakeLists.txt` declares a very
  old `cmake_minimum_required`, which CMake ≥ 4 refuses. We set
  `CMAKE_POLICY_VERSION_MINIMUM=3.5` before `FetchContent_MakeAvailable(doctest)`
  in the root `CMakeLists.txt`. Revisit if we bump the doctest pin.

- **SDL3 version vs. brew revision.** Homebrew’s `sdl3` "3.4.8" is the true
  upstream version (the `SDL_MICRO_VERSION` macro agrees), so the FetchContent
  fallback pins the real git tag `release-3.4.8`. Don’t assume the brew string is
  a formula revision.

- **Headless SDL: use the `dummy` video driver, not `offscreen`.** On macOS
  `offscreen` fails to create a window ("Could not initialize OpenGL / GLES library").
  `dummy` plus the software renderer works everywhere and gives the same pixels.

- **Include what you use.** GCC and Clang pull in `<algorithm>` through other headers;
  MSVC doesn't. Only the Windows CI job catches a missing one.

- **Sanitizer flags belong on `project_warnings`, not in `add_compile_options`.** The
  latter also instruments the SDL we fetch, and Clang then refuses to link it.

## Physics

- **Free rotation leaks energy with a naive quaternion step.** Integrating
  orientation as `q += ½ ω⊗q · dt; normalize` conserves angular momentum `L`
  (we store it directly) but steadily *adds kinetic energy* — a torque-free spin
  accelerates without bound instead of tumbling. It's the Chapter-5 explicit-Euler
  energy leak wearing a rotational costume. Fix: the exponential-map **midpoint**
  step in `RigidBody::integrate` — sample `ω` at the step midpoint and rotate by
  the exact angle `|ω|·dt`. After that, energy is bounded and free precession
  (the Dzhanibekov effect) is correct.

- **Test the right signal for the Dzhanibekov flip.** The intermediate-axis flip
  does *not* show up as the world-frame `ω` component along the spin axis changing
  sign — that stays roughly constant. The flip is the **body-fixed spin axis
  reversing in world space** (equivalently, the body-frame `ω` reversing). Track a
  body-fixed axis via `rotate(orientation, axis)` and watch its dot with the
  initial direction go negative. An early test asserted on world-frame `ω_y` and
  wrongly "failed" a correct simulation.

- **`inertia::box` takes half-extents** (to match `mesh::box`), so the moment
  formula collapses to `m/3·(h_i² + h_j²)`, not the textbook `m/12·(s_i² + s_j²)`
  with full side lengths `s = 2h`. Easy to be off by 4× if you mix them.

- **Never test a determinant against an absolute epsilon.** It scales with the cube
  of the entries, so `det < 1e-6 → singular` silently gave a 20 cm, 1 kg box the
  identity as its inverse inertia (150× too hard to spin) and blew up joints on
  1000 kg bodies. `inverse(Mat3)` now rescales to a largest entry of 1 first, and
  returns the zero matrix (not the identity) when there is no inverse. The same
  trap applies to any "is it basically zero?" test on a quantity with units.

- **EPA diverges if the polytope winding is inconsistent.** Two bugs, one symptom
  (hundreds of faces, never converging): (1) the *initial tetrahedron* face set
  must be consistently wound — every shared edge must appear in opposite
  directions on its two faces. The set `{0,1,2},{0,3,1},{0,2,3},{1,3,2}` works;
  `{0,1,2},{0,1,3},{0,2,3},{1,2,3}` does NOT (edge 0-1 is `0→1` on two faces). (2)
  When orienting a face's normal outward, flip only the **normal vector**, never
  `std::swap` the vertex indices — swapping breaks the winding the horizon-edge
  cancellation relies on. See `physics/gjk.cpp::epa`.

- **GJK's terminating simplex can be degenerate for boxes.** Flat faces make the
  support function return the same vertex for several directions, so the 4 GJK
  points may be coincident/coplanar — not a valid EPA start. Fix: "blow up" the
  simplex to a real tetrahedron with fresh support points before EPA
  (`buildTetrahedron`), and reject if the volume is still ~0.

- **EPA's outward normal points A→B, not B→A.** With the Minkowski difference
  built as `support_A(d) − support_B(−d)` (i.e. A⊖B), EPA's outward face normal is
  the direction to push *B*; negate it to match the engine's B→A `Contact`
  convention. Verified against SAT on the same box pose.

- **The Dzhanibekov flip is a body-frame signal** (repeat of the Part III lesson,
  relevant when testing collision demos too): don't assert on world-frame ω.

- **Baumgarte position-correction leaks energy into bounces.** Adding the
  Baumgarte separating bias to the restitution bias (`velocityBias = restitution
  + baumgarte`) makes a dropped ball rebound HIGHER than it fell (measured ~0.96
  effective restitution for a set 0.8), because a fast impact penetrates deeply in
  one step and the large penetration → large baumgarte term stacks on top of the
  real bounce. Fix: take the **max**, not the sum (`std::max(restitution,
  baumgarte)`) — restitution dominates a real bounce, Baumgarte dominates a slow
  resting overlap, and they never double up. See `physics/solver.cpp::prepareContacts`.

- **Clamp the ACCUMULATED contact impulse, not the per-iteration delta.** A single
  sequential-impulse pass may legitimately want a negative normal correction (to
  undo a previous over-push); only the running total must stay ≥ 0. Clamp
  `normalImpulse` (the accumulator) and recover the applied delta from the change.

- **Spawning overlapping bodies explodes the solver.** Deep initial penetration is
  corrected by launching the bodies apart. Spawning one at a time is NOT enough:
  0.12 s after a drop, the last body has fallen only 7 cm, and Ch 18 kept throwing
  2–5 bodies out of its bin. Check that the spot is clear before adding a body.

- **A rolling ball never stops by itself.** Sliding friction acts only on slip, and
  pure rolling has none. One ball creeping at 5 cm/s kept a whole 40-body island
  awake for 15 s. `Collider::rollingFriction` (a length, 1 cm for spheres) fixes it;
  it is solved like friction, clamped to `coefficient · normal impulse`.

- **Moving a body from outside needs care when it may be asleep.** Setting a velocity
  on a sleeper does nothing until it is awake: call `World::wake(i)`.

- **A toppling tower was a SAT tie-break, not the solver.** (Corrects an earlier
  entry here that blamed "basic sequential impulse" and prescribed sleeping.) For
  boxes resting flat on each other, several edge×edge axes point almost exactly
  along the face normal. Picking the winner with a plain `overlap < minOverlap` let
  rounding noise choose an edge, so a 4-point manifold flickered to 1 point and
  5+ box towers fell in ~4 s. Fix: a different axis family must win by a clear
  margin (`clearlyShallower` in `physics/sat.cpp`). Ten boxes now stand on 12
  warm-started iterations with sleeping OFF. **Test stacks with sleeping off**, and
  when a stack misbehaves, print the contact count per pair before touching the
  solver.

- **Clamp edge–edge closest points to the edges.** The closest points of two
  infinite lines run off to infinity as the lines approach parallel. Unclamped, the
  contact point becomes an enormous lever arm and a gentle landing multiplied its
  energy 9×. See `edgeContactPoint` in `physics/sat.cpp`.

- **Jointed bodies must NOT collide with each other.** A hinge's door and frame
  colliders overlap at the pivot; if the contact solver acts on that overlap it
  fights the joint holding them together — the door's angular velocity spiked to
  thousands and it locked up. Fix: `World` records connected pairs and skips them in
  `generateContacts`. This single exemption is why the hinge went from berserk to
  swinging perfectly. Symptom to recognise: a joint that "locks" or explodes when
  the two bodies' shapes touch.

- **A hinge is 3+2 constraints, not two ball-sockets.** Pinning two points along the
  axis (2 × ball-socket = 6 equations) over-constrains a 5-DOF hinge, and the
  redundant constraint makes the joints fight (unstable, swings the wrong way). The
  correct decomposition is one point-to-point (3) + a 2-DOF angular axis-alignment
  constraint (2).

- **An undamped joint pendulum oscillates — test the extremum, not a snapshot.** A
  gravity-driven hinge/distance pendulum swings back and forth forever, so asserting
  on the body's angle at a single final frame is a coin-flip. Track the min/max over
  the run instead (e.g. "the arm dipped below −0.5 at some point").

- **XPBD compliance is very non-linear — sweep it before picking a demo value.** A
  4³ cube with structural + shear + volume constraints is stiff (many springs share
  the load), so small compliances (0.0001–0.004) barely deform. A visible jello needs
  α ≈ 0.01–0.03 (squishes to ~55–78% on impact, springs back); α ≈ 0.08 is very
  squishy but recovers; α ≈ 0.2 collapses into a puddle and never recovers. Always
  sweep and eyeball the deformation rather than guessing the constant.

- **A soft cube needs volume (body-diagonal) constraints, not just edges.** Edges
  alone fold flat; add face diagonals (shear) AND the cell's body diagonals (volume)
  or the cube pancakes and won't hold its shape. Same lesson as cloth's shear links,
  one dimension up.

- **A contact's `penetration` is stale the moment you move the bodies.** Ch 13 applied
  the same contact list four times per step, separating the balls 4× too far, so they
  floated apart. Detect again before each pass, and push a multi-point manifold apart
  once (by its deepest point), not once per point.

- **Separating bodies is not enough; cancel their approach speed too.** Ch 14's
  resting boxes kept accelerating "through" their support until one step carried them
  deep inside and SAT ejected them sideways.

## Rendering (software pipeline)

- **Winding drives everything.** Mesh triangles are wound counter-clockwise as
  seen from outside (`common/render/mesh.cpp`). Both the flat-shading normal
  (`cross(w1-w0, w2-w0)` points outward) and the view-space backface test depend
  on it. If a new primitive renders "inside-out" or unlit, check its winding first.
  An inside-out **convex** shape is easy to miss: its silhouette is right and only
  the shading is wrong (lit from below). Every ball in the course shipped that way.
  `tests/test_render.cpp` now checks each generator; add new ones there.

- **Backface cull test is view-space, not screen-space.** We cull when
  `dot(viewNormal, centroid) >= 0`. Doing it in view space (before the y-flip of
  the viewport transform) avoids sign confusion from the screen mapping.

- **Painter’s algorithm limits.** Two kinds. Interpenetrating triangles can sort
  wrong for a frame: accepted on purpose (penetration is what the solver fixes).
  Triangles much bigger than the bodies also sort wrong, and that one is NOT
  harmless: an unsplit floor hid nearly half the visible points of the boxes on it.
  `drawMesh` splits them (`render/triangle_split.hpp`). If bodies go missing, count
  them in the physics first; if they are all there, suspect the sort.

- **Look at a demo after it has settled, not just at frame 40.** The hidden bodies,
  the toppling tower and the runaway bin were all invisible in the first third of a
  second, which is all the self-test used to capture.

## Docs / browser verification

- **The in-app automated browser reports `document.hidden = true`,** which pauses
  `requestAnimationFrame`. Canvas widgets (e.g. the Ch5 integrator) therefore
  won’t animate in the pane. They’re fine for real users; to verify in-pane,
  monkey-patch `requestAnimationFrame` to `setTimeout(cb, 16)` before init.

- **Screenshot compositor can blank after a *programmatic* scroll** in that pane.
  Scrolling back to `(0,0)` (or using the tool’s own scroll) repaints. Verify page
  structure with JS/DOM queries when a screenshot looks empty but the DOM is fine.

- **A single stray quote breaks the whole `docs.js`.** It’s one IIFE, so one
  syntax error blanks every page (no chrome, no highlighting). `node --check
  docs/js/docs.js` catches it instantly — run it after editing.
