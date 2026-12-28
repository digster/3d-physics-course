# ----------------------------------------------------------------------------
#  chapters/ — one small executable per tutorial chapter.
#
#  add_chapter(<target> <subdir> [PHYSICS] [SCENES n] [TICKS n])
#    compiles <subdir>/main.cpp and links the shared framework. Binaries land in
#    build/bin (set at the top level).
#      PHYSICS   also link the from-scratch physics engine (Part II onward)
#      SCENES n  how many scenes the number keys offer (default 3)
#      TICKS n   how long the self-test simulates, at 120 ticks a second
#                (default 600 = 5 s)
#
#  Every scene of every chapter becomes a CTest test that runs the demo with no
#  window, checks its physics (App::selfCheck), and leaves a screenshot in
#  build/selftest/. Run just these with:  ctest --test-dir build -L demo -j
# ----------------------------------------------------------------------------
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/selftest")

function(add_chapter target dir)
    cmake_parse_arguments(ARG "PHYSICS" "SCENES;TICKS" "" ${ARGN})
    if(NOT ARG_SCENES)
        set(ARG_SCENES 3)
    endif()
    if(NOT ARG_TICKS)
        set(ARG_TICKS 600)
    endif()

    add_executable(${target} ${dir}/main.cpp)
    target_link_libraries(${target} PRIVATE p3d_common project_warnings)
    if(ARG_PHYSICS)
        target_link_libraries(${target} PRIVATE p3d_physics)
    endif()

    if(PHYS3D_BUILD_TESTS)
        foreach(scene RANGE 1 ${ARG_SCENES})
            add_test(NAME ${target}.scene${scene}
                COMMAND ${target} --selftest --scene ${scene} --frames ${ARG_TICKS}
                        --shot ${target}_${scene}.bmp
                WORKING_DIRECTORY "${CMAKE_BINARY_DIR}/selftest")
            set_tests_properties(${target}.scene${scene} PROPERTIES LABELS demo TIMEOUT 120)
        endforeach()
    endif()
endfunction()

# Part I — Foundations
add_chapter(ch01_hello_sdl3  01-hello-sdl3   SCENES 1)
add_chapter(ch02_vectors     02-vectors      SCENES 1)
add_chapter(ch03_matrices    03-matrices)
add_chapter(ch04_camera      04-camera)
add_chapter(ch05_integration 05-integration)

# Part II — Particles & Forces (link the physics engine)
add_chapter(ch06_particles   06-particles    PHYSICS)
add_chapter(ch07_springs     07-springs      PHYSICS)
add_chapter(ch08_ropes       08-ropes        PHYSICS)
add_chapter(ch09_cloth       09-cloth        PHYSICS)

# Part III — Rigid Bodies
add_chapter(ch10_quaternions 10-quaternions  PHYSICS)
add_chapter(ch11_rigidbody   11-rigidbody    PHYSICS TICKS 2400)

# Part IV — Collision Detection
add_chapter(ch12_broadphase  12-broadphase   PHYSICS)
add_chapter(ch13_narrowphase 13-narrowphase  PHYSICS TICKS 1800)
add_chapter(ch14_sat         14-sat          PHYSICS)
add_chapter(ch15_gjk         15-gjk          PHYSICS)

# Part V — Collision Response. These run longer: a stack that is quietly walking
# itself over, or a pile that never falls asleep, takes a while to show it.
add_chapter(ch16_impulses    16-impulses     PHYSICS TICKS 1200)
add_chapter(ch17_friction    17-friction     PHYSICS TICKS 2400)
add_chapter(ch18_resting     18-resting      PHYSICS TICKS 2400)

# Part VI — Constraints & Joints
add_chapter(ch19_joints      19-joints       PHYSICS TICKS 1800)

# Part VII — Beyond Rigid Bodies
add_chapter(ch20_xpbd        20-xpbd         PHYSICS TICKS 1200)
