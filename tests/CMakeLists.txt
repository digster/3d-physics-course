# ----------------------------------------------------------------------------
#  tests/ — doctest unit tests, registered with CTest.
#  The tests do NOT link the SDL-dependent common library. The math is header-only,
#  and the pieces of the renderer worth testing (mesh generators, triangle
#  splitting) are kept free of SDL. This keeps the unit tests fast and free of any
#  windowing requirement.
# ----------------------------------------------------------------------------
add_executable(p3d_tests
    test_main.cpp
    test_math.cpp
    test_integration.cpp
    test_physics.cpp
    test_rigidbody.cpp
    test_collision.cpp
    test_solver.cpp
    test_joints.cpp
    test_softbody.cpp
    test_render.cpp)

target_include_directories(p3d_tests PRIVATE ${CMAKE_SOURCE_DIR})
# test_physics.cpp exercises the force generators (forces.cpp), so it links the
# physics engine. p3d_physics has no SDL dependency, keeping the tests headless.
target_link_libraries(p3d_tests PRIVATE doctest::doctest p3d_physics p3d_mesh project_warnings)

add_test(NAME unit_tests COMMAND p3d_tests)

# The tutorial pages: links, sidebar manifest, page shape. Skipped without Node.
find_program(NODE_EXECUTABLE node)
if(NODE_EXECUTABLE)
    add_test(NAME docs COMMAND ${NODE_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/check_docs.mjs)
endif()
