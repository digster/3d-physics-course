# ----------------------------------------------------------------------------
#  common/ — the reusable framework library shared by every chapter.
#  Header-only parts (math/, camera, color) need no compilation; the .cpp files
#  below carry the renderer, meshes, debug draw, and the app loop.
# ----------------------------------------------------------------------------
# Pure geometry: no SDL, so the unit tests can link it and stay headless.
add_library(p3d_mesh render/mesh.cpp)
target_include_directories(p3d_mesh PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(p3d_mesh PRIVATE project_warnings)

if(NOT PHYS3D_BUILD_DEMOS)
    return()    # everything below needs SDL
endif()

add_library(p3d_common
    render/renderer3d.cpp
    render/debug_draw.cpp
    app.cpp)

# Expose the project root as an include root so consumers write
# `#include "common/app.hpp"`. SDL3 is PUBLIC because app.hpp includes SDL.
target_include_directories(p3d_common PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(p3d_common
    PUBLIC  SDL3::SDL3 p3d_mesh
    PRIVATE project_warnings)
