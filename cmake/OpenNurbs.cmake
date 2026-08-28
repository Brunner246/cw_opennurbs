# openNURBS is not available through vcpkg, so it is fetched and built from source.
# Only `opennurbsStatic` is consumed; upstream already links Shlwapi/Usp10 and its own
# bundled zlib into that target, which is what supplies zcalloc/zcfree.

include(FetchContent)

# openNURBS still declares a pre-3.5 cmake_minimum_required, which CMake 4.x rejects outright.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)

set(OPENNURBS_BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

FetchContent_Declare(opennurbs
        GIT_REPOSITORY https://github.com/mcneel/opennurbs.git
        GIT_TAG 8.x
        GIT_SHALLOW TRUE
)

# When BUILD_TESTING is on, openNURBS appends opennurbs_plus_testheader.h to its precompiled header -
# and that header ships only with the commercial "plus" sources, not with the public repository.
# Our own include(CTest) must therefore not leak into this subdirectory. unset() afterwards drops the
# shadowing local variable and re-exposes whatever CTest put in the cache.
set(BUILD_TESTING OFF)
FetchContent_MakeAvailable(opennurbs)
unset(BUILD_TESTING)

# Third-party sources are not held to this project's warning policy.
if (MSVC AND TARGET opennurbsStatic)
    target_compile_options(opennurbsStatic PRIVATE /W0)
endif ()
