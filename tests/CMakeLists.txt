find_package(GTest CONFIG REQUIRED)

add_executable(cw_opennurbs_tests
        JsonGeometryReaderTest.cpp
        OpenNurbsExporterTest.cpp
)

target_link_libraries(cw_opennurbs_tests
        PRIVATE
        cw_opennurbs_core
        GTest::gtest
        GTest::gtest_main
)

if (MSVC)
    target_compile_options(cw_opennurbs_tests PRIVATE /W4 /WX)
endif ()

include(GoogleTest)
gtest_discover_tests(cw_opennurbs_tests)
