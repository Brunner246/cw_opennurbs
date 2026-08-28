cmake_minimum_required(VERSION 3.28)
# C is needed for zlib that openNURBS bundles
project(cw_opennurbs VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(CTest)
include(OpenNurbs)
include(DeployToCadwork)

find_package(CwAPI3D CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)


add_library(cw_opennurbs_core STATIC
        src/domain/GeometryDefinition.cpp
        src/config/JsonGeometryReader.cpp
        src/adapters/OpenNurbsExporter.cpp
)
add_library(cw_opennurbs::core ALIAS cw_opennurbs_core)

target_include_directories(cw_opennurbs_core PUBLIC src)

target_link_libraries(cw_opennurbs_core
        PUBLIC
        nlohmann_json::nlohmann_json
        opennurbsStatic
)

add_library(cw_opennurbs SHARED
        src/adapters/CadworkRhinoImporter.cpp
        src/Plugin.cpp
)

target_link_libraries(cw_opennurbs
        PRIVATE
        cw_opennurbs::core
        CwAPI3D::CwAPI3D
)

target_compile_definitions(cw_opennurbs PRIVATE
        CWAPI3D_PLUGIN_NAME=L"cw_opennurbs"
        CWAPI3D_AUTHOR_NAME=L"Michael Brunner"
        CWAPI3D_AUTHOR_EMAIL=L"brunner@cadwork.swiss"
)

if (MSVC)
    target_compile_options(cw_opennurbs_core PRIVATE /W4 /WX)
    target_compile_options(cw_opennurbs PRIVATE /W4 /WX)
endif ()

deploy_to_cadwork(cw_opennurbs)

if (BUILD_TESTING)
    add_subdirectory(tests)
endif ()
