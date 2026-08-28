#include "adapters/OpenNurbsExporter.h"
#include "domain/GeometryDefinition.h"

#include <cmath>
#include <filesystem>
#include <system_error>
#include <utility>

#include <gtest/gtest.h>

#pragma warning(push, 0)
#include <opennurbs_public.h>
#pragma warning(pop)

namespace
{

using cw::domain::ControlPoint;
using cw::domain::CurveKind;
using cw::domain::GeometryDocument;

constexpr double kCircleRadius = 1000.0;
constexpr double kCornerWeight = 0.7071067811865476;

[[nodiscard]] GeometryDocument cubicBezierDocument()
{
    const auto curve = cw::domain::makeCurve(CurveKind::Bezier,
                                             3,
                                             {{.x = 0.0, .y = 0.0, .z = 0.0},
                                              {.x = 1000.0, .y = 0.0, .z = 800.0},
                                              {.x = 2000.0, .y = 1600.0, .z = 800.0},
                                              {.x = 3000.0, .y = 1600.0, .z = 0.0}},
                                             cw::domain::makeBezierKnots(3));
    EXPECT_TRUE(curve.has_value());

    GeometryDocument document;
    document.curves.push_back(*curve);
    return document;
}

[[nodiscard]] GeometryDocument rationalCircleDocument()
{
    constexpr double r = kCircleRadius;
    constexpr double w = kCornerWeight;

    const auto curve = cw::domain::makeCurve(CurveKind::Nurbs,
                                             2,
                                             {{.x = r, .y = 0.0, .z = 0.0, .w = 1.0},
                                              {.x = r, .y = r, .z = 0.0, .w = w},
                                              {.x = 0.0, .y = r, .z = 0.0, .w = 1.0},
                                              {.x = -r, .y = r, .z = 0.0, .w = w},
                                              {.x = -r, .y = 0.0, .z = 0.0, .w = 1.0},
                                              {.x = -r, .y = -r, .z = 0.0, .w = w},
                                              {.x = 0.0, .y = -r, .z = 0.0, .w = 1.0},
                                              {.x = r, .y = -r, .z = 0.0, .w = w},
                                              {.x = r, .y = 0.0, .z = 0.0, .w = 1.0}},
                                             {0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4});
    EXPECT_TRUE(curve.has_value());

    GeometryDocument document;
    document.curves.push_back(*curve);
    return document;
}

[[nodiscard]] GeometryDocument bicubicSurfaceDocument()
{
    std::vector<ControlPoint> controlPoints;
    controlPoints.reserve(16);
    for (int u = 0; u < 4; ++u) {
        for (int v = 0; v < 4; ++v) {
            const double height = (u == 1 || u == 2) && (v == 1 || v == 2) ? 1200.0 : 0.0;
            controlPoints.push_back({.x = u * 1000.0, .y = v * 1000.0, .z = height});
        }
    }

    const std::vector<double> knots{0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0};
    const auto surface = cw::domain::makeSurface(3, 3, 4, 4, controlPoints, knots, knots);
    EXPECT_TRUE(surface.has_value());

    GeometryDocument document;
    document.surfaces.push_back(*surface);
    return document;
}

[[nodiscard]] const ON_NurbsCurve *firstNurbsCurve(const ONX_Model &aModel)
{
    ONX_ModelComponentIterator iterator(aModel, ON_ModelComponent::Type::ModelGeometry);
    for (const ON_ModelComponent *component = iterator.FirstComponent(); component != nullptr;
         component = iterator.NextComponent()) {
        const auto *const geometryComponent = ON_ModelGeometryComponent::Cast(component);
        if (geometryComponent == nullptr) {
            continue;
        }

        if (const auto *const curve = ON_NurbsCurve::Cast(geometryComponent->Geometry(nullptr)); curve != nullptr) {
            return curve;
        }
    }

    return nullptr;
}

struct SurfaceCorner final
{
    double uNormalized{};
    double vNormalized{};
    ON_3dPoint point;
};

/// bicubicSurfaceDocument() lays its 4x4 grid over a 3000 x 3000 footprint and lifts only the four
/// inner control points, so every corner control point sits flat at z = 0.
const SurfaceCorner kExpectedCorners[]{
    {.uNormalized = 0.0, .vNormalized = 0.0, .point = ON_3dPoint(0.0, 0.0, 0.0)},
    {.uNormalized = 0.0, .vNormalized = 1.0, .point = ON_3dPoint(0.0, 3000.0, 0.0)},
    {.uNormalized = 1.0, .vNormalized = 0.0, .point = ON_3dPoint(3000.0, 0.0, 0.0)},
    {.uNormalized = 1.0, .vNormalized = 1.0, .point = ON_3dPoint(3000.0, 3000.0, 0.0)}};

[[nodiscard]] const ON_Brep *firstBrep(const ONX_Model &aModel)
{
    ONX_ModelComponentIterator iterator(aModel, ON_ModelComponent::Type::ModelGeometry);
    for (const ON_ModelComponent *component = iterator.FirstComponent(); component != nullptr;
         component = iterator.NextComponent()) {
        const auto *const geometryComponent = ON_ModelGeometryComponent::Cast(component);
        if (geometryComponent == nullptr) {
            continue;
        }

        if (const auto *const brep = ON_Brep::Cast(geometryComponent->Geometry(nullptr)); brep != nullptr) {
            return brep;
        }
    }

    return nullptr;
}

/// A patch written as a top-level surface object instead of a brep is exactly the defect that made
/// cadwork import nothing, so the tests have to be able to spot one.
[[nodiscard]] const ON_NurbsSurface *firstTopLevelNurbsSurface(const ONX_Model &aModel)
{
    ONX_ModelComponentIterator iterator(aModel, ON_ModelComponent::Type::ModelGeometry);
    for (const ON_ModelComponent *component = iterator.FirstComponent(); component != nullptr;
         component = iterator.NextComponent()) {
        const auto *const geometryComponent = ON_ModelGeometryComponent::Cast(component);
        if (geometryComponent == nullptr) {
            continue;
        }

        if (const auto *const surface = ON_NurbsSurface::Cast(geometryComponent->Geometry(nullptr));
            surface != nullptr) {
            return surface;
        }
    }

    return nullptr;
}

/// The NURBS surface the brep's single face was built from.
[[nodiscard]] const ON_NurbsSurface *faceSurface(const ON_Brep &aBrep)
{
    const ON_BrepFace *const face = aBrep.Face(0);
    return face != nullptr ? ON_NurbsSurface::Cast(face->SurfaceOf()) : nullptr;
}

[[nodiscard]] int layerCount(const ONX_Model &aModel)
{
    int count = 0;
    ONX_ModelComponentIterator iterator(aModel, ON_ModelComponent::Type::Layer);
    for (const ON_ModelComponent *component = iterator.FirstComponent(); component != nullptr;
         component = iterator.NextComponent()) {
        ++count;
    }

    return count;
}

[[nodiscard]] double distanceFromOrigin(const ON_3dPoint &aPoint)
{
    return std::sqrt(aPoint.x * aPoint.x + aPoint.y * aPoint.y + aPoint.z * aPoint.z);
}

} // namespace

/// Every test writes a real .3dm and reads it back through openNURBS itself - a file that merely
/// "did not throw" proves nothing about the knot and weight plumbing.
class OpenNurbsExporterTest: public ::testing::Test
{
protected:
    void SetUp() override
    {
        ON::Begin();
        mTargetFile = std::filesystem::temp_directory_path() /
            (std::string("cw_opennurbs_") + ::testing::UnitTest::GetInstance()->current_test_info()->name() + ".3dm");
    }

    void TearDown() override
    {
        std::error_code error;
        std::filesystem::remove(mTargetFile, error);
    }

    void writeAndRead(const GeometryDocument &aDocument, ONX_Model &aModel)
    {
        const cw::adapters::OpenNurbsExporter exporter;

        const auto exported = exporter.exportDocument(aDocument, mTargetFile);
        ASSERT_TRUE(exported.has_value()) << exported.error();
        ASSERT_TRUE(aModel.Read(mTargetFile.wstring().c_str()));
    }

    std::filesystem::path mTargetFile;
};

TEST_F(OpenNurbsExporterTest, CubicBezierRoundTripsWithItsDegree)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(cubicBezierDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    EXPECT_EQ(curve->Degree(), 3);
}

TEST_F(OpenNurbsExporterTest, CubicBezierRoundTripsWithFourControlPoints)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(cubicBezierDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    EXPECT_EQ(curve->CVCount(), 4);
}

TEST_F(OpenNurbsExporterTest, ExportedKnotCountFollowsTheOpenNurbsConvention)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(cubicBezierDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    // openNURBS drops the two superfluous outer knots the domain vector carries.
    EXPECT_EQ(curve->KnotCount(), curve->CVCount() + curve->Degree() - 1);
}

TEST_F(OpenNurbsExporterTest, NonRationalCurveRoundTripsAsNonRational)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(cubicBezierDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    EXPECT_FALSE(curve->IsRational());
}

TEST_F(OpenNurbsExporterTest, RationalCircleRoundTripsAsRational)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(rationalCircleDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    EXPECT_TRUE(curve->IsRational());
}

TEST_F(OpenNurbsExporterTest, RationalCircleEvaluatesToAConstantRadius)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(rationalCircleDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    const ON_Interval domain = curve->Domain();
    for (int i = 0; i <= 16; ++i) {
        const double parameter = domain.ParameterAt(static_cast<double>(i) / 16.0);
        EXPECT_NEAR(distanceFromOrigin(curve->PointAt(parameter)), kCircleRadius, 1e-6) << "at sample " << i;
    }
}

TEST_F(OpenNurbsExporterTest, ExportedCurveIsValidAccordingToOpenNurbs)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(rationalCircleDocument(), model));

    const ON_NurbsCurve *const curve = firstNurbsCurve(model);
    ASSERT_NE(curve, nullptr);

    EXPECT_TRUE(curve->IsValid());
}

/// cadwork's Rhino reader builds its bodies from BREP topology, so a patch written as a bare surface
/// object imports as nothing at all. These two tests are the regression cover for that.
TEST_F(OpenNurbsExporterTest, SurfaceIsWrittenAsABrep)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    EXPECT_NE(firstBrep(model), nullptr);
}

TEST_F(OpenNurbsExporterTest, SurfaceIsNotWrittenAsATopLevelSurfaceObject)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    EXPECT_EQ(firstTopLevelNurbsSurface(model), nullptr);
}

TEST_F(OpenNurbsExporterTest, SurfaceBrepHasExactlyOneFace)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    EXPECT_EQ(brep->m_F.Count(), 1);
}

TEST_F(OpenNurbsExporterTest, SurfaceBrepHasASingleOuterLoop)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    EXPECT_EQ(brep->m_L.Count(), 1);
}

/// The natural boundary of an untrimmed patch: four trims and four edges along south, east, north and
/// west, joining the four corner vertices.
TEST_F(OpenNurbsExporterTest, SurfaceBrepHasFourBoundaryTrims)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    EXPECT_EQ(brep->m_T.Count(), 4);
}

TEST_F(OpenNurbsExporterTest, SurfaceBrepHasFourBoundaryEdges)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    EXPECT_EQ(brep->m_E.Count(), 4);
}

TEST_F(OpenNurbsExporterTest, SurfaceBrepHasFourCornerVertices)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    EXPECT_EQ(brep->m_V.Count(), 4);
}

TEST_F(OpenNurbsExporterTest, ExportedSurfaceBrepIsValidAccordingToOpenNurbs)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    EXPECT_TRUE(brep->IsValid());
}

TEST_F(OpenNurbsExporterTest, SurfaceRoundTripsWithBothDegrees)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    const ON_NurbsSurface *const surface = faceSurface(*brep);
    ASSERT_NE(surface, nullptr);

    EXPECT_EQ(std::make_pair(surface->Degree(0), surface->Degree(1)), std::make_pair(3, 3));
}

TEST_F(OpenNurbsExporterTest, SurfaceRoundTripsWithBothKnotVectors)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    const ON_NurbsSurface *const surface = faceSurface(*brep);
    ASSERT_NE(surface, nullptr);

    EXPECT_EQ(std::make_pair(surface->KnotCount(0), surface->KnotCount(1)), std::make_pair(6, 6));
}

/// A clamped patch interpolates its corner control points, so evaluating the face at the four domain
/// corners proves the control grid survived the brep wrapping in the right orientation.
TEST_F(OpenNurbsExporterTest, SurfaceBrepCornersMatchTheCornerControlPoints)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    const ON_Brep *const brep = firstBrep(model);
    ASSERT_NE(brep, nullptr);

    const ON_BrepFace *const face = brep->Face(0);
    ASSERT_NE(face, nullptr);

    const ON_Interval uDomain = face->Domain(0);
    const ON_Interval vDomain = face->Domain(1);

    for (const auto &[uNormalized, vNormalized, expected] : kExpectedCorners) {
        const ON_3dPoint evaluated = face->PointAt(uDomain.ParameterAt(uNormalized), vDomain.ParameterAt(vNormalized));
        EXPECT_LT(evaluated.DistanceTo(expected), 1e-6) << "at corner (" << uNormalized << ", " << vNormalized << ")";
    }
}

/// Object attributes reference a layer by index and default to index 0, so a model without a layer
/// table hands every reader a dangling reference.
TEST_F(OpenNurbsExporterTest, WrittenModelCarriesADefaultLayer)
{
    ONX_Model model;
    ASSERT_NO_FATAL_FAILURE(writeAndRead(bicubicSurfaceDocument(), model));

    EXPECT_GT(layerCount(model), 0);
}
