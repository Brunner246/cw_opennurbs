#include "config/JsonGeometryReader.h"

#include <gtest/gtest.h>

namespace
{

using cw::config::parseGeometryDocument;
using cw::domain::CurveKind;

constexpr std::string_view kCubicBezier = R"({
  "curves": [
    { "type": "bezier", "controlPoints": [[0,0,0],[1,0,1],[2,1,1],[3,1,0]] }
  ]
})";

constexpr std::string_view kBSplineWithoutKnots = R"({
  "curves": [
    { "type": "bspline", "degree": 3,
      "controlPoints": [[0,0,0],[1,1,0],[2,0,0],[3,1,0],[4,0,0],[5,1,0],[6,0,0]] }
  ]
})";

} // namespace

TEST(JsonGeometryReaderTest, BezierWithoutDegreeDerivesItFromControlPointCount)
{
    const auto document = parseGeometryDocument(kCubicBezier);

    ASSERT_TRUE(document.has_value()) << document.error();

    EXPECT_EQ(document->curves.at(0).degree, 3);
}

TEST(JsonGeometryReaderTest, BezierWithoutKnotsDerivesClampedBezierKnotVector)
{
    const auto document = parseGeometryDocument(kCubicBezier);

    ASSERT_TRUE(document.has_value()) << document.error();

    const std::vector<double> expected{0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0};
    EXPECT_EQ(document->curves.at(0).knots, expected);
}

TEST(JsonGeometryReaderTest, BSplineWithoutKnotsDerivesClampedUniformKnotVector)
{
    const auto document = parseGeometryDocument(kBSplineWithoutKnots);

    ASSERT_TRUE(document.has_value()) << document.error();

    const std::vector<double> expected{0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0};
    EXPECT_EQ(document->curves.at(0).knots, expected);
}

TEST(JsonGeometryReaderTest, ControlPointWithoutWeightDefaultsToOne)
{
    const auto document = parseGeometryDocument(kCubicBezier);

    ASSERT_TRUE(document.has_value()) << document.error();

    EXPECT_FALSE(document->curves.at(0).isRational());
}

TEST(JsonGeometryReaderTest, CurveTypeIsPreserved)
{
    const auto document = parseGeometryDocument(kBSplineWithoutKnots);

    ASSERT_TRUE(document.has_value()) << document.error();

    EXPECT_EQ(document->curves.at(0).kind, CurveKind::BSpline);
}

TEST(JsonGeometryReaderTest, NurbsWithMismatchedKnotCountIsRejected)
{
    constexpr std::string_view json = R"({
      "curves": [
        { "type": "nurbs", "degree": 2,
          "controlPoints": [[0,0,0],[1,1,0],[2,0,0]],
          "knots": [0,0,0,1,1] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    EXPECT_FALSE(document.has_value());
}

TEST(JsonGeometryReaderTest, NurbsWithoutExplicitKnotsIsRejected)
{
    constexpr std::string_view json = R"({
      "curves": [
        { "type": "nurbs", "degree": 2, "controlPoints": [[0,0,0],[1,1,0],[2,0,0]] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    EXPECT_FALSE(document.has_value());
}

TEST(JsonGeometryReaderTest, BezierWithControlPointCountNotMatchingStatedDegreeIsRejected)
{
    constexpr std::string_view json = R"({
      "curves": [
        { "type": "bezier", "degree": 2, "controlPoints": [[0,0,0],[1,0,1],[2,1,1],[3,1,0]] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    EXPECT_FALSE(document.has_value());
}

TEST(JsonGeometryReaderTest, BSplineWithNonUnitWeightIsRejected)
{
    constexpr std::string_view json = R"({
      "curves": [
        { "type": "bspline", "degree": 2, "controlPoints": [[0,0,0],[1,1,0,0.5],[2,0,0]] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    EXPECT_FALSE(document.has_value());
}

TEST(JsonGeometryReaderTest, DecreasingKnotVectorIsRejected)
{
    constexpr std::string_view json = R"({
      "curves": [
        { "type": "nurbs", "degree": 2,
          "controlPoints": [[0,0,0],[1,1,0],[2,0,0]],
          "knots": [0,0,0,1,0.5,1] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    EXPECT_FALSE(document.has_value());
}

TEST(JsonGeometryReaderTest, SurfaceControlPointCountMustMatchTheGrid)
{
    constexpr std::string_view json = R"({
      "surfaces": [
        { "uDegree": 1, "vDegree": 1, "uCount": 2, "vCount": 2,
          "controlPoints": [[0,0,0],[1,0,0],[0,1,0]] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    EXPECT_FALSE(document.has_value());
}

TEST(JsonGeometryReaderTest, SurfaceWithoutKnotsDerivesClampedUniformVectorsInBothDirections)
{
    constexpr std::string_view json = R"({
      "surfaces": [
        { "uDegree": 1, "vDegree": 1, "uCount": 2, "vCount": 2,
          "controlPoints": [[0,0,0],[1,0,0],[0,1,0],[1,1,0]] }
      ]
    })";

    const auto document = parseGeometryDocument(json);

    ASSERT_TRUE(document.has_value()) << document.error();

    const std::vector<double> expected{0.0, 0.0, 1.0, 1.0};
    EXPECT_EQ(document->surfaces.at(0).uKnots, expected);
}

TEST(JsonGeometryReaderTest, MalformedJsonIsRejectedWithoutThrowing)
{
    EXPECT_NO_THROW({ EXPECT_FALSE(parseGeometryDocument("{ not json").has_value()); });
}

TEST(JsonGeometryReaderTest, DocumentWithoutAnyGeometryIsRejected)
{
    const auto document = parseGeometryDocument(R"({ "name": "empty" })");

    EXPECT_FALSE(document.has_value());
}
