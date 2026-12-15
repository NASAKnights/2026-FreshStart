#include "gtest/gtest.h"

#include <cmath>

#include "Constants.hpp"
#include "SwerveGeometry.hpp"

using SwerveGeometry::Point;
using SwerveGeometry::Quad;

namespace {
constexpr double k_Tol = 1e-3;

// The 0.55 m placeholder square: FL, FR, BL, BR
constexpr Quad kSquare{{{0.55, 0.55}, {0.55, 0.0}, {0.0, 0.55}, {0.0, 0.0}}};

// Rotate every point about the origin, then shift it
Quad Transform(const Quad &q, double degrees, double dx, double dy)
{
    const double r = degrees * 3.14159265358979323846 / 180.0;
    Quad out = q;
    for (auto &p : out)
    {
        const double x = p.x;
        const double y = p.y;
        p.x = std::cos(r) * x - std::sin(r) * y + dx;
        p.y = std::sin(r) * x + std::cos(r) * y + dy;
    }
    return out;
}

// Wheel layout with the given front-back and left-right size, centered on the origin
Quad Rectangle(double frontBack, double leftRight)
{
    const double a = frontBack / 2.0;
    const double b = leftRight / 2.0;
    return Quad{{{a, b}, {a, -b}, {-a, b}, {-a, -b}}};
}

void ExpectQuadNear(const Quad &actual, const Quad &expected, double tol)
{
    for (size_t i = 0; i < 4; i++)
    {
        EXPECT_NEAR(actual[i].x, expected[i].x, tol) << "point " << i;
        EXPECT_NEAR(actual[i].y, expected[i].y, tol) << "point " << i;
    }
}
} // namespace

TEST(SwerveGeometryTest, ToRobotFrame_UnrotatedSquare)
{
    ExpectQuadNear(SwerveGeometry::ToRobotFrame(kSquare),
                   Quad{{{0.275, 0.275}, {0.275, -0.275}, {-0.275, 0.275}, {-0.275, -0.275}}}, 1e-9);
}

TEST(SwerveGeometryTest, ToRobotFrame_RotatedAndShifted)
{
    ExpectQuadNear(SwerveGeometry::ToRobotFrame(Transform(kSquare, 30.0, 3.0, -2.0)),
                   Quad{{{0.275, 0.275}, {0.275, -0.275}, {-0.275, 0.275}, {-0.275, -0.275}}}, 1e-9);
}

TEST(SwerveGeometryTest, ToRobotFrame_NonSquareRectangle)
{
    ExpectQuadNear(SwerveGeometry::ToRobotFrame(Transform(Rectangle(0.60, 0.50), 100.0, 1.0, 1.0)),
                   Quad{{{0.30, 0.25}, {0.30, -0.25}, {-0.30, 0.25}, {-0.30, -0.25}}}, 1e-9);
}

TEST(SwerveGeometryTest, IsValid_AcceptsRotatedRectangle)
{
    EXPECT_TRUE(SwerveGeometry::IsValid(Transform(kSquare, 30.0, 3.0, -2.0), k_Tol));
    EXPECT_TRUE(SwerveGeometry::IsValid(Transform(Rectangle(0.60, 0.50), 100.0, 1.0, 1.0), k_Tol));
}

TEST(SwerveGeometryTest, IsClockwiseOrder_RejectsSwappedAndMirrored)
{
    EXPECT_TRUE(SwerveGeometry::IsClockwiseOrder(kSquare));

    Quad mirrored = kSquare;
    std::swap(mirrored[0], mirrored[1]); // FL <-> FR
    EXPECT_FALSE(SwerveGeometry::IsClockwiseOrder(mirrored));

    Quad diagonal = kSquare;
    std::swap(diagonal[0], diagonal[3]); // FL <-> BR
    EXPECT_FALSE(SwerveGeometry::IsClockwiseOrder(diagonal));
}

TEST(SwerveGeometryTest, IsRectangle_RejectsMovedCorner)
{
    EXPECT_TRUE(SwerveGeometry::IsRectangle(kSquare, k_Tol));

    Quad moved = kSquare;
    moved[0].x += 0.05;
    EXPECT_FALSE(SwerveGeometry::IsRectangle(moved, k_Tol));
}

TEST(SwerveGeometryTest, ConstantsAreValid)
{
    EXPECT_TRUE(SwerveGeometry::IsValid(DriveConstants::k_WheelCoordinates, DriveConstants::k_GeometryTolerance));
    EXPECT_NEAR(DriveConstants::k_ModuleOffsets[0].x, 0.275, 1e-9);
    EXPECT_NEAR(DriveConstants::k_ModuleOffsets[0].y, 0.275, 1e-9);
}
