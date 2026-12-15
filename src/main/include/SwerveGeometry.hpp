// Copyright (c) FRC Team 122. All Rights Reserved.

#pragma once

#include <array>

/**
 * @brief Compile-time geometry of the four swerve wheels.
 *
 * The wheel coordinates are given in any shared frame (it may be rotated), in the order
 * front-left, front-right, back-left, back-right. From them this file derives each wheel's
 * position relative to the robot's center, in the robot frame (+x forward, +y left), and
 * checks that the coordinates are a rectangle listed in the right order.
 *
 * Everything is constexpr and uses plain doubles (meters) with no WPILib units, so it can be
 * evaluated at compile time and also called from tests with deliberately bad inputs.
 */
namespace SwerveGeometry {

struct Point {
  double x;
  double y;
};

/// Four wheel positions in the order front-left, front-right, back-left, back-right
using Quad = std::array<Point, 4>;

namespace detail {
constexpr double Abs(double v) { return v < 0.0 ? -v : v; }

/// Newton iteration, so nothing depends on the toolchain supporting constexpr std::sqrt
constexpr double Sqrt(double v) {
  if (v <= 0.0) {
    return 0.0;
  }
  double x = v > 1.0 ? v : 1.0;
  for (int i = 0; i < 100; i++) {
    x = 0.5 * (x + v / x);
  }
  return x;
}

constexpr Point Sub(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
constexpr double Dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
constexpr double Cross(Point a, Point b) { return a.x * b.y - a.y * b.x; }
constexpr double Length(Point a) { return Sqrt(Dot(a, a)); }

constexpr int FL = 0;
constexpr int FR = 1;
constexpr int BL = 2;
constexpr int BR = 3;
}  // namespace detail

/// Average of the four points. For a rectangle this is the midpoint of its diagonals.
constexpr Point Centroid(const Quad& q) {
  return {(q[0].x + q[1].x + q[2].x + q[3].x) / 4.0,
          (q[0].y + q[1].y + q[2].y + q[3].y) / 4.0};
}

/**
 * @brief Re-expresses the wheel positions relative to the center, in the robot frame.
 *
 * The robot's front direction is the vector from the midpoint of the back wheels to the midpoint
 * of the front wheels. Rotating so that vector points along +x puts +y on the robot's left.
 */
constexpr Quad ToRobotFrame(const Quad& q) {
  using namespace detail;
  const Point center = Centroid(q);

  const Point frontMid{(q[FL].x + q[FR].x) / 2.0, (q[FL].y + q[FR].y) / 2.0};
  const Point backMid{(q[BL].x + q[BR].x) / 2.0, (q[BL].y + q[BR].y) / 2.0};
  const Point front = Sub(frontMid, backMid);
  const double length = Length(front);
  const Point u{front.x / length, front.y / length};

  Quad out = q;
  for (int i = 0; i < 4; i++) {
    const Point d = Sub(q[i], center);
    out[i] = {u.x * d.x + u.y * d.y, -u.y * d.x + u.x * d.y};
  }
  return out;
}

/// True if the four points form a rectangle (any rotation), within tol meters.
constexpr bool IsRectangle(const Quad& q, double tol) {
  using namespace detail;
  // Opposite corners sum to the same point (a parallelogram)
  const double sumX = Abs((q[FL].x + q[BR].x) - (q[FR].x + q[BL].x));
  const double sumY = Abs((q[FL].y + q[BR].y) - (q[FR].y + q[BL].y));
  // Equal diagonals make the parallelogram a rectangle
  const double diagonals = Abs(Length(Sub(q[FL], q[BR])) - Length(Sub(q[FR], q[BL])));
  // Adjacent sides are perpendicular: the part of one side along the other is within tol
  const Point a = Sub(q[FR], q[FL]);
  const Point b = Sub(q[BR], q[FR]);
  const double lengthB = Length(b);
  const bool perpendicular = lengthB > 0.0 && Abs(Dot(a, b)) <= tol * lengthB;

  return sumX <= tol && sumY <= tol && diagonals <= tol && perpendicular;
}

/// True if going front-left -> front-right -> back-right -> back-left runs clockwise seen from above.
constexpr bool IsClockwiseOrder(const Quad& q) {
  using namespace detail;
  return Cross(Sub(q[FR], q[FL]), Sub(q[BR], q[FR])) < 0.0;
}

/// A valid layout is a rectangle listed in the right order.
constexpr bool IsValid(const Quad& q, double tol) { return IsRectangle(q, tol) && IsClockwiseOrder(q); }

}  // namespace SwerveGeometry
