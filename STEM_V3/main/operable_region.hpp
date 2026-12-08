#pragma once

// Operable range of the seat axis M3, as a polygon, for routing pose moves
// around its edges (route_planner.hpp). GENERATED - do not edit by hand.
//
// Rev E (7 Dec 2026): from the Rev E clearance region (operable_range.hpp kRegion,
// which is the Rev C encoder bounds and the combined-CAD clearances in M3): shrunk by
// 2 mm for the visibility outline, by 6 mm for the waypoints. Rev D: the Rev C region
// clipped to the box x 20..220, y 216..442. Redo it if the bounds, the clearances or
// the calibration change - the console's REGION / REGION_VIS / REGION_WAYPOINTS hold the
// same data. The planner still checks every path point against the exact OperableRange
// (region and the tilt limits included); these outlines only choose the route.

#include <array>

namespace stem::region {

struct Point {
  float x;
  float y;
};

/// Region shrunk by 2 mm: a route segment must stay inside it.
inline constexpr std::array<Point, 36> kVisibility{{
    {-38.4f, 368.3f},
    {-39.0f, 423.8f},
    {-37.0f, 427.2f},
    {-35.0f, 460.4f},
    {-27.0f, 494.2f},
    {-13.0f, 524.4f},
    {1.8f, 543.0f},
    {25.8f, 559.0f},
    {51.7f, 567.0f},
    {86.4f, 569.0f},
    {97.8f, 566.9f},
    {101.0f, 560.3f},
    {106.6f, 556.2f},
    {152.8f, 544.8f},
    {190.3f, 531.3f},
    {220.4f, 516.9f},
    {243.2f, 504.4f},
    {246.9f, 500.4f},
    {268.9f, 458.3f},
    {285.0f, 406.3f},
    {287.0f, 379.2f},
    {289.0f, 375.8f},
    {287.0f, 321.8f},
    {279.7f, 291.0f},
    {247.2f, 287.0f},
    {208.5f, 274.7f},
    {178.1f, 260.5f},
    {140.1f, 234.8f},
    {109.2f, 246.8f},
    {88.2f, 251.0f},
    {51.8f, 251.0f},
    {39.1f, 248.9f},
    {5.5f, 237.1f},
    {-18.6f, 246.8f},
    {-23.0f, 253.8f},
    {-33.0f, 307.8f}
}};

/// Concave corners of the region shrunk by 6 mm: the waypoints a route bends at.
inline constexpr std::array<Point, 3> kWaypoints{{
    {104.9f, 552.5f},
    {88.6f, 255.0f},
    {38.1f, 252.8f}
}};

} // namespace stem::region
