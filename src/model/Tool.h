#pragma once

// Basic data model for machining parameters.
// Header-only and dependency-free so every module can include it.

namespace cam {

// A 3D point (millimeters).
struct Point3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// A 2D point on the machining plane (XY), used for contour offsetting.
struct Point2
{
    double x = 0.0;
    double y = 0.0;
};

// Flat end mill definition (most common for contour milling on a machining center).
struct Tool
{
    int    number       = 1;     // T number, e.g. T1
    double diameter     = 6.0;   // mm
    double fluteLength  = 20.0;  // mm (optional, for future collision checks)
    double cornerRadius = 0.0;   // mm, 0 = flat end mill

    double radius() const { return diameter * 0.5; }
};

// Cutting parameters used to build the toolpath and G-code.
struct MachiningParams
{
    double safeZ        = 5.0;   // mm, rapid/clearance plane above stock
    double cutDepth     = 2.0;   // mm, depth of cut per pass (Z step down)
    double stockTopZ    = 0.0;   // mm, Z of stock top surface
    double finalZ       = -5.0;  // mm, final bottom Z
    double feedRate     = 500.0; // mm/min, cutting feed (F)
    double plungeFeed   = 200.0; // mm/min, vertical plunge feed
    double spindleSpeed = 6000;  // rpm (S)
    bool   climbMilling = true;  // true = climb (conventional = false)
};

} // namespace cam
