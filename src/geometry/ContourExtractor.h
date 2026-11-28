#pragma once

// Post-processing of the loops returned by StepImporter.
//
// StepImporter already returns discretised loops; this module applies the
// CAM-specific filtering and orientation rules that the toolpath needs:
//
//   * pick the outer boundary of the part (largest area)
//   * normalise winding to counter-clockwise
//   * optionally drop holes whose area is below a threshold
//
// Keeping this separate means the OCCT-dependent code stays in StepImporter
// while the geometric policy stays testable without OpenCASCADE.

#include <vector>

#include "geometry/StepImporter.h"
#include "model/Tool.h"

namespace cam {

struct ContourSelection
{
    bool                     ok = false;
    std::string              error;
    Contour                  outer;              // largest CCW outer loop
    std::vector<Contour>     holes;              // CCW inner loops
};

class ContourExtractor
{
public:
    ContourExtractor() = default;

    // Chooses the contour to machine from an import result.
    //
    // minHoleArea : holes smaller than this (mm^2) are ignored; a 6 mm cutter
    //               cannot enter a hole much smaller than its diameter anyway.
    static ContourSelection select(const StepImportResult& imported,
                                   double minHoleArea = 1.0);
};

} // namespace cam