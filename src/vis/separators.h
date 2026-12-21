#pragma once

#include "internal.h"

namespace vis
{
    constexpr int max_batch_points = 8;

    // what find_separators found for one source edge
    enum class separator_result : unsigned char
    {
        none,   // no pass point forms a separator
        found,  // planes[] holds it, facing away from the source
        unsure, // too close to an epsilon: run the scalar scans for this edge
    };

    struct separator_batch
    {
        separator_result result[max_batch_points];
        plane planes[max_batch_points];
    };

    // true when the cpu can run find_separators
    bool separators_available();

    // the scalar scans of clip_to_separators for every source edge at once.
    // both windings need 3 to max_batch_points points
    void find_separators(const winding &source, const winding &pass, separator_batch &out);
}
