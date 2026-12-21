#pragma once

#include <vector>

#include "../math/vector.h"

// eight wide shadow tests and light culling for the cpu direct lighting pass

namespace rad
{
    struct rad_state;

    // structure of arrays copy of rad_state::lightarray holding what the cull
    // and the shadow ray need. padded so an eight wide load at any light stays
    // in bounds
    struct light_cull_table
    {
        std::vector<float> ox, oy, oz;     // origin, moved back to the emitter's plane
        std::vector<float> nx, ny, nz;     // emitter plane normal, 0 = shines all around
        std::vector<float> far_sq;         // beyond this the shadow ray ends at the light origin
        std::vector<float> tx, ty, tz;     // light origin
        std::vector<float> ir, ig, ib;     // intensity
        std::vector<float> area;           // patch area
        std::vector<int> style;
        std::vector<int> flags;            // light_step0 / light_step1 / light_plain
    };

    constexpr int light_step0 = 1;
    constexpr int light_step1 = 2;
    constexpr int light_plain = 4; // a surface light with no cone and no texlight gap
    constexpr float light_cull_margin = 0.25f;

    // false when the cpu has no avx2 or the bsp is too deep for the packet stack
    bool packet_trace_available(const rad_state &state);

    // bit i is set when test_line(start, stop i) != contents_empty, for the
    // lanes set in `lanes`.
    unsigned test_line_blocked8(const rad_state &state, const math::vec3v &start,
                                const float *stop_x, const float *stop_y, const float *stop_z,
                                unsigned lanes);

    // bit i is set when test_line(start, stop i) == contents_sky
    unsigned test_line_sky8(const rad_state &state, const math::vec3v &start,
                            const float *stop_x, const float *stop_y, const float *stop_z,
                            unsigned lanes);

    // appends light * 2 + far for every light in [first, first + count) that
    // may reach the sample, in order. far means the shadow ray is known to end
    // at the light origin
    void cull_lights8(const light_cull_table &table, int first, int count,
                      const math::vec3v &pos, const math::vec3v &normal, int step,
                      std::vector<int> &out);

    // what gather_sample_light multiplies the intensity of a far plain light
    // with, for the lights entries[0 .. count) (count <= 8, light * 2 + far as
    // above). bit i of the result is clear when light i does not contribute
    unsigned shade_lights8(const light_cull_table &table, const int *entries, int count,
                           const math::vec3v &pos, const math::vec3v &normal, float *ratios);
}
