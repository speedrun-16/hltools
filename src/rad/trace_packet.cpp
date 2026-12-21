#include "trace_packet.h"

#include <cmath>

#include "internal.h"
#include "../common/cpu.h"

#if HLTOOLS_AVX2_KERNELS
#include <immintrin.h>
#endif

// test_line for eight segments at once, answering only "is it blocked"
//
// test_line walks the leaves a segment crosses in order and stops at the first
// one that decides the answer. whether that answer is contents_empty does not
// depend on the order: the segment is blocked exactly when some leaf it
// crosses is solid or sky, or when two of them hold different contents. which
// leaves it crosses is fixed by the splits on the way down, and those are
// evaluated here lane by lane with the scalar operations in the scalar order.
// so a packet may visit leaves in any order, share the nodes its lanes have in
// common, and still agree with test_line on every segment

namespace rad
{
#if HLTOOLS_AVX2_KERNELS
    namespace
    {
        constexpr int packet_stack_size = 128;
        constexpr int sky_stack_size = packet_stack_size * 3; // a node can leave three frames

        struct alignas(32) packet_frame
        {
            __m256 sx, sy, sz, ex, ey, ez;
            int node;
            unsigned mask;
        };

        HLTOOLS_TARGET_AVX2 inline __m256 lane_mask(unsigned mask)
        {
            const __m256i bits = _mm256_setr_epi32(1, 2, 4, 8, 16, 32, 64, 128);
            return _mm256_castsi256_ps(_mm256_cmpeq_epi32(
                _mm256_and_si256(_mm256_set1_epi32((int)mask), bits), bits));
        }

        // the signed distances of both segment ends to a node's plane
        HLTOOLS_TARGET_AVX2 inline void plane_distances(const tnode &tn, const __m256 &sx, const __m256 &sy,
                                                        const __m256 &sz, const __m256 &ex, const __m256 &ey,
                                                        const __m256 &ez, __m256 &front, __m256 &back)
        {
            const __m256 dist = _mm256_set1_ps(tn.dist);
            switch (tn.type)
            {
            case plane_x:
                front = _mm256_sub_ps(sx, dist);
                back = _mm256_sub_ps(ex, dist);
                break;
            case plane_y:
                front = _mm256_sub_ps(sy, dist);
                back = _mm256_sub_ps(ey, dist);
                break;
            case plane_z:
                front = _mm256_sub_ps(sz, dist);
                back = _mm256_sub_ps(ez, dist);
                break;
            default:
            {
                const __m256 nx = _mm256_set1_ps(tn.normal[0]);
                const __m256 ny = _mm256_set1_ps(tn.normal[1]);
                const __m256 nz = _mm256_set1_ps(tn.normal[2]);
                front = _mm256_sub_ps(
                    _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(sx, nx), _mm256_mul_ps(sy, ny)),
                                  _mm256_mul_ps(sz, nz)), dist);
                back = _mm256_sub_ps(
                    _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(ex, nx), _mm256_mul_ps(ey, ny)),
                                  _mm256_mul_ps(ez, nz)), dist);
                break;
            }
            }
        }
    }

    bool packet_trace_available(const rad_state &state)
    {
        static const bool avx2 = cpu::has_avx2();
        return avx2 && state.tnode_depth < packet_stack_size;
    }

    HLTOOLS_TARGET_AVX2 unsigned test_line_blocked8(const rad_state &state, const vec3v &start,
                                                    const float *stop_x, const float *stop_y,
                                                    const float *stop_z, unsigned lanes)
    {
        const tnode *const tnodes = state.tnodes.data();
        const __m256 half_eps = _mm256_set1_ps(0.02f); // as in test_line
        const __m256 neg_half_eps = _mm256_set1_ps(-0.02f);
        const __m256 eps = _mm256_set1_ps(0.04f);
        const __m256 abs_mask = _mm256_castsi256_ps(_mm256_set1_epi32(0x7FFFFFFF));
        const __m256 zero = _mm256_setzero_ps();
        const __m256 one = _mm256_set1_ps(1.0f);

        packet_frame stack[packet_stack_size];
        int depth = 0;

        __m256 sx = _mm256_set1_ps(start[0]);
        __m256 sy = _mm256_set1_ps(start[1]);
        __m256 sz = _mm256_set1_ps(start[2]);
        __m256 ex = _mm256_loadu_ps(stop_x);
        __m256 ey = _mm256_loadu_ps(stop_y);
        __m256 ez = _mm256_loadu_ps(stop_z);

        __m256i linecontent = _mm256_setzero_si256();
        unsigned blocked = 0;
        unsigned mask = lanes;
        int node = 0;

        for (;;)
        {
            while (node >= 0)
            {
                const tnode *tn = &tnodes[(size_t)node];
                __m256 front, back;
                plane_distances(*tn, sx, sy, sz, ex, ey, ez, front, back);

                // both ends beyond the plane on one side
                const unsigned in_front = mask & (unsigned)_mm256_movemask_ps(
                    _mm256_and_ps(_mm256_cmp_ps(front, half_eps, _CMP_GT_OQ),
                                  _mm256_cmp_ps(back, half_eps, _CMP_GT_OQ)));
                if (in_front == mask)
                {
                    node = tn->children[0];
                    continue;
                }
                const unsigned behind = mask & (unsigned)_mm256_movemask_ps(
                    _mm256_and_ps(_mm256_cmp_ps(front, neg_half_eps, _CMP_LT_OQ),
                                  _mm256_cmp_ps(back, neg_half_eps, _CMP_LT_OQ)));
                if (behind == mask)
                {
                    node = tn->children[1];
                    continue;
                }

                packet_frame &far_frame = stack[depth];
                const unsigned crossing = mask & ~(in_front | behind);
                if (!crossing)
                {
                    far_frame.sx = sx;
                    far_frame.sy = sy;
                    far_frame.sz = sz;
                    far_frame.ex = ex;
                    far_frame.ey = ey;
                    far_frame.ez = ez;
                    far_frame.node = tn->children[1];
                    far_frame.mask = behind;
                    depth++;
                    node = tn->children[0];
                    mask = in_front;
                    continue;
                }

                // lanes that lie in the plane take both children with the
                // whole segment; the others are cut at the plane
                const __m256 coplanar = _mm256_and_ps(
                    _mm256_cmp_ps(_mm256_and_ps(front, abs_mask), eps, _CMP_LE_OQ),
                    _mm256_cmp_ps(_mm256_and_ps(back, abs_mask), eps, _CMP_LE_OQ));
                const __m256 cut = _mm256_andnot_ps(coplanar, lane_mask(crossing));

                const __m256 diff = _mm256_sub_ps(front, back);
                __m256 frac = _mm256_div_ps(front, diff);
                frac = _mm256_blendv_ps(frac, zero, _mm256_cmp_ps(frac, zero, _CMP_LT_OQ));
                frac = _mm256_blendv_ps(frac, one, _mm256_cmp_ps(frac, one, _CMP_GT_OQ));
                const __m256 mx = _mm256_add_ps(sx, _mm256_mul_ps(_mm256_sub_ps(ex, sx), frac));
                const __m256 my = _mm256_add_ps(sy, _mm256_mul_ps(_mm256_sub_ps(ey, sy), frac));
                const __m256 mz = _mm256_add_ps(sz, _mm256_mul_ps(_mm256_sub_ps(ez, sz), frac));

                // a cut lane that starts on the front side keeps its start in
                // child 0 and its stop in child 1, one that starts behind the
                // other way around
                const __m256 starts_behind = _mm256_cmp_ps(diff, zero, _CMP_LT_OQ);
                const __m256 cut_front = _mm256_andnot_ps(starts_behind, cut);
                const __m256 cut_back = _mm256_and_ps(starts_behind, cut);

                const __m256 s0x = _mm256_blendv_ps(sx, mx, cut_back);
                const __m256 s0y = _mm256_blendv_ps(sy, my, cut_back);
                const __m256 s0z = _mm256_blendv_ps(sz, mz, cut_back);
                const __m256 e0x = _mm256_blendv_ps(ex, mx, cut_front);
                const __m256 e0y = _mm256_blendv_ps(ey, my, cut_front);
                const __m256 e0z = _mm256_blendv_ps(ez, mz, cut_front);
                const __m256 s1x = _mm256_blendv_ps(sx, mx, cut_front);
                const __m256 s1y = _mm256_blendv_ps(sy, my, cut_front);
                const __m256 s1z = _mm256_blendv_ps(sz, mz, cut_front);
                const __m256 e1x = _mm256_blendv_ps(ex, mx, cut_back);
                const __m256 e1y = _mm256_blendv_ps(ey, my, cut_back);
                const __m256 e1z = _mm256_blendv_ps(ez, mz, cut_back);

                depth++;
                if (_mm256_movemask_ps(cut_back))
                {
                    // walk the near side first like test_line does. lanes that
                    // disagree on it only cost time
                    far_frame.sx = s0x;
                    far_frame.sy = s0y;
                    far_frame.sz = s0z;
                    far_frame.ex = e0x;
                    far_frame.ey = e0y;
                    far_frame.ez = e0z;
                    far_frame.node = tn->children[0];
                    far_frame.mask = in_front | crossing;
                    sx = s1x;
                    sy = s1y;
                    sz = s1z;
                    ex = e1x;
                    ey = e1y;
                    ez = e1z;
                    node = tn->children[1];
                    mask = behind | crossing;
                }
                else
                {
                    far_frame.sx = s1x;
                    far_frame.sy = s1y;
                    far_frame.sz = s1z;
                    far_frame.ex = e1x;
                    far_frame.ey = e1y;
                    far_frame.ez = e1z;
                    far_frame.node = tn->children[1];
                    far_frame.mask = behind | crossing;
                    sx = s0x;
                    sy = s0y;
                    sz = s0z;
                    ex = e0x;
                    ey = e0y;
                    ez = e0z;
                    node = tn->children[0];
                    mask = in_front | crossing;
                }
            }

            // a leaf: node holds its contents
            if (node == contents_solid || node == contents_sky)
            {
                blocked |= mask;
            }
            else
            {
                const __m256i leaf = _mm256_set1_epi32(node);
                const __m256i unset = _mm256_cmpeq_epi32(linecontent, _mm256_setzero_si256());
                const __m256i same = _mm256_cmpeq_epi32(linecontent, leaf);
                const unsigned passes = (unsigned)_mm256_movemask_ps(
                    _mm256_castsi256_ps(_mm256_or_si256(unset, same)));
                blocked |= mask & ~passes;
                linecontent = _mm256_blendv_epi8(
                    linecontent, leaf,
                    _mm256_and_si256(unset, _mm256_castps_si256(lane_mask(mask))));
            }

            if (blocked == lanes)
                return blocked;
            do
            {
                if (depth == 0)
                    return blocked;
                depth--;
                mask = stack[depth].mask & ~blocked;
            } while (!mask);
            const packet_frame &next = stack[depth];
            node = next.node;
            sx = next.sx;
            sy = next.sy;
            sz = next.sz;
            ex = next.ex;
            ey = next.ey;
            ez = next.ez;
        }
    }

    // unlike above the answer depends on the order here: sky only counts when no
    // solid leaf comes first. so every lane walks its near child before its far
    // one, also when the lanes cross a plane in opposite directions. a lane that
    // lies in a plane needs the special rules test_line has for that and is
    // handed to it
    HLTOOLS_TARGET_AVX2 unsigned test_line_sky8(const rad_state &state, const vec3v &start,
                                                const float *stop_x, const float *stop_y,
                                                const float *stop_z, unsigned lanes)
    {
        const tnode *const tnodes = state.tnodes.data();
        const __m256 half_eps = _mm256_set1_ps(0.02f); // as in test_line
        const __m256 neg_half_eps = _mm256_set1_ps(-0.02f);
        const __m256 eps = _mm256_set1_ps(0.04f);
        const __m256 abs_mask = _mm256_castsi256_ps(_mm256_set1_epi32(0x7FFFFFFF));
        const __m256 zero = _mm256_setzero_ps();
        const __m256 one = _mm256_set1_ps(1.0f);

        packet_frame stack[sky_stack_size];
        int depth = 0;

        __m256 sx = _mm256_set1_ps(start[0]);
        __m256 sy = _mm256_set1_ps(start[1]);
        __m256 sz = _mm256_set1_ps(start[2]);
        __m256 ex = _mm256_loadu_ps(stop_x);
        __m256 ey = _mm256_loadu_ps(stop_y);
        __m256 ez = _mm256_loadu_ps(stop_z);

        __m256i linecontent = _mm256_setzero_si256();
        unsigned sky = 0;
        unsigned in_plane = 0;
        unsigned done = 0;
        unsigned mask = lanes;
        int node = 0;

        for (;;)
        {
            while (node >= 0 && mask)
            {
                const tnode *tn = &tnodes[(size_t)node];
                __m256 front, back;
                plane_distances(*tn, sx, sy, sz, ex, ey, ez, front, back);

                const unsigned in_front = mask & (unsigned)_mm256_movemask_ps(
                    _mm256_and_ps(_mm256_cmp_ps(front, half_eps, _CMP_GT_OQ),
                                  _mm256_cmp_ps(back, half_eps, _CMP_GT_OQ)));
                if (in_front == mask)
                {
                    node = tn->children[0];
                    continue;
                }
                const unsigned behind = mask & (unsigned)_mm256_movemask_ps(
                    _mm256_and_ps(_mm256_cmp_ps(front, neg_half_eps, _CMP_LT_OQ),
                                  _mm256_cmp_ps(back, neg_half_eps, _CMP_LT_OQ)));
                if (behind == mask)
                {
                    node = tn->children[1];
                    continue;
                }

                unsigned crossing = mask & ~(in_front | behind);
                if (crossing)
                {
                    const unsigned coplanar = crossing & (unsigned)_mm256_movemask_ps(_mm256_and_ps(
                        _mm256_cmp_ps(_mm256_and_ps(front, abs_mask), eps, _CMP_LE_OQ),
                        _mm256_cmp_ps(_mm256_and_ps(back, abs_mask), eps, _CMP_LE_OQ)));
                    in_plane |= coplanar;
                    done |= coplanar;
                    crossing &= ~coplanar;
                }

                const __m256 diff = _mm256_sub_ps(front, back);
                const unsigned starts_behind = crossing
                    & (unsigned)_mm256_movemask_ps(_mm256_cmp_ps(diff, zero, _CMP_LT_OQ));
                const unsigned starts_front = crossing & ~starts_behind;
                __m256 frac = _mm256_div_ps(front, diff);
                frac = _mm256_blendv_ps(frac, zero, _mm256_cmp_ps(frac, zero, _CMP_LT_OQ));
                frac = _mm256_blendv_ps(frac, one, _mm256_cmp_ps(frac, one, _CMP_GT_OQ));
                const __m256 mx = _mm256_add_ps(sx, _mm256_mul_ps(_mm256_sub_ps(ex, sx), frac));
                const __m256 my = _mm256_add_ps(sy, _mm256_mul_ps(_mm256_sub_ps(ey, sy), frac));
                const __m256 mz = _mm256_add_ps(sz, _mm256_mul_ps(_mm256_sub_ps(ez, sz), frac));

                // the far parts wait below everything the near parts lead to
                if (starts_front)
                    stack[depth++] = {mx, my, mz, ex, ey, ez, tn->children[1], starts_front};
                if (starts_behind)
                    stack[depth++] = {mx, my, mz, ex, ey, ez, tn->children[0], starts_behind};
                const unsigned near_front = in_front | starts_front;
                const unsigned near_behind = behind | starts_behind;
                const __m256 cut = lane_mask(crossing);
                ex = _mm256_blendv_ps(ex, mx, cut);
                ey = _mm256_blendv_ps(ey, my, cut);
                ez = _mm256_blendv_ps(ez, mz, cut);
                if (near_front && near_behind)
                    stack[depth++] = {sx, sy, sz, ex, ey, ez, tn->children[1], near_behind};
                node = tn->children[near_front ? 0 : 1];
                mask = near_front ? near_front : near_behind;
            }

            // a leaf: node holds its contents
            if (mask)
            {
                if (node == contents_sky)
                {
                    sky |= mask;
                    done |= mask;
                }
                else if (node == contents_solid)
                {
                    done |= mask;
                }
                else
                {
                    const __m256i leaf = _mm256_set1_epi32(node);
                    const __m256i unset = _mm256_cmpeq_epi32(linecontent, _mm256_setzero_si256());
                    const __m256i same = _mm256_cmpeq_epi32(linecontent, leaf);
                    done |= mask & ~(unsigned)_mm256_movemask_ps(
                        _mm256_castsi256_ps(_mm256_or_si256(unset, same)));
                    linecontent = _mm256_blendv_epi8(
                        linecontent, leaf,
                        _mm256_and_si256(unset, _mm256_castps_si256(lane_mask(mask))));
                }
            }

            mask = 0;
            while (depth > 0 && !mask)
                mask = stack[--depth].mask & ~done;
            if (!mask)
                break;
            const packet_frame &next = stack[depth];
            node = next.node;
            sx = next.sx;
            sy = next.sy;
            sz = next.sz;
            ex = next.ex;
            ey = next.ey;
            ez = next.ez;
        }

        for (; in_plane; in_plane &= in_plane - 1)
        {
            const int lane = cpu::lowest_bit(in_plane);
            if (test_line(state, start, vec3v{stop_x[lane], stop_y[lane], stop_z[lane]}) == contents_sky)
                sky |= 1u << lane;
        }
        return sky;
    }

    // ===== light cull =====

    // drops the lights gather_sample_light certainly skips before its shadow
    // test. the margins are far wider than the rounding of either evaluation,
    // so a light the scalar code would use is never dropped; a light kept here
    // still goes through the scalar tests
    HLTOOLS_TARGET_AVX2 void cull_lights8(const light_cull_table &table, int first, int count,
                                          const vec3v &pos, const vec3v &normal, int step,
                                          std::vector<int> &kept)
    {
        const __m256 px = _mm256_set1_ps(pos[0]);
        const __m256 py = _mm256_set1_ps(pos[1]);
        const __m256 pz = _mm256_set1_ps(pos[2]);
        const __m256 nx = _mm256_set1_ps(normal[0]);
        const __m256 ny = _mm256_set1_ps(normal[1]);
        const __m256 nz = _mm256_set1_ps(normal[2]);
        const __m256 margin = _mm256_set1_ps(light_cull_margin);
        const __m256 neg_margin = _mm256_set1_ps(-light_cull_margin);
        const __m256i step_bit = _mm256_set1_epi32(step ? light_step1 : light_step0);

        const size_t old_size = kept.size();
        kept.resize(old_size + (size_t)count);
        int *out = kept.data() + old_size;

        for (int i = first; i < first + count; i += 8)
        {
            const int left = first + count - i;
            unsigned lanes = left >= 8 ? 0xFFu : (1u << left) - 1u;

            const __m256 dx = _mm256_sub_ps(_mm256_loadu_ps(&table.ox[(size_t)i]), px);
            const __m256 dy = _mm256_sub_ps(_mm256_loadu_ps(&table.oy[(size_t)i]), py);
            const __m256 dz = _mm256_sub_ps(_mm256_loadu_ps(&table.oz[(size_t)i]), pz);
            const __m256 receiver = _mm256_add_ps(
                _mm256_add_ps(_mm256_mul_ps(dx, nx), _mm256_mul_ps(dy, ny)), _mm256_mul_ps(dz, nz));
            const __m256 emitter = _mm256_add_ps(
                _mm256_add_ps(_mm256_mul_ps(dx, _mm256_loadu_ps(&table.nx[(size_t)i])),
                              _mm256_mul_ps(dy, _mm256_loadu_ps(&table.ny[(size_t)i]))),
                _mm256_mul_ps(dz, _mm256_loadu_ps(&table.nz[(size_t)i])));
            const __m256 dist_sq = _mm256_add_ps(
                _mm256_add_ps(_mm256_mul_ps(dx, dx), _mm256_mul_ps(dy, dy)), _mm256_mul_ps(dz, dz));
            const __m256 is_far = _mm256_cmp_ps(dist_sq, _mm256_loadu_ps(&table.far_sq[(size_t)i]),
                                                _CMP_GT_OQ);
            const __m256i flags = _mm256_loadu_si256((const __m256i *)&table.flags[(size_t)i]);
            const __m256 off_step = _mm256_castsi256_ps(_mm256_cmpeq_epi32(
                _mm256_and_si256(flags, step_bit), _mm256_setzero_si256()));

            // behind the emitter's plane, or far away and behind the receiver
            const __m256 drop = _mm256_or_ps(
                off_step,
                _mm256_or_ps(_mm256_cmp_ps(emitter, margin, _CMP_GT_OQ),
                             _mm256_and_ps(is_far, _mm256_cmp_ps(receiver, neg_margin, _CMP_LT_OQ))));
            unsigned keep = lanes & ~(unsigned)_mm256_movemask_ps(drop);
            const unsigned far_lanes = (unsigned)_mm256_movemask_ps(is_far);
            for (; keep; keep &= keep - 1)
            {
                const int lane = cpu::lowest_bit(keep);
                *out++ = (i + lane) * 2 + (int)((far_lanes >> lane) & 1);
            }
        }
        kept.resize((size_t)(out - kept.data()));
    }

    // ===== light shading =====

    namespace
    {
        // the largest float that is <= a double limit, so a float compare gives
        // what comparing in double would
        float float_at_most(const double limit)
        {
            const float f = (float)limit;
            return (double)f > limit ? std::nextafter(f, 0.0f) : f;
        }

        HLTOOLS_TARGET_AVX2 inline __m256 divide_narrow(__m256 v, __m256d len_low, __m256d len_high)
        {
            const __m128 low = _mm256_cvtpd_ps(_mm256_div_pd(_mm256_cvtps_pd(_mm256_castps256_ps128(v)), len_low));
            const __m128 high = _mm256_cvtpd_ps(_mm256_div_pd(_mm256_cvtps_pd(_mm256_extractf128_ps(v, 1)), len_high));
            return _mm256_insertf128_ps(_mm256_castps128_ps256(low), high, 1);
        }
    }

    // follows the surface light branch of gather_sample_light operation by
    // operation, including the double precision normalize
    HLTOOLS_TARGET_AVX2 unsigned shade_lights8(const light_cull_table &table, const int *entries,
                                               int count, const vec3v &pos, const vec3v &normal,
                                               float *ratios)
    {
        static const float dot_limit = float_at_most(math::normal_epsilon);

        alignas(32) int index[8] = {};
        for (int i = 0; i < count; i++)
            index[i] = entries[i] >> 1;
        const __m256i at = _mm256_load_si256((const __m256i *)index);
        auto load = [&](const std::vector<float> &v) HLTOOLS_TARGET_AVX2
        { return _mm256_i32gather_ps(v.data(), at, 4); };

        const __m256 hunt = _mm256_set1_ps(-patch_hunt_offset);
        const __m256 lnx = load(table.nx);
        const __m256 lny = load(table.ny);
        const __m256 lnz = load(table.nz);
        __m256 dx = _mm256_sub_ps(load(table.tx), _mm256_set1_ps(pos[0]));
        __m256 dy = _mm256_sub_ps(load(table.ty), _mm256_set1_ps(pos[1]));
        __m256 dz = _mm256_sub_ps(load(table.tz), _mm256_set1_ps(pos[2]));
        dx = _mm256_add_ps(dx, _mm256_mul_ps(hunt, lnx));
        dy = _mm256_add_ps(dy, _mm256_mul_ps(hunt, lny));
        dz = _mm256_add_ps(dz, _mm256_mul_ps(hunt, lnz));

        const __m256 len_sq = _mm256_add_ps(
            _mm256_add_ps(_mm256_mul_ps(dx, dx), _mm256_mul_ps(dy, dy)), _mm256_mul_ps(dz, dz));
        const __m256d len_low = _mm256_sqrt_pd(_mm256_cvtps_pd(_mm256_castps256_ps128(len_sq)));
        const __m256d len_high = _mm256_sqrt_pd(_mm256_cvtps_pd(_mm256_extractf128_ps(len_sq, 1)));
        dx = divide_narrow(dx, len_low, len_high);
        dy = divide_narrow(dy, len_low, len_high);
        dz = divide_narrow(dz, len_low, len_high);
        // a far light is more than a unit away, so the clamp to 1 is a no op
        const __m256 dist = _mm256_insertf128_ps(
            _mm256_castps128_ps256(_mm256_cvtpd_ps(len_low)), _mm256_cvtpd_ps(len_high), 1);

        const __m256 receiver = _mm256_add_ps(
            _mm256_add_ps(_mm256_mul_ps(dx, _mm256_set1_ps(normal[0])),
                          _mm256_mul_ps(dy, _mm256_set1_ps(normal[1]))),
            _mm256_mul_ps(dz, _mm256_set1_ps(normal[2])));
        const __m256 emitter = _mm256_xor_ps(_mm256_set1_ps(-0.0f), _mm256_add_ps(
            _mm256_add_ps(_mm256_mul_ps(dx, lnx), _mm256_mul_ps(dy, lny)), _mm256_mul_ps(dz, lnz)));
        const __m256 skip = _mm256_or_ps(
            _mm256_cmp_ps(receiver, _mm256_set1_ps(dot_limit), _CMP_LE_OQ),
            _mm256_cmp_ps(_mm256_mul_ps(emitter, dist), _mm256_set1_ps(minimum_patch_distance), _CMP_LE_OQ));

        const __m256 cap = _mm256_set1_ps(0.4f);
        const __m256 area = load(table.area);
        __m256 ratio = _mm256_div_ps(_mm256_mul_ps(receiver, emitter), _mm256_mul_ps(dist, dist));
        ratio = _mm256_blendv_ps(ratio, _mm256_div_ps(cap, area),
                                 _mm256_cmp_ps(_mm256_mul_ps(ratio, area), cap, _CMP_GT_OQ));
        _mm256_storeu_ps(ratios, ratio);
        return ((1u << count) - 1u) & ~(unsigned)_mm256_movemask_ps(skip);
    }
#else
    bool packet_trace_available(const rad_state &)
    {
        return false;
    }

    unsigned test_line_blocked8(const rad_state &state, const vec3v &start,
                                const float *stop_x, const float *stop_y, const float *stop_z,
                                unsigned lanes)
    {
        unsigned blocked = 0;
        for (int i = 0; i < 8; i++)
        {
            if ((lanes >> i & 1)
                && test_line(state, start, vec3v{stop_x[i], stop_y[i], stop_z[i]}) != contents_empty)
                blocked |= 1u << i;
        }
        return blocked;
    }

    void cull_lights8(const light_cull_table &, int first, int count, const vec3v &, const vec3v &,
                      int, std::vector<int> &out)
    {
        for (int i = first; i < first + count; i++)
            out.push_back(i * 2);
    }

    unsigned test_line_sky8(const rad_state &state, const vec3v &start, const float *stop_x,
                            const float *stop_y, const float *stop_z, unsigned lanes)
    {
        unsigned sky = 0;
        for (int i = 0; i < 8; i++)
        {
            if ((lanes >> i & 1)
                && test_line(state, start, vec3v{stop_x[i], stop_y[i], stop_z[i]}) == contents_sky)
                sky |= 1u << i;
        }
        return sky;
    }

    unsigned shade_lights8(const light_cull_table &, const int *, int, const vec3v &, const vec3v &, float *)
    {
        return 0; // unreachable: only culled lists hold far entries
    }
#endif
}
