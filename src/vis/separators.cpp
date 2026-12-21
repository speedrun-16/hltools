#include "separators.h"

#include "../common/cpu.h"

#if HLTOOLS_AVX2_KERNELS
#include <immintrin.h>
#endif

// clip_to_separators looks, for each source edge, for the first pass point
// whose plane through the edge has the source on one side and the pass winding
// on the other. the scalar scans are short and leave at a different point
// nearly every time, so most of their cost is mispredicted branches. here every
// candidate plane of the call is classified without branching on the geometry,
// and only the planes that are kept get normalized
//
// a candidate is accepted or dropped only when every distance that decides it
// misses the epsilon by far more than the scalar evaluation can round (about
// 0.01 units on the largest maps). anything closer is reported as unsure and
// left to the scalar scans, and the planes are computed with the scalar
// operations in the scalar order, so the result is the same bit for bit

namespace vis
{
#if HLTOOLS_AVX2_KERNELS
    namespace
    {
        // eight candidates: one edge against eight pass points, or two edges
        // against four each
        struct candidate_masks
        {
            unsigned accepted;
            unsigned dropped;
        };

        struct lanes3
        {
            __m256 x, y, z;
        };

        HLTOOLS_TARGET_AVX2 inline __m256 dot(const lanes3 &a, const lanes3 &b)
        {
            return _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(a.x, b.x), _mm256_mul_ps(a.y, b.y)),
                                 _mm256_mul_ps(a.z, b.z));
        }

        HLTOOLS_TARGET_AVX2 inline lanes3 sub(const lanes3 &a, const lanes3 &b)
        {
            return {_mm256_sub_ps(a.x, b.x), _mm256_sub_ps(a.y, b.y), _mm256_sub_ps(a.z, b.z)};
        }

        // p: candidate pass points, org: edge start, edge: edge vector, off: the
        // first source point off the edge, all: every pass point per lane
        HLTOOLS_TARGET_AVX2 inline candidate_masks classify(const lanes3 &p, const lanes3 &org,
                                                            const lanes3 &edge, const lanes3 &off,
                                                            const lanes3 *all, int numall, lanes3 &normal)
        {
            const __m256 above_sq = _mm256_set1_ps(0.065f * 0.065f); // surely beyond the epsilon
            const __m256 below_sq = _mm256_set1_ps(0.015f * 0.015f); // surely within it

            const lanes3 r = sub(p, org);
            normal.x = _mm256_sub_ps(_mm256_mul_ps(edge.y, r.z), _mm256_mul_ps(edge.z, r.y));
            normal.y = _mm256_sub_ps(_mm256_mul_ps(edge.z, r.x), _mm256_mul_ps(edge.x, r.z));
            normal.z = _mm256_sub_ps(_mm256_mul_ps(edge.x, r.y), _mm256_mul_ps(edge.y, r.x));
            const __m256 len_sq = dot(normal, normal);
            const __m256 far_sq = _mm256_mul_ps(above_sq, len_sq);
            const __m256 near_sq = _mm256_mul_ps(below_sq, len_sq);

            // distances are taken from the pass point like the scalar code
            // does: on a sliver the rounded normal misses the edge by a lot.
            // the source has to end up behind the plane
            const __m256 src = dot(sub(off, p), normal);
            const __m256 flip = _mm256_andnot_ps(src, _mm256_set1_ps(-0.0f));
            const lanes3 n = {_mm256_xor_ps(normal.x, flip), _mm256_xor_ps(normal.y, flip),
                              _mm256_xor_ps(normal.z, flip)};

            __m256 lowest = _mm256_setzero_ps();
            __m256 highest = _mm256_setzero_ps();
            for (int k = 0; k < numall; k++)
            {
                const __m256 d = dot(sub(all[k], p), n);
                lowest = _mm256_min_ps(lowest, d);
                highest = _mm256_max_ps(highest, d);
            }
            lowest = _mm256_mul_ps(lowest, lowest);
            highest = _mm256_mul_ps(highest, highest);

            const __m256 decided = _mm256_cmp_ps(_mm256_mul_ps(src, src), far_sq, _CMP_GT_OQ);
            const __m256 one_sided = _mm256_cmp_ps(lowest, near_sq, _CMP_LT_OQ);
            const __m256 accept = _mm256_and_ps(
                _mm256_and_ps(decided, _mm256_cmp_ps(len_sq, above_sq, _CMP_GT_OQ)),
                _mm256_and_ps(one_sided, _mm256_cmp_ps(highest, far_sq, _CMP_GT_OQ)));
            // no plane at all (a pass point on the edge's line), pass points on
            // both sides, or all of them in the plane
            const __m256 drop = _mm256_or_ps(
                _mm256_cmp_ps(len_sq, below_sq, _CMP_LT_OQ),
                _mm256_and_ps(decided, _mm256_or_ps(
                    _mm256_cmp_ps(lowest, far_sq, _CMP_GT_OQ),
                    _mm256_and_ps(one_sided, _mm256_cmp_ps(highest, near_sq, _CMP_LT_OQ)))));
            return {(unsigned)_mm256_movemask_ps(accept), (unsigned)_mm256_movemask_ps(drop)};
        }

        HLTOOLS_TARGET_AVX2 inline __m256 two(float a, float b)
        {
            return _mm256_set_m128(_mm_set1_ps(b), _mm_set1_ps(a));
        }
    }

    bool separators_available()
    {
        static const bool available = cpu::has_avx2();
        return available;
    }

    HLTOOLS_TARGET_AVX2 void find_separators(const winding &source, const winding &pass,
                                             separator_batch &out)
    {
        const int numsource = source.numpoints;
        const int numpass = pass.numpoints;

        // structure of arrays, padded with the first point: a copy can never be
        // picked, because the first point itself comes earlier
        alignas(32) float pts[3][max_batch_points];
        for (int k = 0; k < max_batch_points; k++)
        {
            const math::vec3v &p = pass.points[k < numpass ? k : 0];
            pts[0][k] = p.x;
            pts[1][k] = p.y;
            pts[2][k] = p.z;
        }

        // unnormalized normal and the pass point it goes through, per edge
        alignas(32) float nx[max_batch_points], ny[max_batch_points], nz[max_batch_points];
        alignas(32) float px[max_batch_points], py[max_batch_points], pz[max_batch_points];
        alignas(32) float ox[max_batch_points], oy[max_batch_points], oz[max_batch_points];
        alignas(32) float cand[3][max_batch_points];

        auto settle = [&](int i, unsigned accepted, unsigned dropped, int first, int lanes)
        {
            const unsigned open = ~(dropped >> first) & ((1u << lanes) - 1u);
            const int j = open ? cpu::lowest_bit(open) : 0;
            out.result[i] = !open ? separator_result::none
                : (accepted >> (first + j) & 1) ? separator_result::found
                                                : separator_result::unsure;
            const math::vec3v &off = source.points[i == 0 ? 2 : i == numsource - 1 ? 1 : 0];
            nx[i] = cand[0][first + j];
            ny[i] = cand[1][first + j];
            nz[i] = cand[2][first + j];
            px[i] = pts[0][j];
            py[i] = pts[1][j];
            pz[i] = pts[2][j];
            ox[i] = off.x;
            oy[i] = off.y;
            oz[i] = off.z;
        };

        lanes3 all[max_batch_points];
        lanes3 normal;
        for (int k = 0; k < numpass; k++)
            all[k] = {_mm256_set1_ps(pts[0][k]), _mm256_set1_ps(pts[1][k]), _mm256_set1_ps(pts[2][k])};
        if (numpass <= 4)
        {
            const lanes3 p = {_mm256_broadcast_ps((const __m128 *)pts[0]),
                              _mm256_broadcast_ps((const __m128 *)pts[1]),
                              _mm256_broadcast_ps((const __m128 *)pts[2])};
            for (int i = 0; i < numsource; i += 2)
            {
                const int i2 = i + 1 < numsource ? i + 1 : i;
                const math::vec3v &a = source.points[i];
                const math::vec3v &b = source.points[i2];
                const math::vec3v &a2 = source.points[i + 1 == numsource ? 0 : i + 1];
                const math::vec3v &b2 = source.points[i2 + 1 == numsource ? 0 : i2 + 1];
                const math::vec3v &ao = source.points[i == 0 ? 2 : i == numsource - 1 ? 1 : 0];
                const math::vec3v &bo = source.points[i2 == numsource - 1 ? 1 : 0];
                const lanes3 org = {two(a.x, b.x), two(a.y, b.y), two(a.z, b.z)};
                const lanes3 end = {two(a2.x, b2.x), two(a2.y, b2.y), two(a2.z, b2.z)};
                const lanes3 off = {two(ao.x, bo.x), two(ao.y, bo.y), two(ao.z, bo.z)};
                const candidate_masks m = classify(p, org, sub(end, org), off, all, numpass, normal);
                _mm256_store_ps(cand[0], normal.x);
                _mm256_store_ps(cand[1], normal.y);
                _mm256_store_ps(cand[2], normal.z);
                settle(i, m.accepted, m.dropped, 0, 4);
                if (i2 != i)
                    settle(i2, m.accepted, m.dropped, 4, 4);
            }
        }
        else
        {
            const lanes3 p = {_mm256_load_ps(pts[0]), _mm256_load_ps(pts[1]), _mm256_load_ps(pts[2])};
            for (int i = 0; i < numsource; i++)
            {
                const math::vec3v &a = source.points[i];
                const math::vec3v &a2 = source.points[i + 1 == numsource ? 0 : i + 1];
                const math::vec3v &ao = source.points[i == 0 ? 2 : i == numsource - 1 ? 1 : 0];
                const lanes3 org = {_mm256_set1_ps(a.x), _mm256_set1_ps(a.y), _mm256_set1_ps(a.z)};
                const lanes3 end = {_mm256_set1_ps(a2.x), _mm256_set1_ps(a2.y), _mm256_set1_ps(a2.z)};
                const lanes3 off = {_mm256_set1_ps(ao.x), _mm256_set1_ps(ao.y), _mm256_set1_ps(ao.z)};
                const candidate_masks m = classify(p, org, sub(end, org), off, all, numpass, normal);
                _mm256_store_ps(cand[0], normal.x);
                _mm256_store_ps(cand[1], normal.y);
                _mm256_store_ps(cand[2], normal.z);
                settle(i, m.accepted, m.dropped, 0, 8);
            }
        }

        // math::normalize four at a time: length summed in float, root and
        // divisions in double, narrowed back
        for (int i = 0; i < numsource; i += 4)
        {
            const __m128 x = _mm_load_ps(nx + i);
            const __m128 y = _mm_load_ps(ny + i);
            const __m128 z = _mm_load_ps(nz + i);
            const __m128 len_sq = _mm_add_ps(_mm_add_ps(_mm_mul_ps(x, x), _mm_mul_ps(y, y)),
                                             _mm_mul_ps(z, z));
            const __m256d len = _mm256_sqrt_pd(_mm256_cvtps_pd(len_sq));
            __m128 ux = _mm256_cvtpd_ps(_mm256_div_pd(_mm256_cvtps_pd(x), len));
            __m128 uy = _mm256_cvtpd_ps(_mm256_div_pd(_mm256_cvtps_pd(y), len));
            __m128 uz = _mm256_cvtpd_ps(_mm256_div_pd(_mm256_cvtps_pd(z), len));
            __m128 dist = _mm_add_ps(_mm_add_ps(_mm_mul_ps(_mm_load_ps(px + i), ux),
                                                _mm_mul_ps(_mm_load_ps(py + i), uy)),
                                     _mm_mul_ps(_mm_load_ps(pz + i), uz));
            const __m128 src = _mm_sub_ps(
                _mm_add_ps(_mm_add_ps(_mm_mul_ps(_mm_load_ps(ox + i), ux),
                                      _mm_mul_ps(_mm_load_ps(oy + i), uy)),
                           _mm_mul_ps(_mm_load_ps(oz + i), uz)), dist);
            const __m128 flip = _mm_andnot_ps(src, _mm_set1_ps(-0.0f));
            ux = _mm_xor_ps(ux, flip);
            uy = _mm_xor_ps(uy, flip);
            uz = _mm_xor_ps(uz, flip);
            dist = _mm_xor_ps(dist, flip);
            _MM_TRANSPOSE4_PS(ux, uy, uz, dist);
            _mm_storeu_ps(&out.planes[i + 0].normal.x, ux);
            _mm_storeu_ps(&out.planes[i + 1].normal.x, uy);
            _mm_storeu_ps(&out.planes[i + 2].normal.x, uz);
            _mm_storeu_ps(&out.planes[i + 3].normal.x, dist);
        }
    }
#else
    bool separators_available()
    {
        return false;
    }

    void find_separators(const winding &, const winding &, separator_batch &)
    {
    }
#endif
}
