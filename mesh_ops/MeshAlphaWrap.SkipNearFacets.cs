// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using g3;

namespace gs
{
    // SkipNearFacets: facets that follow the input closely are not refined, however large they are (#4708)
    public partial class MeshAlphaWrap
    {
        /// <summary>
        /// (#4708; on by default, internal: MeshRobustRepair, MeshTetrahedralization, PassageWrap and PointCloudNormals turn it off for their wraps) a gate (facet between an inside and an outside cell with Phi &gt; alpha) is refined or carved
        /// only if some point of the facet is farther than D = NearFacetOffsets * offset from the input. On flat parts the
        /// triangles then grow beyond alpha; which gaps the wrap enters does not change:
        ///   a ball of radius alpha that fits has its center at least alpha from the input. Where the path of such a center crosses
        ///   a facet, that point of the facet is at least alpha &gt; D from the input, so the facet is not near and is treated as
        ///   without the option. The facets that stay are those with Phi &lt;= alpha, as before, and near ones, which no such path
        ///   crosses. A facet found near stays near: the test reads only its three vertices, so a dropped gate need not be
        ///   tested again when a neighbouring cell changes.
        /// Termination is unchanged: every gate that is processed is processed as before. The test errs only towards refining.
        /// The triangles get thinner. RefineMinAngleDegrees leaves near facets as they are (refining them only added triangles, and made
        /// their angles worse); it still works on the others, where its points carve inner corners.
        /// Only with TraverseByEmptyBall.
        /// </summary>
        internal bool SkipNearFacets = true;
        const double NearFacetOffsets = 2;
        // (the local alpha has to be larger than D with room for rounding; AlphaField keeps it at AlphaFieldFloorOffsets = 3 offsets or more)
        const double NearFacetMaxAlphaShare = 0.9;
        // rounds of the pinch refinement: the full rule around cells without a pinch point needs more than MaxNonManifoldRounds
        const int MaxNonManifoldRoundsNear = 40;

        bool stays_near(int c, int i)
        {
            if (!SkipNearFacets)
                return false;
            double d = NearFacetOffsets * offset;
            if (!(d <= NearFacetMaxAlphaShare * alpha_at(c, i)))
                return false;
            Index3i f = dt.FacetVertices(c, i);
            Vector3d v0 = dt.GetVertex(f.a), v1 = dt.GetVertex(f.b), v2 = dt.GetVertex(f.c);
            if (fullRule.Count > 0 && fullRule.Contains(full_rule_key(v0, v1, v2)))
                return false;
            if (nearAnswers.TryGetValue((v0, v1, v2), out bool known))
                return known;
            // (threads can find the nearest primitive of one vertex at the same time: each writes only its final value, and that is the same)
            bool near = !oracle.FacetReachesBeyond(v0, v1, v2, d, out _, out int splits, ref nearestPrimitive[f.a], ref nearestPrimitive[f.b], ref nearestPrimitive[f.c]);
            remember_near(v0, v1, v2, near, splits);
            return near;
        }

        // The answers of the oracle for the triangles it had to split: the carving asks about a facet again after a deferred round
        // and in each quality round, and ResultDistanceBound asks about the result. An answer belongs to the three points in their
        // order and to the distance, so a changed facet has another key; threads that answer the same one write the same value
        readonly ConcurrentDictionary<(Vector3d, Vector3d, Vector3d), bool> nearAnswers = new ConcurrentDictionary<(Vector3d, Vector3d, Vector3d), bool>();
        /// <summary> (tests) false: every question goes to the oracle (the same results) </summary>
        internal bool RememberNearFacets = true;
        /// <summary> (tests) the answers remembered by the last Compute() </summary>
        internal int RememberedFacets { get { return nearAnswers.Count; } }

        void remember_near(Vector3d a, Vector3d b, Vector3d c, bool near, int splits)
        {
            // (an answer without a split costs about as much as looking it up)
            if (splits > 0 && RememberNearFacets) nearAnswers.TryAdd((a, b, c), near);
        }

        // (for ResultDistanceBound) is the whole triangle within the near distance? Then its size does not matter
        bool within_near_distance(Vector3d a, Vector3d b, Vector3d c)
        {
            if (nearAnswers.TryGetValue((a, b, c), out bool known))
                return known;
            int na = -1, nb = -1, nc = -1;
            return !oracle.FacetReachesBeyond(a, b, c, NearFacetOffsets * offset, out _, out _, ref na, ref nb, ref nc);
        }

        // per vertex: the input primitive nearest to it, -1: not known yet
        int[] nearestPrimitive = new int[0];

        void ensure_nearest_primitives()
        {
            int n = nearestPrimitive.Length;
            if (n >= dt.VertexCount)
                return;
            Array.Resize(ref nearestPrimitive, Math.Max(dt.VertexCount, 2 * n) + 1000);
            for (; n < nearestPrimitive.Length; ++n) nearestPrimitive[n] = -1;
        }

        void reset_near_facets()
        {
            nearestPrimitive = new int[0];
            nearAnswers.Clear();
            fullRule.Clear();
        }

        // ---- the full rule around cells that the manifold step would fill ----

        // The manifold step moves outside cells inside where the result pinches. With SkipNearFacets these cells can be large, and
        // one without a pinch point became a flat bridge across a groove. Around such a cell (the grid cells of size alpha it
        // passes) every gate is processed again, as without the option. The set only grows. Changed between the carving rounds only.
        readonly HashSet<(double, double, double)> fullRule = new HashSet<(double, double, double)>();

        (double, double, double) full_rule_key(Vector3d p)
        {
            // (+ 0.0: one zero, -0.0 has another hash code on net48)
            return (Math.Floor(p.x / alpha) + 0.0, Math.Floor(p.y / alpha) + 0.0, Math.Floor(p.z / alpha) + 0.0);
        }
        (double, double, double) full_rule_key(Vector3d a, Vector3d b, Vector3d c) { return full_rule_key((a + b + c) / 3.0); }

        // true if a grid cell was added
        bool mark_full_rule(int c)
        {
            Vector3d a = dt.GetVertex(dt.CellVertex(c, 0)), b = dt.GetVertex(dt.CellVertex(c, 1));
            Vector3d d = dt.GetVertex(dt.CellVertex(c, 2)), e = dt.GetVertex(dt.CellVertex(c, 3));
            double longest = Math.Max(Math.Max(a.Distance(b), Math.Max(a.Distance(d), a.Distance(e))), Math.Max(b.Distance(d), Math.Max(b.Distance(e), d.Distance(e))));
            int n = (int)Math.Min(12, 1 + Math.Ceiling(2 * longest / alpha));
            bool added = false;
            for (int i = 0; i <= n; ++i)
                for (int j = 0; i + j <= n; ++j)
                    for (int k = 0; i + j + k <= n; ++k)
                        added |= fullRule.Add(full_rule_key((i * a + j * b + k * d + (n - i - j - k) * e) / n));
            return added;
        }

        void push_full_rule_gates()
        {
            add_count("near_full_rule_rounds", 1);
            foreach (int c in dt.CellIndices()) {
                if (label[c] != Inside) continue;
                for (int i = 0; i < 4; ++i) {
                    if (label_of(dt.Neighbour(c, i)) != Outside) continue;
                    Index3i f = dt.FacetVertices(c, i);
                    if (fullRule.Contains(full_rule_key(dt.GetVertex(f.a), dt.GetVertex(f.b), dt.GetVertex(f.c))))
                        push_gate(c, i);
                }
            }
        }
    }
}
