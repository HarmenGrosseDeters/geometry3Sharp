// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Tet improver: the diagnosis of tets left bad and the hooks for tests
namespace gs
{
    internal partial class TetMeshImprover
    {
        /// <summary>
        /// (diagnosis) for every tet left below TargetDegrees: its shape, how it touches the boundary, and why each operation fails
        /// on it (side-effect free: the operations run with dry set; splits are not tried). Adds "diag_*" counts.
        /// </summary>
        internal void Diagnose()
        {
            var bedges = new HashSet<(int, int)>();
            foreach (Index3i f in bfaces) for (int j = 0; j < 3; ++j) { int a = f[j], b = f[(j + 1) % 3]; bedges.Add(a < b ? (a, b) : (b, a)); }
            if (slides && cell == 0) build_grid();
            dry = true;
            var snapshot = new Dictionary<string, long>(Counts);
            var add = new Dictionary<string, long>();
            Action<string> inc = (k) => add[k] = (add.TryGetValue(k, out long x) ? x : 0) + 1;
            for (int id = 0; id < tets.Count; ++id) {
                if (!alive[id]) continue;
                double q = quality(id);
                if (q >= TargetDegrees) continue;
                Index4i t = tets[id];
                int nv = 0, nf = 0, ne = 0;
                for (int i = 0; i < 4; ++i) {
                    if (boundaryVertex[t[i]]) nv++;
                    if (boundaryFaces.Contains(key(t[Delaunay3.FacetIndices[i, 0]], t[Delaunay3.FacetIndices[i, 1]], t[Delaunay3.FacetIndices[i, 2]]))) nf++;
                }
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { int a = t[i], b = t[j]; if (bedges.Contains(a < b ? (a, b) : (b, a))) ne++; }
                string touch = nf > 0 ? "facet" + nf : ne > 0 ? "edge" + ne : nv > 0 ? "vertex" + nv : "interior";
                string shape = Shape(pos[t.a], pos[t.b], pos[t.c], pos[t.d]);
                inc("diag_touch_" + touch); inc("diag_shape_" + shape);
                bool can = false;
                // the shortest edge: boundary edge, chord between two boundary vertices, or with an interior end; ratio to the longest
                int sa = -1, sb = -1; double smin = double.MaxValue, smax = 0;
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { double l = pos[t[i]].Distance(pos[t[j]]); smax = Math.Max(smax, l); if (l < smin) { smin = l; sa = t[i]; sb = t[j]; } }
                string sk = bedges.Contains(sa < sb ? (sa, sb) : (sb, sa)) ? "bedge" : boundaryVertex[sa] && boundaryVertex[sb] ? "chord" : boundaryVertex[sa] || boundaryVertex[sb] ? "mixed" : "inner";
                if (shape == "needle" || shape == "wedge") {
                    inc("diag_short_" + sk);
                    if (Contraction) {
                        if (try_contract(sa, sb)) can = true;
                        string r1 = lastContract;
                        if (try_contract(sb, sa)) can = true;
                        string r2 = lastContract;
                        inc("diag_contract_" + sk + "_" + (string.CompareOrdinal(r1, r2) < 0 ? r1 + "_" + r2 : r2 + "_" + r1));
                        if (BoundarySlideLimit > 0) shape += "/short_in_caps:" + (smin / BoundarySlideLimit).ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + "/long_in_caps:" + (smax / BoundarySlideLimit).ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
                    }
                }
                shape += "/" + sk + ":" + (smin / smax).ToString("F2", System.Globalization.CultureInfo.InvariantCulture);
                // operations, as improve() would try them (all but the splits, which have no dry run)
                var why = new List<string>();
                for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) {
                    int a = t[i], b = t[j];
                    bool be = bedges.Contains(a < b ? (a, b) : (b, a));
                    lastDp = double.NaN;
                    if (try_edge_removal(a, b)) { can = true; why.Add("E+"); continue; }
                    int m = 0; foreach (int k in vtets[a]) if (idx2(tets[k], b)) m++;
                    string r = be ? "Eb" : m > MaxRing ? "Er" + m : double.IsNaN(lastDp) ? "Eo" : "Ed" + m + ":" + lastDp.ToString("F1", System.Globalization.CultureInfo.InvariantCulture);
                    why.Add(r); inc("diag_edge_" + (r.StartsWith("Ed") ? "dp_not_better" : r.StartsWith("Er") ? "ring_too_large" : r == "Eb" ? "boundary_edge" : "open_ring"));
                }
                for (int i = 0; i < 4; ++i) {
                    lastFace = "boundary";
                    if (try_face_removal(id, i)) { can = true; why.Add("F+"); continue; }
                    why.Add("F" + lastFace[0]); inc("diag_face_" + lastFace);
                }
                for (int i = 0; i < 4; ++i) {
                    int v = t[i];
                    if (!boundaryVertex[v]) {
                        if (try_smooth(v)) { can = true; why.Add("S+"); continue; }
                        why.Add("Si"); inc("diag_smooth_interior_not_better");
                    } else if (slides) {
                        if (try_smooth_boundary(v)) { can = true; why.Add("B+"); continue; }
                        why.Add("B:" + lastBoundary); inc("diag_boundary_" + lastBoundary);
                    }
                }
                if (can) inc("diag_still_improvable");
                DiagnosticLines.Add(q.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + " " + shape + " " + touch + " v" + nv + " " + string.Join(" ", why));
            }
            dry = false;
            Counts.Clear();
            foreach (var kv in snapshot) Counts[kv.Key] = kv.Value;
            foreach (var kv in add) Counts[kv.Key] = kv.Value;
        }

        /// <summary>
        /// (diagnosis) the shape class of a bad tet after Cheng, Dey, Edelsbrunner, Facello, Teng 2000 (fig. 1): "sliver" (no short
        /// edge, no vertex over the opposite face's interior), "cap" (a vertex projects into the opposite face), "wedge" / "needle"
        /// (a short edge: shortest / longest below 0.3; wedge with at least two small dihedral angles)
        /// </summary>
        internal static string Shape(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Vector3d[] p = { a, b, c, d };
            double lmin = double.MaxValue, lmax = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) { double l = p[i].Distance(p[j]); lmin = Math.Min(lmin, l); lmax = Math.Max(lmax, l); }
            Vector3d n0 = (c - b).Cross(d - b), n1 = (d - a).Cross(c - a), n2 = (b - a).Cross(d - a), n3 = (c - a).Cross(b - a);
            Vector3d[] n = { n0, n1, n2, n3 };
            int small = 0;
            for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) if (dih(n[i], n[j]) < 10) small++;
            if (lmin < 0.3 * lmax) return small >= 2 ? "wedge" : "needle";
            for (int i = 0; i < 4; ++i) {
                // project p[i] onto the plane of the opposite face; inside its triangle?
                Vector3d u = p[Delaunay3.FacetIndices[i, 0]], v = p[Delaunay3.FacetIndices[i, 1]], w = p[Delaunay3.FacetIndices[i, 2]];
                Vector3d nn = (v - u).Cross(w - u);
                double nl2 = nn.LengthSquared; if (!(nl2 > 0)) continue;
                Vector3d x = p[i] - ((p[i] - u).Dot(nn) / nl2) * nn;
                double s0 = (v - u).Cross(x - u).Dot(nn), s1 = (w - v).Cross(x - v).Dot(nn), s2 = (u - w).Cross(x - w).Dot(nn);
                if (s0 > 0 && s1 > 0 && s2 > 0) return "cap";
            }
            return "sliver";
        }
        /// <summary> (tests) the split point of an edge instead of its midpoint, to reach the exact checks that guard the rounding </summary>
        internal Func<Vector3d, Vector3d, Vector3d> SplitPointForTest;
        /// <summary> (tests) the split of edge (a, b) as the improvement would try it </summary>
        internal bool TrySplit(int a, int b) { if (slides && cell == 0) build_grid(); return try_split(a, b); }
        /// <summary> (tests) the contraction of u into w as the improvement would try it </summary>
        internal bool TryContract(int u, int w) { return try_contract(u, w); }
        /// <summary> (tests) the link condition of edge (u, w) for an interior u </summary>
        internal bool LinkCondition(int u, int w) { return link_ok(u, w); }
        internal bool IsBoundaryVertex(int v) { return boundaryVertex[v]; }
        internal bool IsBoundaryEdge(int a, int b) { return is_bedge(a, b); }
        internal int VertexCount => pos.Count;
        /// <summary> (tests) the alive tets </summary>
        internal List<Index4i> AliveTets() { var r = new List<Index4i>(); for (int id = 0; id < tets.Count; ++id) if (alive[id]) r.Add(tets[id]); return r; }
        /// <summary> (tests) the improver's internal state, in order: per vertex its tet ids and boundary face ids, the free tet ids, vertex position bits, bfaces, and sorted boundaryFaces </summary>
        internal string StateForTest()
        {
            var sb = new System.Text.StringBuilder();
            for (int v = 0; v < vtets.Count; ++v) { sb.Append(string.Join(",", vtets[v])).Append('|').Append(string.Join(",", vfaces[v])).Append(';'); }
            sb.Append('#').Append(string.Join(",", free)).Append('#').Append(tets.Count).Append('#').Append(pos.Count);
            sb.Append("#P:");
            for (int v = 0; v < pos.Count; ++v)
                sb.Append(BitConverter.DoubleToInt64Bits(pos[v].x)).Append(',').Append(BitConverter.DoubleToInt64Bits(pos[v].y)).Append(',').Append(BitConverter.DoubleToInt64Bits(pos[v].z)).Append(';');
            sb.Append("#BF:");
            for (int f = 0; f < bfaces.Count; ++f) sb.Append(bfaces[f].a).Append(',').Append(bfaces[f].b).Append(',').Append(bfaces[f].c).Append(';');
            var bfs = new List<(int, int, int)>(boundaryFaces);
            bfs.Sort();
            sb.Append("#BFS:");
            foreach (var bf in bfs) sb.Append(bf.Item1).Append(',').Append(bf.Item2).Append(',').Append(bf.Item3).Append(';');
            return sb.ToString();
        }
        /// <summary> (tests) full rollback state including lazy boundary grid, ver, slideMargin, sorted splitFailed and slideFailed memos, visitFailed (withVisits), and guardTrips </summary>
        internal string FullRollbackStateForTest(bool withVisits = false)
        {
            var sb = new System.Text.StringBuilder(StateForTest());
            sb.Append("#C:").Append(BitConverter.DoubleToInt64Bits(cell)).Append("#BIG:").Append(string.Join(",", bigFaces));
            var gkeys = new List<(long, long, long)>();
            foreach (var kv in grid) if (kv.Value.Count > 0) gkeys.Add(kv.Key);
            gkeys.Sort();
            sb.Append("#G:");
            foreach (var k in gkeys) sb.Append(k.Item1).Append(',').Append(k.Item2).Append(',').Append(k.Item3).Append(':').Append(string.Join(",", grid[k])).Append(';');
            sb.Append("#V:").Append(string.Join(",", ver));
            sb.Append("#M:");
            for (int i = 0; i < slideMargin.Count; ++i) sb.Append(BitConverter.DoubleToInt64Bits(slideMargin[i])).Append(',');
            var sf = new List<(int a, int b, int c, int d, long sig)>(splitFailed.Count);
            foreach (var kv in splitFailed) sf.Add((kv.Key.a, kv.Key.b, kv.Key.c, kv.Key.d, kv.Value));
            sf.Sort();
            sb.Append("#SF:");
            foreach (var e in sf) sb.Append(e.a).Append(',').Append(e.b).Append(',').Append(e.c).Append(',').Append(e.d).Append('=').Append(e.sig).Append(';');
            var failedSlides = new List<int>(slideFailed.Keys); failedSlides.Sort();
            sb.Append("#SL:");
            foreach (int v in failedSlides) sb.Append(v).Append('=').Append(slideFailed[v]).Append(';');
            if (withVisits) for (int i = 0; i < visitFailed.Length; ++i) if (visitFailed[i].Valid) sb.Append(i).Append('=').Append(visitFailed[i].Tet).Append(':').Append(visitFailed[i].Sig).Append(';');
            sb.Append("#GT:").Append(guardTrips);
            return sb.ToString();
        }
        /// <summary> (tests) ordered compound rescue seed list for tet id </summary>
        internal List<(bool isSplit, int a, int b)> CompoundSeedsForTest(int id) { return compound_seeds(id); }
        /// <summary> (tests) the neighbours of v </summary>
        internal SortedSet<int> Neighbours(int v) { var r = new SortedSet<int>(); foreach (int id in vtets[v]) { Index4i t = tets[id]; for (int i = 0; i < 4; ++i) if (t[i] != v) r.Add(t[i]); } return r; }
    }
}
