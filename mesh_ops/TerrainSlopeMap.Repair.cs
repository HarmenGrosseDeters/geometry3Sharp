// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;

// SlopeMap: the repairs of a realization (needle flips, edge collapses, band merge)
namespace gs
{
    internal partial class SlopeMap
    {
        /// <summary>
        /// Repair of needles: a triangle thinner than minAltitude has its longest edge flipped if the two new triangles
        /// are proper (the old diagonal's ends strictly on both sides of the new one, exact; counter-clockwise when the
        /// old ones are, and the exact check of every triangle afterwards catches any other) and the thinner of them is thicker than the thinner of the two old ones; both
        /// take the piece (group) of the thicker old triangle. A face of the map narrower than the rounding (two creases
        /// that meet at an angle of 1e-12, from nearly coplanar tangent planes of neighbouring apexes) can only be
        /// triangulated into needles; across its sides the flips remove them. Vertices do not move; the exact check of
        /// every triangle decides afterwards. Each triangle carries a bound of its deviation from the realization (0 for
        /// the realized ones): a flip changes the surface most at the crossing X of the two diagonals, by
        /// |z_ab(X) - z_cd(X)|, so the new triangles get the larger bound of the old two plus that (and the rounding of
        /// its evaluation); a flip whose bound would exceed maxDeviation is not made (the share reserved for it,
        /// TerrainSlopeDesign.MergeShare and RepairLambda). The new
        /// triangles are checked against the thicker old triangle's piece; reaching less than w into a neighbouring
        /// piece, they may be steeper than that piece's spec allows only within the reserved shares. Returns the number
        /// of flips.
        /// </summary>
        public static int FlipNeedles(DMesh3 mesh, double minAltitude, double maxDeviation)
        {
            int refused;
            double largest;
            return FlipNeedles(mesh, minAltitude, maxDeviation, out refused, out largest);
        }

        /// <summary>
        /// FlipNeedles; refusedForBound counts the flips refused because their deviation bound exceeds maxDeviation, and
        /// largestRefusedBound is the largest of those bounds (0 if none)
        /// </summary>
        internal static int FlipNeedles(DMesh3 mesh, double minAltitude, double maxDeviation, out int refusedForBound, out double largestRefusedBound)
        {
            refusedForBound = 0; largestRefusedBound = 0;
            int count = 0;
            var dev = new Dictionary<int, double>();
            Func<int, double> devOf = (x) => { double v; return dev.TryGetValue(x, out v) ? v : 0; };
            for (int pass = 0; pass < 64; ++pass) {
                int flips = 0;
                var needles = mesh.TriangleIndices().Where(t => tri_altitude(mesh, t) < minAltitude).ToList();
                needles.Sort();
                foreach (int t in needles) {
                    if (mesh.IsTriangle(t) == false || tri_altitude(mesh, t) >= minAltitude) continue;
                    Index3i tv = mesh.GetTriangle(t);
                    Index3i te = mesh.GetTriEdges(t);
                    // the longest edge
                    int best = -1;
                    double bl = -1;
                    for (int j = 0; j < 3; ++j) {
                        double l = mesh.GetVertex(tv[j]).xy.Distance(mesh.GetVertex(tv[(j + 1) % 3]).xy);
                        if (l > bl) { bl = l; best = j; }
                    }
                    int e = te[best];
                    if (mesh.IsBoundaryEdge(e)) continue;
                    Index2i et = mesh.GetEdgeT(e);
                    int t2 = et.a == t ? et.b : et.a;
                    Index2i ev = mesh.GetEdgeV(e);
                    Index2i ov = mesh.GetEdgeOpposingV(e);
                    Vector2d a = mesh.GetVertex(ev.a).xy, b = mesh.GetVertex(ev.b).xy, c = mesh.GetVertex(ov.a).xy, d = mesh.GetVertex(ov.b).xy;
                    // the new triangles (c, d, b) and (d, c, a) in some orientation: both must be strictly on one side
                    int o1 = ExactPredicates.Orient2d(c, d, a), o2 = ExactPredicates.Orient2d(c, d, b);
                    if (o1 == 0 || o2 == 0 || o1 == o2) continue;
                    double before = Math.Min(tri_altitude(mesh, t), tri_altitude(mesh, t2));
                    double after = Math.Min(altitude(c, d, a), altitude(c, d, b));
                    if (!(after > before)) continue;
                    double change = diagonal_change(mesh.GetVertex(ev.a), mesh.GetVertex(ev.b), mesh.GetVertex(ov.a), mesh.GetVertex(ov.b));
                    double bound = ExactInterval.Up(Math.Max(devOf(t), devOf(t2)) + change);    // (rounded up: an upper bound)
                    if (!(bound <= maxDeviation)) { refusedForBound++; if (bound > largestRefusedBound) largestRefusedBound = bound; continue; }
                    int group = tri_altitude(mesh, t) >= tri_altitude(mesh, t2) ? mesh.GetTriangleGroup(t) : mesh.GetTriangleGroup(t2);
                    DMesh3.EdgeFlipInfo info;
                    if (mesh.FlipEdge(e, out info) != MeshResult.Ok) continue;
                    mesh.SetTriangleGroup(info.t0, group);
                    mesh.SetTriangleGroup(info.t1, group);
                    dev[info.t0] = bound; dev[info.t1] = bound;
                    flips++;
                }
                count += flips;
                if (flips == 0) break;
            }
            return count;
        }

        // |z on ab - z on cd| at the crossing of the diagonals ab and cd of a convex quad (an upper bound of the change
        // of the surface by the flip), exact and rounded up: in doubles the crossing of nearly parallel diagonals (the
        // case of two needles on one long edge) is off by eps / sin of their angle, far more than ulps of z.
        // z1 - z2 = N / den with den = u x w, N = (a.z - c.z) den + (r x w)(b.z - a.z) - (r x u)(d.z - c.z)
        internal static double diagonal_change(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Func<double, ExactDyadic> E = ExactDyadic.Of;
            if (MathUtil.IsFinite(a.x + a.y + a.z + b.x + b.y + b.z + c.x + c.y + c.z + d.x + d.y + d.z) == false)
                return double.MaxValue;
            ExactDyadic ux = E(b.x) - E(a.x), uy = E(b.y) - E(a.y), wx = E(d.x) - E(c.x), wy = E(d.y) - E(c.y);
            ExactDyadic rx = E(c.x) - E(a.x), ry = E(c.y) - E(a.y);
            ExactDyadic den = ux * wy - uy * wx;
            if (den.Sign == 0) return double.MaxValue;
            ExactDyadic n = (E(a.z) - E(c.z)) * den + (rx * wy - ry * wx) * (E(b.z) - E(a.z)) - (rx * uy - ry * ux) * (E(d.z) - E(c.z));
            if (n.Sign == 0) return 0;
            double q = Math.Abs(ExactDyadic.Quotient(n, den));
            // (rounded to nearest: one step up is above the exact value)
            double ch = ExactInterval.Up(q);
            return MathUtil.IsFinite(ch) ? ch : double.MaxValue;
        }

        /// <summary> the XY altitude of a triangle (twice its area over its longest edge; 0 if degenerate) </summary>
        internal static double TriangleAltitude(DMesh3 mesh, int t) { return tri_altitude(mesh, t); }

        static double tri_altitude(DMesh3 mesh, int t)
        {
            Index3i tv = mesh.GetTriangle(t);
            return altitude(mesh.GetVertex(tv.a).xy, mesh.GetVertex(tv.b).xy, mesh.GetVertex(tv.c).xy);
        }

        /// <summary>
        /// Repair (TERRAIN.md 5.4): collapse the edges shorter than minLength, shortest first, onto the end whose planes
        /// contain the other end's planes, so the triangles stay in their cells; vertices on the toe or a lateral limit
        /// are only removed onto another such vertex, and (barriersAt) over more than cornerMove only onto one that is on all of its barriers.
        /// Where the surface steps, all sides of the step go together ('height': of a vertex, for a side that ends there). Returns the number of collapses.
        /// </summary>
        public static int CollapseShortEdges(DMesh3 mesh, List<List<int>> labels, List<bool> onBarrier, double minLength)
        {
            return CollapseShortEdges(mesh, labels, onBarrier, minLength, null);
        }

        /// <summary>
        /// CollapseShortEdges, appending the collapses made to 'made' (the kept and the removed end in XY, in order), for
        /// ReplayCollapses on a realization with the same vertices in XY (another lowering λ: the lengths are in 3D, so
        /// they move with z, and the decisions are made once per build, TERRAIN.md 5.4)
        /// </summary>
        internal static int CollapseShortEdges(DMesh3 mesh, List<List<int>> labels, List<bool> onBarrier, double minLength, List<Vector2d[]> made,
                                               Func<int, double> height = null, Dictionary<Vector2d, List<int>> barriersAt = null, double cornerMove = 0)
        {
            int count = 0;
            var steps = step_vertices(mesh);
            for (bool again = true; again;) {
                again = false;
                var edges = mesh.EdgeIndices().Select(e => new KeyValuePair<double, int>(edge_length(mesh, e), e))
                    .Where(kv => kv.Key < minLength).OrderBy(kv => kv.Key).ThenBy(kv => kv.Value).ToList();
                foreach (var kv in edges) {
                    int e = kv.Value;
                    if (mesh.IsEdge(e) == false) continue;
                    Index2i ev = mesh.GetEdgeV(e);
                    foreach (var pair in new[] { new Index2i(ev.a, ev.b), new Index2i(ev.b, ev.a) }) {
                        int keep = pair.a, remove = pair.b;
                        if (labels[remove].All(l => labels[keep].Contains(l)) == false) continue;
                        if (onBarrier[remove] && onBarrier[keep] == false) continue;
                        if (collapse_keeps_shapes(mesh, keep, remove, minLength) == false) continue;
                        DMesh3.EdgeCollapseInfo info;
                        Vector3d kp = mesh.GetVertex(keep);
                        Vector2d rp = mesh.GetVertex(remove).xy;
                        // (a corner of the domain that goes takes the area beside its other barrier with it, up to its move times that barrier's length)
                        List<int> br, bk;
                        if (barriersAt != null && kp.xy.Distance(rp) > cornerMove && barriersAt.TryGetValue(rp, out br) && (barriersAt.TryGetValue(kp.xy, out bk) == false || br.All(x => bk.Contains(x)) == false)) continue;
                        List<int> other;
                        if (steps.TryGetValue(rp, out other) && other.All(w => {
                            if (w == remove) return true;
                            int k = neighbour_at(mesh, w, kp.xy);
                            if (k < 0) return height != null && collapse_keeps_shapes(mesh, keep, w, minLength);
                            return labels[w].All(l => labels[k].Contains(l)) && collapse_keeps_shapes(mesh, k, w, minLength);
                        }) == false) continue;
                        if (mesh.CollapseEdge(keep, remove, out info) == MeshResult.Ok) {
                            mesh.SetVertex(keep, kp);
                            collapse_other_sides(mesh, steps, keep, remove, kp.xy, rp, height);
                            if (made != null) made.Add(new[] { kp.xy, rp });
                            count++;
                            again = true;
                            break;
                        }
                    }
                }
            }
            return count;
        }

        // where the surface steps, each side has its own vertex at a place, and the composite takes a step only from equal edges on both sides:
        // the places with more than one vertex
        static Dictionary<Vector2d, List<int>> step_vertices(DMesh3 mesh)
        {
            var first = new Dictionary<Vector2d, int>();
            var steps = new Dictionary<Vector2d, List<int>>();
            foreach (int v in mesh.VertexIndices()) {
                Vector2d p = mesh.GetVertex(v).xy;
                int f;
                List<int> l;
                if (first.TryGetValue(p, out f) == false) { first[p] = v; continue; }
                if (steps.TryGetValue(p, out l) == false) steps[p] = l = new List<int> { f };
                l.Add(v);
            }
            return steps;
        }

        static int neighbour_at(DMesh3 mesh, int v, Vector2d p)
        {
            foreach (int n in mesh.VtxVerticesItr(v)) if (mesh.GetVertex(n).xy == p) return n;
            return -1;
        }

        // 'remove' at rp has gone to 'keep' at kp: the vertices of the other sides at rp go there too, into their neighbour there, or where
        // that side has no vertex there (it ends at rp) they move, onto the lowest of their planes ('height', mirrored for fill)
        static void collapse_other_sides(DMesh3 mesh, Dictionary<Vector2d, List<int>> steps, int keep, int remove, Vector2d kp, Vector2d rp,
                                         Func<int, double> height)
        {
            List<int> other, there;
            if (steps.TryGetValue(rp, out other) == false) return;
            steps.Remove(rp);
            if (steps.TryGetValue(kp, out there) == false) steps[kp] = there = new List<int> { keep };
            foreach (int w in other) {
                if (w == remove) continue;
                int k = neighbour_at(mesh, w, kp);
                Vector3d p = k >= 0 ? mesh.GetVertex(k) : Vector3d.Zero;
                DMesh3.EdgeCollapseInfo info;
                if (k >= 0 && mesh.CollapseEdge(k, w, out info) == MeshResult.Ok) { mesh.SetVertex(k, p); continue; }
                if (k >= 0 || height == null) continue;
                mesh.SetVertex(w, new Vector3d(kp.x, kp.y, mesh.GetVertex(w).z));
                mesh.SetVertex(w, new Vector3d(kp.x, kp.y, height(w)));
                there.Add(w);
            }
        }

        /// <summary>
        /// The collapses of CollapseShortEdges again, on a realization with the same vertices in XY: each the edge
        /// between the vertices at the recorded ends, in order, onto the kept one (its position kept). Returns the
        /// number made (fewer if an edge is not there; the exact check of every triangle decides).
        /// </summary>
        internal static int ReplayCollapses(DMesh3 mesh, List<Vector2d[]> made, Func<int, double> height = null)
        {
            var at = new Dictionary<Vector2d, int>();
            foreach (int v in mesh.VertexIndices()) at[mesh.GetVertex(v).xy] = v;
            var steps = step_vertices(mesh);
            int count = 0;
            foreach (Vector2d[] c in made) {
                int keep = -1, remove;
                if (at.TryGetValue(c[1], out remove) == false) continue;
                List<int> sides;
                if (steps.TryGetValue(c[1], out sides) == false) keep = neighbour_at(mesh, remove, c[0]);
                else
                    foreach (int v in sides) {
                        int k = neighbour_at(mesh, v, c[0]);
                        if (k >= 0) { keep = k; remove = v; break; }
                    }
                if (keep < 0) continue;
                Vector3d kp = mesh.GetVertex(keep);
                DMesh3.EdgeCollapseInfo info;
                if (mesh.CollapseEdge(keep, remove, out info) != MeshResult.Ok) continue;
                mesh.SetVertex(keep, kp);
                collapse_other_sides(mesh, steps, keep, remove, c[0], c[1], height);
                at.Remove(c[1]);
                count++;
            }
            return count;
        }

        /// <summary> the height of a vertex of a realization: the lowest of its planes, lowered by 'lower' (as Realize) </summary>
        internal Func<int, double> HeightOf(DMesh3 mesh, double lower, bool fill)
        {
            return v => {
                Vector3d p = mesh.GetVertex(v);
                double z = double.MaxValue;
                foreach (int l in OutLabels[v]) z = MathUtil.MinExact(z, K.Height(l, p.x, p.y, lower));
                return fill ? -z : z;
            };
        }

        static double edge_length(DMesh3 m, int e)
        {
            Index2i ev = m.GetEdgeV(e);
            return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
        }

        // (in XY: the band merge's decisions do not depend on the lowering λ, which moves z only)
        // an upper bound of |a - b| (each step rounded up: the difference, its square, the sum, the root; exactly 0 for
        // a = b). Scales bitwise with 2^k away from subnormals
        internal static double distance_up(Vector2d a, Vector2d b)
        {
            double dx = a.x - b.x, dy = a.y - b.y;
            dx = dx == 0 ? 0 : ExactInterval.Up(Math.Abs(dx));
            dy = dy == 0 ? 0 : ExactInterval.Up(Math.Abs(dy));
            double sx = dx == 0 ? 0 : ExactInterval.Up(dx * dx), sy = dy == 0 ? 0 : ExactInterval.Up(dy * dy);
            double sum = sx + sy;
            if (sum == 0) return 0;
            return ExactInterval.Up(Math.Sqrt(ExactInterval.Up(sum)));
        }

        static double edge_length_xy(DMesh3 m, int e)
        {
            Index2i ev = m.GetEdgeV(e);
            return m.GetVertex(ev.a).xy.Distance(m.GetVertex(ev.b).xy);
        }

        /// <summary>
        /// The targeted merge of the band (TERRAIN.md 5.4, "Repair of the band") on a realization: see the static
        /// overload; the heights are the planes' at 'lower' (as Realize).
        /// </summary>
        internal int BandMerge(DMesh3 mesh, double maxLength, double lower, bool fill, Func<int, bool> fails, out double merged)
        {
            return BandMerge(mesh, OutLabels, OnBarrier, (l, x, y) => K.Height(l, x, y, lower), maxLength, fill, fails, out merged);
        }

        /// <summary>
        /// The targeted merge of the band: an edge with XY length at most maxLength (at most MinFeatureSize, so both its
        /// triangles are needles: a triangle's altitude is at most its shortest edge), whose ends are on no barrier and
        /// have different plane sets (a near-quadruple point, which CollapseShortEdges may not collapse, or nested sets
        /// that it left: it refuses a collapse that shrinks a thin altitude, and it measures in 3D), is collapsed onto one end (more labels first, then x,
        /// then y). The kept vertex takes the union of the plane sets and the lowest of those planes at its XY
        /// ('height', mirrored for fill). Made only if every other triangle of the removed vertex stays counter-clockwise,
        /// the link condition holds, and no original position merged into the removed vertex (its own and those merged
        /// into it before) moves by more than maxLength in XY (an upper bound of the distance, rounded up): chains (clusters of triple points) are merged, the
        /// cumulative move of every position capped by maxLength. Passes until one merges nothing (each merge removes a
        /// vertex, so finitely many); in a pass shortest edges first, then by id. Only where a triangle of the edge fails
        /// ('fails', the exact checks on the current mesh; null: all qualify), so a needle that passes is left as it is,
        /// and not at the mesh's boundary (the cap's level line: a collapse there would move it). Decisions in XY and by
        /// those checks, so they depend on the realization through the checks only. Returns the number of merges;
        /// 'merged' is an upper bound of the largest move of an original position (0 if none).
        /// </summary>
        internal static int BandMerge(DMesh3 mesh, List<List<int>> labels, List<bool> onBarrier, Func<int, double, double, double> height,
                                      double maxLength, bool fill, Func<int, bool> fails, out double merged)
        {
            merged = 0;
            int count = 0;
            if (!(maxLength > 0)) return 0;
            // the original XY positions merged into a vertex before (absent: only its own); a vertex keeps its XY
            var origins = new Dictionary<int, List<Vector2d>>();
            for (bool more = true; more; ) {
                more = false;
                var candidates = mesh.EdgeIndices().Select(e => new KeyValuePair<double, int>(edge_length_xy(mesh, e), e))
                    .Where(kv => kv.Key <= maxLength).OrderBy(kv => kv.Key).ThenBy(kv => kv.Value).ToList();
                foreach (var kv in candidates) {
                    int e = kv.Value;
                    // (an edge of a removed vertex goes to the kept one in a collapse, and its length changes: the cap on
                    // the move below covers it, as the removed end moves by the edge's length)
                    if (mesh.IsEdge(e) == false) continue;
                    Index2i ev = mesh.GetEdgeV(e);
                    if (onBarrier[ev.a] || onBarrier[ev.b]) continue;
                    if (mesh.IsBoundaryVertex(ev.a) || mesh.IsBoundaryVertex(ev.b)) continue;
                    List<int> la = labels[ev.a], lb = labels[ev.b];
                    if (la.Count == lb.Count && la.All(l => lb.Contains(l))) continue;
                    if (fails != null) {
                        Index2i et = mesh.GetEdgeT(e);
                        if (fails(et.a) == false && (et.b < 0 || fails(et.b) == false)) continue;
                    }
                    Vector3d pa = mesh.GetVertex(ev.a), pb = mesh.GetVertex(ev.b);
                    bool keepA = la.Count != lb.Count ? la.Count > lb.Count : (pa.x != pb.x ? pa.x < pb.x : pa.y < pb.y);
                    int keep = keepA ? ev.a : ev.b, remove = keepA ? ev.b : ev.a;
                    Vector3d kp = mesh.GetVertex(keep);
                    // (the moves of the positions merged into 'remove', to the kept XY)
                    List<Vector2d> moved;
                    if (origins.TryGetValue(remove, out moved) == false) moved = new List<Vector2d> { mesh.GetVertex(remove).xy };
                    double move = moved.Max(o => distance_up(o, kp.xy));
                    if (move > maxLength) continue;
                    if (stays_counter_clockwise(mesh, keep, remove) == false) continue;
                    var union = new List<int>(labels[keep]);
                    foreach (int l in labels[remove]) if (union.Contains(l) == false) union.Add(l);
                    DMesh3.EdgeCollapseInfo info;
                    if (mesh.CollapseEdge(keep, remove, out info) != MeshResult.Ok) continue;
                    double z = double.MaxValue;
                    foreach (int l in union) z = MathUtil.MinExact(z, height(l, kp.x, kp.y));
                    mesh.SetVertex(keep, new Vector3d(kp.x, kp.y, fill ? -z : z));
                    labels[keep] = union;
                    List<Vector2d> kept;
                    if (origins.TryGetValue(keep, out kept) == false) origins[keep] = kept = new List<Vector2d> { kp.xy };
                    kept.AddRange(moved);
                    origins.Remove(remove);
                    merged = Math.Max(merged, move);
                    count++;
                    more = true;
                }
            }
            return count;
        }

        // every triangle of 'remove' that does not contain 'keep' stays counter-clockwise with 'remove' at 'keep' (exact)
        static bool stays_counter_clockwise(DMesh3 mesh, int keep, int remove)
        {
            Vector2d k = mesh.GetVertex(keep).xy;
            foreach (int t in mesh.VtxTrianglesItr(remove)) {
                Index3i tv = mesh.GetTriangle(t);
                if (tv.a == keep || tv.b == keep || tv.c == keep) continue;
                Vector2d a = mesh.GetVertex(tv.a).xy, b = mesh.GetVertex(tv.b).xy, c = mesh.GetVertex(tv.c).xy;
                if (tv.a == remove) a = k; else if (tv.b == remove) b = k; else c = k;
                if (ExactPredicates.Orient2d(a, b, c) <= 0) return false;
            }
            return true;
        }
    }
}
