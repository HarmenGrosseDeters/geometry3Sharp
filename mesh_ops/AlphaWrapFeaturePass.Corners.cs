// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Alpha wrap features: corner snapping and the retry pass
namespace gs
{
    internal partial class AlphaWrapFeaturePass
    {
        const double CornerMinDet = 0.1;
        const double CornerEigenTol = 0.01; // singular value cutoff 0.1 (eigenvalue ratio 0.01), admits creases >= 30 deg
        const double CornerMinCreaseSpan = 0.05;
        const int MaxCornerRingPlanes = 12;

        static void add_distinct_plane(List<PlaneEntry> planes, Vector3d n, double d)
        {
            if (planes.Count >= MaxCornerRingPlanes || n.LengthSquared < 0.5) return;
            for (int i = 0; i < planes.Count; ++i)
                if (planes[i].N.Dot(n) >= CosSamePlane) return;
            planes.Add(new PlaneEntry { N = n, D = d });
        }

        static bool solve_three_planes(PlaneEntry p0, PlaneEntry p1, PlaneEntry p2, Vector3d v, out Vector3d x)
        {
            x = v;
            Vector3d n0 = p0.N, n1 = p1.N, n2 = p2.N;
            Vector3d c23 = n1.Cross(n2);
            Vector3d c31 = n2.Cross(n0);
            Vector3d c12 = n0.Cross(n1);
            double det = n0.Dot(c23);
            if (!(Math.Abs(det) >= CornerMinDet)) return false;
            double r0 = p0.D - n0.Dot(v);
            double r1 = p1.D - n1.Dot(v);
            double r2 = p2.D - n2.Dot(v);
            double mr = Math.Max(Math.Abs(r0), Math.Max(Math.Abs(r1), Math.Abs(r2)));
            if (double.IsNaN(mr) || double.IsInfinity(mr)) return false;
            if (mr == 0) return x.IsFinite;
            Vector3d dx;
            if (mr >= FastScaleMin && mr <= FastScaleMax) {
                dx = (r0 * c23 + r1 * c31 + r2 * c12) / det;
            } else {
                int e = Pow2Exp(mr);
                double s0 = ExactPoint3.ScaleB(r0, -e);
                double s1 = ExactPoint3.ScaleB(r1, -e);
                double s2 = ExactPoint3.ScaleB(r2, -e);
                dx = ScaleVec((s0 * c23 + s1 * c31 + s2 * c12) / det, e);
            }
            x = v + dx;
            return x.IsFinite;
        }

        static bool solve_qef_planes(List<PlaneEntry> planes, Vector3d v, SymmetricEigenSolver solver, out Vector3d x)
        {
            x = v;
            int m = planes.Count;
            if (m < 3 || !v.IsFinite) return false;
            var rs = new double[m];
            double mr = 0;
            for (int i = 0; i < m; ++i) {
                double r = planes[i].D - planes[i].N.Dot(v);
                double ar = Math.Abs(r);
                if (double.IsNaN(ar) || double.IsInfinity(ar)) return false;
                rs[i] = r;
                if (ar > mr) mr = ar;
            }
            int exp = 0;
            bool scaled = mr > 0 && (mr < FastScaleMin || mr > FastScaleMax);
            if (scaled) exp = Pow2Exp(mr);

            var A = new double[9];
            Vector3d b = Vector3d.Zero;
            for (int i = 0; i < m; ++i) {
                Vector3d n = planes[i].N;
                double ri = scaled ? ExactPoint3.ScaleB(rs[i], -exp) : rs[i];
                A[0] += n.x * n.x; A[1] += n.x * n.y; A[2] += n.x * n.z;
                A[3] += n.y * n.x; A[4] += n.y * n.y; A[5] += n.y * n.z;
                A[6] += n.z * n.x; A[7] += n.z * n.y; A[8] += n.z * n.z;
                b += ri * n;
            }
            if (solver.Solve(A, SymmetricEigenSolver.SortType.Decreasing) == SymmetricEigenSolver.NO_CONVERGENCE)
                return false;
            double[] evals = solver.GetEigenvalues();
            if (!(evals[0] > 1e-12) || !(evals[2] >= CornerEigenTol * evals[0]))
                return false;
            if (mr == 0) return true;
            Vector3d dx = Vector3d.Zero;
            for (int c = 0; c < 3; ++c) {
                double[] ev = solver.GetEigenvector(c);
                var e = new Vector3d(ev[0], ev[1], ev[2]);
                dx += (e.Dot(b) / evals[c]) * e;
            }
            if (scaled) dx = ScaleVec(dx, exp);
            x = v + dx;
            return x.IsFinite;
        }

        bool input_corner_crease(PlaneEntry a, PlaneEntry b, Vector3d x, out Vector3d dir)
        {
            dir = Vector3d.Zero;
            if (a.N.Dot(b.N) >= cosCrease) return false;
            Vector3d c = a.N.Cross(b.N);
            double len = c.Length;
            if (!(len > 1e-6)) return false;
            dir = c / len;
            if (varifold != null)
                return input_crease(new Label { Kind = 1, N = a.N, D = a.D }, new Label { Kind = 1, N = b.N, D = b.D }, x);
            return miters != null && miters.AnyWithinCorner(x, dir, CosCornerAlign, MaxMiterDistance * offset, MaxMiterShift * offset);
        }

        static bool creases_span_3d(List<Vector3d> dirs)
        {
            int n = dirs.Count;
            if (n < 3) return false;
            for (int i = 0; i < n; ++i)
                for (int j = i + 1; j < n; ++j) {
                    Vector3d cr = dirs[i].Cross(dirs[j]);
                    for (int k = j + 1; k < n; ++k)
                        if (Math.Abs(cr.Dot(dirs[k])) >= CornerMinCreaseSpan)
                            return true;
                }
            return false;
        }

        bool find_corner_target(int vid, List<int> nbrs, List<int> nbrs2, List<PlaneEntry> planes, List<PlaneEntry> inliers, List<Vector3d> creaseDirs, SymmetricEigenSolver qefSolver, double maxMove, out Vector3d target, out double dist)
        {
            target = Vector3d.Zero;
            dist = double.PositiveInfinity;
            planes.Clear();
            Label lv = label(vid);
            if (lv.Kind >= 1) add_distinct_plane(planes, lv.N, lv.D);
            if (lv.Kind >= 2) add_distinct_plane(planes, lv.N2, lv.D2);
            nbrs.Clear();
            Mesh.GetVtxNeighborsFast(vid, nbrs);
            nbrs.Sort();
            for (int i = 0; i < nbrs.Count; ++i) {
                Label ln = label(nbrs[i]);
                if (ln.Kind >= 1) add_distinct_plane(planes, ln.N, ln.D);
                if (ln.Kind >= 2) add_distinct_plane(planes, ln.N2, ln.D2);
            }
            // At concave corners bridged by the alpha ball, the 3rd plane can sit two hops away from a crease vertex.
            if (planes.Count == 2 && planes[0].N.Dot(planes[1].N) < cosCrease) {
                for (int i = 0; i < nbrs.Count && planes.Count < MaxCornerRingPlanes; ++i) {
                    nbrs2.Clear();
                    Mesh.GetVtxNeighborsFast(nbrs[i], nbrs2);
                    nbrs2.Sort();
                    for (int j = 0; j < nbrs2.Count && planes.Count < MaxCornerRingPlanes; ++j) {
                        Label ln2 = label(nbrs2[j]);
                        if (ln2.Kind >= 1) add_distinct_plane(planes, ln2.N, ln2.D);
                        if (ln2.Kind >= 2) add_distinct_plane(planes, ln2.N2, ln2.D2);
                    }
                }
            }
            int m = planes.Count;
            if (m < 3) return false;
            Vector3d v = Mesh.GetVertex(vid);

            // Exact 3-plane intersection when 3 distinct planes meet
            if (m == 3) {
                if (planes[0].N.Dot(planes[1].N) >= cosCrease
                    || planes[1].N.Dot(planes[2].N) >= cosCrease
                    || planes[2].N.Dot(planes[0].N) >= cosCrease)
                    return false;
                if (!solve_three_planes(planes[0], planes[1], planes[2], v, out Vector3d x))
                    return false;
                double d = safe_dist(x, v);
                if (double.IsInfinity(d) || !(d <= maxMove)) return false;
                if (!input_corner_crease(planes[0], planes[1], x, out Vector3d d01)
                    || !input_corner_crease(planes[1], planes[2], x, out Vector3d d12)
                    || !input_corner_crease(planes[2], planes[0], x, out Vector3d d20))
                    return false;
                if (!(Math.Abs(d01.Dot(d12.Cross(d20))) >= CornerMinCreaseSpan))
                    return false;
                target = x; dist = d;
                return true;
            }

            // 4+ planes: first try rank-3 QEF (handles 4+ face apices such as pyramids where opposite faces do not share an edge)
            if (solve_qef_planes(planes, v, qefSolver, out Vector3d xq)) {
                double dq = safe_dist(xq, v);
                if (!double.IsInfinity(dq) && dq <= maxMove) {
                    inliers.Clear();
                    Vector3d dv = xq - v;
                    for (int i = 0; i < m; ++i) {
                        double res = planes[i].N.Dot(dv) - (planes[i].D - planes[i].N.Dot(v));
                        if (Math.Abs(res) <= 0.5 * offset)
                            inliers.Add(planes[i]);
                    }
                    if (inliers.Count >= 3) {
                        creaseDirs.Clear();
                        for (int i = 0; i < inliers.Count; ++i)
                            for (int j = i + 1; j < inliers.Count; ++j)
                                if (input_corner_crease(inliers[i], inliers[j], xq, out Vector3d dir))
                                    creaseDirs.Add(dir);
                        if (creases_span_3d(creaseDirs)) {
                            target = xq; dist = dq;
                            return true;
                        }
                    }
                }
            }

            // Fallback when an extra nearby face in the 1-ring polluted the full QEF: closest valid 3-plane corner
            bool found = false;
            for (int i = 0; i < m; ++i) {
                for (int j = i + 1; j < m; ++j) {
                    if (planes[i].N.Dot(planes[j].N) >= cosCrease) continue;
                    for (int k = j + 1; k < m; ++k) {
                        if (planes[i].N.Dot(planes[k].N) >= cosCrease || planes[j].N.Dot(planes[k].N) >= cosCrease) continue;
                        if (!solve_three_planes(planes[i], planes[j], planes[k], v, out Vector3d x)) continue;
                        double d = safe_dist(x, v);
                        if (double.IsInfinity(d) || !(d <= maxMove) || (found && d >= dist)) continue;
                        if (!input_corner_crease(planes[i], planes[j], x, out Vector3d d01)
                            || !input_corner_crease(planes[j], planes[k], x, out Vector3d d12)
                            || !input_corner_crease(planes[k], planes[i], x, out Vector3d d20))
                            continue;
                        if (!(Math.Abs(d01.Dot(d12.Cross(d20))) >= CornerMinCreaseSpan)) continue;
                        found = true; target = x; dist = d;
                    }
                }
            }
            return found;
        }

        sealed class CornerSet
        {
            const int CornerCellLimit = 1 << 28;
            readonly Dictionary<Vector3i, List<int>> cells = new Dictionary<Vector3i, List<int>>();
            readonly List<Vector3d> pts = new List<Vector3d>();
            readonly List<int> wide = new List<int>();
            readonly Vector3d origin;
            readonly double tol, cellSize;
            readonly bool validCell;

            internal CornerSet(Vector3d origin, double tol)
            {
                this.origin = origin;
                this.tol = tol;
                cellSize = 2.0 * tol;
                validCell = cellSize > 0 && !double.IsInfinity(cellSize) && origin.IsFinite;
            }

            bool TryKey(Vector3d p, out Vector3i key)
            {
                if (!validCell || !p.IsFinite) { key = default(Vector3i); return false; }
                double fx = Math.Floor((p.x - origin.x) / cellSize);
                double fy = Math.Floor((p.y - origin.y) / cellSize);
                double fz = Math.Floor((p.z - origin.z) / cellSize);
                if (Math.Abs(fx) <= CornerCellLimit && Math.Abs(fy) <= CornerCellLimit && Math.Abs(fz) <= CornerCellLimit) {
                    key = new Vector3i((int)fx, (int)fy, (int)fz);
                    return true;
                }
                key = default(Vector3i);
                return false;
            }

            internal void Add(Vector3d p)
            {
                int id = pts.Count;
                pts.Add(p);
                if (TryKey(p, out Vector3i k)) {
                    List<int> list;
                    if (!cells.TryGetValue(k, out list)) cells[k] = list = new List<int>(2);
                    list.Add(id);
                } else {
                    wide.Add(id);
                }
            }

            internal bool ContainsNear(Vector3d p)
            {
                if (!p.IsFinite) return false;
                for (int i = 0; i < wide.Count; ++i)
                    if (safe_dist(pts[wide[i]], p) <= tol) return true;
                if (cells.Count == 0) return false;
                if (!TryKey(p, out Vector3i k)) {
                    for (int i = 0; i < pts.Count; ++i)
                        if (safe_dist(pts[i], p) <= tol) return true;
                    return false;
                }
                for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx) {
                            List<int> list;
                            if (!cells.TryGetValue(new Vector3i(k.x + dx, k.y + dy, k.z + dz), out list)) continue;
                            for (int i = 0; i < list.Count; ++i)
                                if (safe_dist(pts[list[i]], p) <= tol) return true;
                        }
                return false;
            }
        }

        bool corner_pass()
        {
            double maxMove = CornerRadius * alpha;
            if (!(maxMove > 0)) return true;
            var candidates = new List<CornerCandidate>();
            var nbrs = new List<int>(12);
            var nbrs2 = new List<int>(12);
            var planes = new List<PlaneEntry>(MaxCornerRingPlanes);
            var inliers = new List<PlaneEntry>(MaxCornerRingPlanes);
            var creaseDirs = new List<Vector3d>(16);
            var qefSolver = new SymmetricEigenSolver(3, 64);

            int maxV = Mesh.MaxVertexID;
            for (int vid = 0; vid < maxV; ++vid) {
                if ((vid & 1023) == 0 && CancelF()) return false;
                if (!Mesh.IsVertex(vid)) continue;
                if (label(vid).Kind == 3) continue;
                if (find_corner_target(vid, nbrs, nbrs2, planes, inliers, creaseDirs, qefSolver, maxMove, out Vector3d target, out double dist))
                    candidates.Add(new CornerCandidate { Dist = dist, Vid = vid, Target = target });
            }
            if (candidates.Count == 0) return true;

            // Nearest vertex to each corner first; ties broken by vertex id (deterministic and exact under 2^k scaling)
            candidates.Sort((a, b) => {
                int c = a.Dist.CompareTo(b.Dist);
                return c != 0 ? c : a.Vid.CompareTo(b.Vid);
            });

            for (int i = 0; i < candidates.Count; ++i) {
                if ((i & 255) == 0 && CancelF()) return false;
                CornerCandidate cand = candidates[i];
                if (!Mesh.IsVertex(cand.Vid) || label(cand.Vid).Kind == 3) continue;
                if (snappedCorners.ContainsNear(cand.Target)) continue;
                if (safe_dist(Mesh.GetVertex(cand.Vid), cand.Target) < 0.02 * offset) {
                    Label cur = label(cand.Vid); cur.Kind = 3; set_label(cand.Vid, cur);
                    snappedCorners.Add(cand.Target);
                    continue;
                }
                if (try_move(cand.Vid, cand.Target)) {
                    Label cur = label(cand.Vid); cur.Kind = 3; set_label(cand.Vid, cur);
                    snappedCorners.Add(cand.Target);
                    CornerSnaps++;
                } else {
                    Rejected++;
                    CornerRejected++;
                    if (RetryRefused) refusedCorners.Add(cand);
                }
            }
            return true;
        }

        // bounded single retry over operations refused earlier after neighbours moved
        bool retry_pass()
        {
            var nbrs = new List<int>(12);

            // 1. Refused plane moves (only vertices still on a single face plane whose 1-ring changed since refusal)
            for (int i = 0; i < refusedPlanes.Count; ++i) {
                if ((i & 1023) == 0 && CancelF()) return false;
                RefusedVertex rv = refusedPlanes[i];
                int vid = rv.Vid;
                if (!Mesh.IsVertex(vid)) continue;
                Label l = label(vid);
                if (l.Kind != 1) continue;
                if (get_epoch(vid) == rv.Stamp) { RetryPlanesSkippedUnchanged++; continue; }
                Vector3d v = Mesh.GetVertex(vid);
                double off = l.D - l.N.Dot(v);
                if (Math.Abs(off) < 0.02 * offset) continue;
                if (try_move(vid, v + off * l.N)) RetryPlaneMoves++;
            }

            // 2. Refused crease snaps (only vertices still on a single face plane whose 1-ring changed since refusal)
            for (int i = 0; i < refusedCreases.Count; ++i) {
                if ((i & 255) == 0 && CancelF()) return false;
                RefusedVertex rv = refusedCreases[i];
                int vid = rv.Vid;
                if (!Mesh.IsVertex(vid)) continue;
                Label la = label(vid);
                if (la.Kind != 1) continue;
                if (get_epoch(vid) == rv.Stamp) { RetryCreasesSkippedUnchanged++; continue; }
                Vector3d a = Mesh.GetVertex(vid);
                double bestD = double.PositiveInfinity;
                bool hasBest = false;
                Vector3d bestX = a;
                Label bestOther = default(Label);
                nbrs.Clear();
                Mesh.GetVtxNeighborsFast(vid, nbrs);
                nbrs.Sort();
                for (int j = 0; j < nbrs.Count; ++j) {
                    int nb = nbrs[j];
                    Label lb = label(nb);
                    if (!crossing(la, lb)) continue;
                    Vector3d b = Mesh.GetVertex(nb), m, x;
                    if (!crease_point(la, lb, 0.5 * a + 0.5 * b, out m)) continue;
                    double t = edge_param(a, b, m);
                    if (double.IsNaN(t) || t > SnapFraction || !input_crease(la, lb, m)) continue;
                    if (!crease_point(la, lb, a, out x)) continue;
                    double d = safe_dist(x, a);
                    if (!hasBest || d < bestD) { bestD = d; bestX = x; bestOther = lb; hasBest = true; }
                }
                if (!hasBest) continue;
                if (try_move(vid, bestX)) {
                    set_label(vid, new Label { Kind = 2, N = la.N, D = la.D, N2 = bestOther.N, D2 = bestOther.D });
                    RetryCreaseSnaps++;
                }
            }

            // 3. Refused splits
            if (refusedSplits.Count > 0) {
                var ids = new List<Index3i>(4);
                var tris = new List<Triangle3d>(4);
                var removed = new HashSet<int>();
                for (int i = 0; i < refusedSplits.Count; ++i) {
                    if ((i & 255) == 0 && CancelF()) return false;
                    if (try_split_edge(refusedSplits[i], ids, tris, removed) > 0)
                        RetrySplits++;
                }
            }

            // 4. Refused corners (only corners not yet occupied)
            if (Corners && refusedCorners.Count > 0) {
                double maxMove = CornerRadius * alpha;
                for (int i = 0; i < refusedCorners.Count; ++i) {
                    if ((i & 255) == 0 && CancelF()) return false;
                    CornerCandidate cand = refusedCorners[i];
                    if (!Mesh.IsVertex(cand.Vid) || label(cand.Vid).Kind == 3) continue;
                    if (snappedCorners.ContainsNear(cand.Target)) continue;
                    double d = safe_dist(Mesh.GetVertex(cand.Vid), cand.Target);
                    if (double.IsInfinity(d) || !(d <= maxMove)) continue;
                    if (d < 0.02 * offset) {
                        Label cur = label(cand.Vid); cur.Kind = 3; set_label(cand.Vid, cur);
                        snappedCorners.Add(cand.Target);
                        continue;
                    }
                    if (try_move(cand.Vid, cand.Target)) {
                        Label cur = label(cand.Vid); cur.Kind = 3; set_label(cand.Vid, cur);
                        snappedCorners.Add(cand.Target);
                        RetryCorners++;
                    }
                }
            }

            // 5. Refused flips
            if (EnableFlips && refusedFlips.Count > 0) {
                var ids = new List<Index3i>(2);
                var tris = new List<Triangle3d>(2);
                var removed = new HashSet<int>();
                for (int i = 0; i < refusedFlips.Count; ++i) {
                    if ((i & 255) == 0 && CancelF()) return false;
                    if (try_flip_edge(refusedFlips[i], ids, tris, removed) > 0)
                        RetryFlips++;
                }
            }
            return true;
        }
    }
}
