using System;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> Public access to the internal diagnostic hooks of <see cref="MeshMiteredOffset"/> for tools that reference the test project (benchmarks/MeshMiteredOffsetThingi). </summary>
    public static class MiteredOffsetHooks
    {
        /// <summary> sets <c>VerifyHook</c>: called with the boolean's result, the input and the distance (work frame) just before the result distances are verified </summary>
        public static void SetVerifyHook(MeshMiteredOffset op, Action<DMesh3, DMesh3, double> hook) { op.VerifyHook = hook; }

        /// <summary> sets <c>PiecesStageHook</c>: called with the work mesh and the combined offset pieces just before the exact boolean runs </summary>
        public static void SetPiecesHook(MeshMiteredOffset op, Action<DMesh3, DMesh3> hook) { op.PiecesStageHook = hook; }

        static MeshMiteredOffset.PatchStageInfo stage;
        /// <summary> keeps the patches of the next Compute() for <see cref="EdgeReport"/> </summary>
        public static void CapturePatches(MeshMiteredOffset op) { op.PatchStageHook = i => stage = i; MeshMiteredOffset.DiagClipped = new System.Collections.Generic.List<(Vector3d at, string why)>(); }

        static string Side(int t0, int t1, Vector3d e)
        {
            if (MeshMiteredOffset.is_same_offset_plane(stage.PatchId[t0], stage.Normal[t0], stage.PatchId[t1], stage.Normal[t1])) return "same";
            Vector3d n0 = stage.Normal[t0], n1 = stage.Normal[t1];
            int o = n0.Dot(n1) > 0 ? -ExactPredicates.Orient3d(Vector3d.Zero, e, n0, n1) : 9;
            return (o < 0 ? "c" : o == 9 ? "steep" : o > 0 ? "r" : "zero") + $"{2 * Math.Asin(Math.Min(1, 0.5 * (n0 - n1).Length)):G3}";
        }

        /// <summary> the edges around a vertex in cyclic order (convex c / reflex r with the angle of the patch normals in rad) </summary>
        static string Fan(int v)
        {
            var sb = new System.Text.StringBuilder();
            int start = stage.Tris.FindIndex(f => f.a == v || f.b == v || f.c == v), t = start, n = 0;
            do {
                Index3i f = stage.Tris[t];
                int j = f.a == v ? 0 : f.b == v ? 1 : 2, w = f[(j + 2) % 3];     // the edge (w, v) of t is the edge (v, w) of the next one
                int nx = stage.Tris.FindIndex(g => (g.a == v && g.b == w) || (g.b == v && g.c == w) || (g.c == v && g.a == w));
                if (nx < 0) { sb.Append(" open"); break; }
                sb.Append(" " + Side(t, nx, stage.Verts[v] - stage.Verts[w]) + (stage.Active(stage.PatchId[nx]) ? "*" : ""));
                t = nx;
            } while (t != start && ++n < 40);
            return sb.ToString();
        }

        /// <summary> coordinate-free facts about the input edge nearest to a point of the work frame, and which part of it is uncovered </summary>
        public static string EdgeReport(Vector3d p, double d, Func<Vector3d, bool> covered)
        {
            int bt = -1, bj = -1; double best = double.MaxValue;
            for (int t = 0; t < stage.Tris.Count; ++t) {
                if (!stage.Valid[t]) continue;
                for (int j = 0; j < 3; ++j) {
                    var seg = new Segment3d(stage.Verts[stage.Tris[t][j]], stage.Verts[stage.Tris[t][(j + 1) % 3]]);
                    double ds = seg.DistanceSquared(p);
                    if (ds < best) { best = ds; bt = t; bj = j; }
                }
            }
            int u = stage.Tris[bt][bj], v = stage.Tris[bt][(bj + 1) % 3];
            int o = stage.Tris.FindIndex(g => (g.a == v && g.b == u) || (g.b == v && g.c == u) || (g.c == v && g.a == u));
            Vector3d a = stage.Verts[u], b = stage.Verts[v], e = b - a; double len = e.Normalize();
            if (o < 0) return "open edge";
            Vector3d n = (stage.Normal[bt] + stage.Normal[o]).Normalized, side = n.Cross(e).Normalized;
            var sb = new System.Text.StringBuilder($"edge {Side(bt, o, e)} len={len / d:G4}d off={Math.Sqrt(best) / d:G2}d at={(p - a).Dot(e) / len:F3} shifted={stage.Active(stage.PatchId[bt])}/{stage.Active(stage.PatchId[o])} raw_vs_patch={Raw(bt).AngleR(stage.Normal[bt]):G2}/{Raw(o).AngleR(stage.Normal[o]):G2} stretch=");
            for (int k = 0; k <= 40; ++k) {
                double s = Math.Min(Math.Max(k / 40.0, 1e-4), 1 - 1e-4);
                bool all = true;
                foreach (double h in new[] { 0.05, 0.3, 0.6 })
                    foreach (double w in new[] { 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2 })
                        foreach (int sg in new[] { -1, 1 })
                            if (all) all = covered(a + s * len * e + h * d * n + sg * w * d * side);
                sb.Append(all ? '.' : 'x');
            }
            sb.Append(" fanA:" + Fan(u) + " fanB:" + Fan(v));
            foreach (var (at, why) in MeshMiteredOffset.DiagClipped) if (at.Distance(0.5 * (a + b)) < 1e-9 * d) sb.Append(" clipped " + why);
            int nc = 0;
            foreach (var (at, why) in System.Linq.Enumerable.OrderBy(MeshMiteredOffset.DiagClipped, r => r.at.Distance(p))) { if (nc++ >= 3) break; sb.Append($" near-clipped({at.Distance(p) / d:G3}d) {why}"); }
            return sb.ToString();
        }

        static Vector3d Raw(int t) { Index3i f = stage.Tris[t]; return (stage.Verts[f.b] - stage.Verts[f.a]).Cross(stage.Verts[f.c] - stage.Verts[f.a]).Normalized; }

        /// <summary> starts a new list of rejected offset pieces (process-wide) and returns it </summary>
        public static System.Collections.Generic.List<(Vector3d at, string why)> LogRejectedPieces() { return MeshMiteredOffset.DiagRejected = new System.Collections.Generic.List<(Vector3d at, string why)>(); }

        /// <summary> sets <c>CanonicalInputOrderEnabled</c> (#2764): the work mesh is renumbered by coordinates before anything is built </summary>
        public static void SetCanonicalInputOrder(MeshMiteredOffset op, bool enabled) { op.CanonicalInputOrderEnabled = enabled; }

        /// <summary> the number of corners the last Compute() cut back by tighter edge planes (#2363) </summary>
        public static int CutBackCornerCount(MeshMiteredOffset op) { return op.CutBackCornerCount; }

        /// <summary> sets the #2363 probe switches (process-wide, default off; for one-case-per-process tools): the wedge apex shift for a wedge with one shifted face, and the corner polyhedron clipped in the absolute frame </summary>
        public static void SetProbeSwitches(bool wedgeApexShift, bool cornerAbsoluteFrame)
        {
            MeshMiteredOffset.WedgeApexShiftConsistentEnabled = wedgeApexShift;
            MeshMiteredOffset.CornerAbsoluteFrameEnabled = cornerAbsoluteFrame;
        }
    }
}
