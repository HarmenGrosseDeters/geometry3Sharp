using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> Public access to the internal diagnostic hooks of <see cref="MeshMiteredOffset"/> for tools that reference the test project (benchmarks/MeshMiteredOffsetThingi). </summary>
    public static class MiteredOffsetHooks
    {
        /// <summary> sets <c>VerifyHook</c>: called with the boolean's result, the input and the distance (work frame) just before the result distances are verified </summary>
        /// <summary> diagnostic for the benchmark driver (#2763): every repair Apply starts with this pair-test budget (0: off) </summary>
        /// <summary> diagnostic (#2641): repair edit order variant, 0 = off </summary>
        public static void SetProbeVariant(int v) { /* retired: the retry ladder is the library option RepairRetryOrders since PR 3007 */ }

        public static void SetProbeBudget(long maxPairTests) { /* retired probe seam (the library budget law is final since PR 2923) */ }

        /// <summary> diagnostic for the benchmark driver (#2641): factor on the boolean's rounding drift bound (1 = off)</summary>
        public static void SetProbeBoundFactor(double f) { /* retired probe seam (bound-factor probe stopped, #2641) */ }

        /// <summary> diagnostic for the benchmark driver (#2763): one line per Apply of the rounding repair, until the hook is cleared with null </summary>
        public static void SetRepairLog(Action<string> log)
        {
            if (log == null) return;
            Action<MeshRoundingRepair> unused = r => log($"budget={r.PairBudget} pair_tests={r.PairTests} by_pair_tests={r.StoppedByPairTests} evals={r.Evaluations}/{r.MaxEvaluations} limit={r.EvaluationLimitReached} init_deg={r.InitialDegenerate} init_int={r.InitialIntersections} rem_deg={r.RemainingDegenerate} rem_int={r.RemainingIntersections} tris={r.Mesh.TriangleCount} comps={System.Linq.Enumerable.Count(MeshRoundingRepair.connected_components(r.Mesh))}");
        }

        public static void SetVerifyHook(MeshMiteredOffset op, Action<DMesh3, DMesh3, double> hook) { op.VerifyHook = hook; }

        /// <summary> sets <c>CanonicalInputOrderEnabled</c> (#2764): the work mesh is renumbered by coordinates before anything is built </summary>
        public static void SetCanonicalInputOrder(MeshMiteredOffset op, bool enabled) { op.CanonicalInputOrderEnabled = enabled; }

        /// <summary> sets the #2363 probe switches (process-wide, default off; for one-case-per-process tools): the wedge apex shift for a wedge with one shifted face, and the corner polyhedron clipped in the absolute frame </summary>
        public static void SetProbeSwitches(bool wedgeApexShift, bool cornerAbsoluteFrame)
        {
            MeshMiteredOffset.WedgeApexShiftConsistentEnabled = wedgeApexShift;
            MeshMiteredOffset.CornerAbsoluteFrameEnabled = cornerAbsoluteFrame;
        }

        /// <summary> Order-independent fingerprints of the stages of one run (#2764, cause analysis of the order-dependent refusals): the patch partition, the canonical patch normals, the plane flags and spread, the pieces handed to the boolean, with the counts. No coordinates leave the process, only hashes of them. </summary>
        public sealed class StageProbe
        {
            public string Partition = "-", Normals = "-", PlaneFlags = "-", Pieces = "-";
            public int Patches, ActivePatches, PieceTriangles;
            /// <summary> the input in the work frame and the patch data of the last run (for the location diagnostics of a refusal) </summary>
            public DMesh3 WorkMesh; public int[] TriPatch; public Func<int, bool> PatchActive; public Func<int, double> PatchSpread; public Dictionary<int, int> PatchSize = new Dictionary<int, int>();
            static string K(Vector3d p) => BitConverter.DoubleToInt64Bits(p.x).ToString("X") + "," + BitConverter.DoubleToInt64Bits(p.y).ToString("X") + "," + BitConverter.DoubleToInt64Bits(p.z).ToString("X");
            static string TK(Vector3d[] v, Index3i f) { var a = new[] { K(v[f.a]), K(v[f.b]), K(v[f.c]) }; Array.Sort(a, StringComparer.Ordinal); return string.Join("|", a); }
            static string PK(DMesh3 m, Index3i f) { var a = new[] { K(m.GetVertex(f.a)), K(m.GetVertex(f.b)), K(m.GetVertex(f.c)) }; Array.Sort(a, StringComparer.Ordinal); return string.Join("|", a); }
            static string H(string s) { ulong h = 1469598103934665603UL; foreach (char c in s) { h ^= c; h *= 1099511628211UL; } return h.ToString("X16"); }

            public static StageProbe Attach(MeshMiteredOffset op)
            {
                var pr = new StageProbe();
                op.PatchStageHook = info => {
                    var groups = new Dictionary<int, List<int>>();
                    for (int t = 0; t < info.Tris.Count; ++t)
                        if (info.Valid[t] && info.PatchId[t] >= 0) { if (!groups.TryGetValue(info.PatchId[t], out var l)) groups[info.PatchId[t]] = l = new List<int>(); l.Add(t); }
                    var parts = new List<string>(); var norms = new List<string>(); var pls = new List<string>();
                    int active = 0;
                    foreach (var kv in groups) {
                        var keys = kv.Value.Select(t => TK(info.Verts, info.Tris[t])).OrderBy(x => x, StringComparer.Ordinal).ToList();
                        string pk = string.Join(";", keys);
                        parts.Add(pk);
                        norms.Add(H(pk) + ":" + K(info.Normal[kv.Value[0]]));
                        bool act = info.Active(kv.Key);
                        if (act) ++active;
                        pls.Add(H(pk) + ":" + act + ":" + BitConverter.DoubleToInt64Bits(info.Spread(kv.Key)).ToString("X"));
                    }
                    pr.Patches = groups.Count; pr.ActivePatches = active;
                    pr.TriPatch = (int[])info.PatchId.Clone(); pr.PatchActive = info.Active; pr.PatchSpread = info.Spread;
                    foreach (var kv in groups) pr.PatchSize[kv.Key] = kv.Value.Count;
                    pr.Partition = H(string.Join("#", parts.OrderBy(x => x, StringComparer.Ordinal)));
                    pr.Normals = H(string.Join("#", norms.OrderBy(x => x, StringComparer.Ordinal)));
                    pr.PlaneFlags = H(string.Join("#", pls.OrderBy(x => x, StringComparer.Ordinal)));
                };
                op.PiecesStageHook = (wm, comb) => {
                    pr.PieceTriangles = comb.TriangleCount; pr.WorkMesh = wm;
                    pr.Pieces = H(string.Join(";", comb.TriangleIndices().Select(t => PK(comb, comb.GetTriangle(t))).OrderBy(x => x, StringComparer.Ordinal)));
                };
                return pr;
            }
        }

        /// <summary> counters of a finished run for the diagnostic rows: pieces handed to the boolean, whether the convex-inset fast path fell back, the small-offset and thin-sliver reruns </summary>
        public static (long pieces, bool convexFellBack, int smallRuns, int thinRuns) RunCounters(MeshMiteredOffset op)
            => (op.BooleanPieces, op.ConvexInsetFellBack, op.SmallOffsetFallbackRuns, op.AcceptThinRuns);
    }
}
