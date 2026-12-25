using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;
using Ops = g3.ExactMeshBoolean.Operations;

namespace RoundingLeftoversG8
{
    /// <summary>Step 4 of the real-leftover study (#3913): one real leftover, all arms. Rows hold counts, times and hashes, no geometry.</summary>
    public static class Evaluate
    {
        /// <summary>evaluate --specs f --thingi-dir d --only id --save dir [--arms cure,retry3,next,false]. Files for the separate audit go to --save.</summary>
        public static int Run(string[] args)
        {
            string specs = null, dir = null, only = null, save = null, arms = "cure,retry3,next";
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--specs") specs = args[++i];
                else if (args[i] == "--thingi-dir") dir = args[++i];
                else if (args[i] == "--only") only = args[++i];
                else if (args[i] == "--save") save = args[++i];
                else if (args[i] == "--arms") arms = args[++i];
            }
            var on = new HashSet<string>(arms.Split(',')); Generators.RealTimeoutSeconds = 300;
            foreach (var (_, spec) in PrototypeBenchmarks.LoadSpecs(specs, null, only)) {
                Generators.BeforeCompute = null;
                RunOutcome o = Generators.Execute(spec, thingiDir: dir, computeRaw: save != null);
                if (o.Repair == null) { Say(spec, "base", "none " + o.Note); continue; }
                Say(spec, "base", $"{State(o)} repair_ms={o.EstimatedRepairMs:F0} boolean_ms={o.BooleanWithRepairMs:F0} closed={(o.Repair.Mesh.IsClosed() ? 1 : 0)}");
                if (!o.HasGeometricDefect) continue;
                SeamCureResult r = null;
                if (on.Contains("cure")) {
                    r = HybridCurePrototype.SeamCure(o.Repair);
                    Say(spec, "cure", $"{(r.Cured ? "CURED" : "no")} {r.Describe()}");
                    if (r.Cured && save != null) HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + ".txt"), r.Before, r.Mesh, o.RawBeforeRepair, v => 1000000000 + r.After.PointIdF(v));
                }
                if (on.Contains("false") && save != null && r != null && r.Cured) {
                    // the audit must refuse both: the result as the library left it, and the cure with one point moved by two limits
                    Func<int, int> id = v => 1000000000 + r.After.PointIdF(v);
                    HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_false1.txt"), r.Before, r.Before.OrigMesh, o.RawBeforeRepair);
                    var m = new DMesh3(r.Mesh, false); int far = m.VertexIndices().First(v => m.GetVtxEdgeCount(v) > 0); Vector3d p = m.GetVertex(far), n = m.GetTriNormal(m.VtxTrianglesItr(far).First());
                    foreach (int v in m.VertexIndices()) if (m.GetVertex(v) == p) m.SetVertex(v, p + 2 * r.Before.MaxLengthC.Max() * n);
                    HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_false2.txt"), r.Before, m, o.RawBeforeRepair, id);
                }
                if (on.Contains("retry3")) {
                    Generators.BeforeCompute = b => b.RoundingRetryOrders = 3;
                    RunOutcome q = Generators.Execute(spec, thingiDir: dir); Generators.BeforeCompute = null;
                    Say(spec, "retry3", q.Repair == null ? "none " + q.Note : $"{State(q)} boolean_ms={q.BooleanWithRepairMs:F0}");
                    if (q.IsClean && save != null) HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_retry3.txt"), RepairSnapshot.Extract(o.Repair), q.Repair.Mesh, o.RawBeforeRepair, Ids(q.Repair));
                }
                if (on.Contains("next")) {
                    // what the leftover does to the next step of a user: the marked result, and the cured one, cut in half by a box
                    Say(spec, "next_uncured", Next(o.BoolOp.Result)); DMesh3 n0 = nextMesh;
                    if (r != null && r.Cured) { Say(spec, "next_cured", Next(r.Mesh)); Say(spec, "next_missing", Missing(n0, nextMesh, r.Before.MaxLengthC.Max())); }
                }
            }
            return 0;
        }

        static Func<int, int> Ids(MeshRoundingRepair r) { var s = RepairSnapshot.Extract(r); return v => 1000000000 + s.PointIdF(v); }

        static void Say(CaseSpec spec, string arm, string text) { Console.WriteLine($"EVAL\t{spec.Id}\t{arm}\t{text}"); Console.Out.Flush(); }

        static string State(RunOutcome o) => $"{(o.IsClean ? "clean" : o.HasGeometricDefect ? "leftover" : "marked")} I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} T={o.FullTriangles}";

        static DMesh3 nextMesh;
        // Review: the surface that the cut of the cured mesh has and that of the uncured mesh lacks (farther than 2 limits): does it lie wall on wall, facing each other, so that it bounds no volume?
        static string Missing(DMesh3 a, DMesh3 b, double lim)
        {
            if (a == null || b == null) return "none";
            var ta = new DMeshAABBTree3(a, true); var tb = new DMeshAABBTree3(b, true); double lost = 0, paired = 0, other = 0, gap = 0; int n = 0;
            const int G = 6;
            foreach (int t in b.TriangleIndices()) {
                var g = new Triangle3d(); b.GetTriVertices(t, ref g.V0, ref g.V1, ref g.V2); double part = b.GetTriArea(t) / (G * G); Vector3d nt = b.GetTriNormal(t);
                for (int i = 0; i < G; ++i) for (int j = 0; j < 2 * (G - i) - 1; ++j) {
                    double u = (i + (j % 2 == 0 ? 1 : 2) / 3.0) / G, v = (j / 2 + (j % 2 == 0 ? 1 : 2) / 3.0) / G; Vector3d p = (1 - u - v) * g.V0 + u * g.V1 + v * g.V2;
                    int na = ta.FindNearestTriangle(p); double da = Math.Sqrt(MeshQueries.TriangleDistance(a, na, p).DistanceSquared); if (da <= 2 * lim) continue;
                    lost += part; ++n; tb.TriangleFilterF = q => q != t && b.GetTriNormal(q).Dot(nt) < -.99; int w = tb.FindNearestTriangle(p); double dw = w < 0 ? double.MaxValue : Math.Sqrt(MeshQueries.TriangleDistance(b, w, p).DistanceSquared);
                    if (dw <= 2 * lim) { paired += part; gap = Math.Max(gap, dw); } else other += part;
                }
            }
            return $"closed {a.IsClosed()} {b.IsClosed()} limit {lim:G4} missing area {lost:G6} at {n} points, of it wall on wall {paired:G6} (gap at most {gap / lim:G3} limits), single {other:G6}; volume uncured {MeshMeasurements.VolumeArea(a, a.TriangleIndices(), a.GetVertex).x:G12} cured {MeshMeasurements.VolumeArea(b, b.TriangleIndices(), b.GetVertex).x:G12}";
        }
        static string Next(DMesh3 m)
        {
            AxisAlignedBox3d b = m.CachedBounds; Vector3d c = b.Center, e = 0.6 * b.Diagonal; int k = e.x >= e.y && e.x >= e.z ? 0 : e.y >= e.z ? 1 : 2;
            Vector3d lo = c - e, hi = c + e; hi[k] = c[k] + 0.0173 * e[k];
            var box = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(lo, hi)), NoSharedVertices = false }.Generate().MakeDMesh();
            using var cts = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(120));
            var op = new ExactMeshBoolean(new DMesh3(m, true), box, Ops.Intersection) { RoundingConflictSearch = true, AllowOpenMeshes = true, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority, Cancellation = cts.Token };
            var sw = Stopwatch.StartNew(); try { op.Compute(); } catch (OperationCanceledException) { return "timeout"; }
            nextMesh = op.Result; MeshRoundingRepair r = op.Rounding; if (r == null) return "none " + op.Status;
            string state = r.IsClean ? "clean" : r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts > 0 ? "leftover" : "marked";
            return $"{state} status={op.Status} I={r.RemainingIntersections} D={r.RemainingDegenerate} FC={r.RemainingFalseContacts} T={r.Mesh.TriangleCount} area={MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).y:R} volume={MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x:G9} turned={op.ReorientedTriangles} ms={sw.ElapsedMilliseconds}";
        }
    }
}
