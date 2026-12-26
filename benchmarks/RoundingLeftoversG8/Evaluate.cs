using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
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
                    if (on.Contains("time")) {
                        // once more, now that the code is compiled: time, work, and the same mesh
                        HybridCurePrototype.SearchWork = 0; var again = HybridCurePrototype.SeamCure(o.Repair);
                        RunOutcome warm = Generators.Execute(spec, thingiDir: dir);
                        Say(spec, "time", $"cure_ms={again.TotalMs:F0} edits_ms={again.EditMs:F0} moves_ms={again.MoveMs:F0} gate_ms={again.GateMs:F0} evals={again.MoveEvals} work={HybridCurePrototype.SearchWork} same={(HybridCurePrototype.Hash(again) == HybridCurePrototype.Hash(r) ? 1 : 0)} boolean_ms={warm.BooleanWithRepairMs:F0}");
                    }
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
                if (on.Contains("lib")) {
                    // the library's own option
                    Generators.BeforeCompute = b => b.RoundingLeftoverCure = true;
                    RunOutcome q = Generators.Execute(spec, thingiDir: dir); Generators.BeforeCompute = null;
                    Say(spec, "lib", q.Repair == null ? "none " + q.Note : $"{State(q)} boolean_ms={q.BooleanWithRepairMs:F0} sample_moves={q.Repair.JointSampleMoves} {q.Repair.NotCleanReason}");
                    if (q.IsClean && save != null) HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_lib.txt"), RepairSnapshot.Extract(o.Repair), q.Repair.Mesh, o.RawBeforeRepair, Ids(q.Repair));
                }
                foreach (var (arm, share, charge) in new[] { ("split", 10, 0), ("charge", 0, 2), ("new", 10, 2) })
                    if (on.Contains(arm)) {
                        // the same option: with a share of the remaining work per round for the first search, and with the work of refused proposals counted
                        void set(string name, int value) { typeof(MeshRoundingRepair).GetField(name, BindingFlags.NonPublic | BindingFlags.Static).SetValue(null, value); }
                        Generators.BeforeCompute = b => b.RoundingLeftoverCure = true;
                        set("OpenEdgeSampleShare", share); set("OpenEdgeProposalCharge", charge);
                        RunOutcome q = Generators.Execute(spec, thingiDir: dir); Generators.BeforeCompute = null;
                        set("OpenEdgeSampleShare", 0); set("OpenEdgeProposalCharge", 0);
                        Say(spec, arm, q.Repair == null ? "none " + q.Note : $"{State(q)} boolean_ms={q.BooleanWithRepairMs:F0} sample_moves={q.Repair.JointSampleMoves} {q.Repair.NotCleanReason}");
                        if (q.IsClean && save != null) HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_" + arm + ".txt"), RepairSnapshot.Extract(o.Repair), q.Repair.Mesh, o.RawBeforeRepair, Ids(q.Repair));
                    }
                if (on.Contains("both")) {
                    // the retries first, then the cure on what they leave
                    Generators.BeforeCompute = b => b.RoundingRetryOrders = 3;
                    RunOutcome q = Generators.Execute(spec, thingiDir: dir); Generators.BeforeCompute = null;
                    if (q.Repair != null && !q.IsClean) {
                        var c = HybridCurePrototype.SeamCure(q.Repair);
                        Say(spec, "both", $"{(c.Cured ? "CURED" : "no")} after {State(q)} boolean_ms={q.BooleanWithRepairMs:F0} cure_ms={c.TotalMs:F0}");
                        if (c.Cured && save != null) HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_both.txt"), c.Before, c.Mesh, o.RawBeforeRepair, v => 1000000000 + c.After.PointIdF(v));
                    } else Say(spec, "both", $"retry alone {State(q)} boolean_ms={q.BooleanWithRepairMs:F0}");
                }
                if (on.Contains("next")) {
                    // what the leftover does to the next step of a user: the marked result, and the cured one, cut in half by a box
                    Say(spec, "next_uncured", Next(o.BoolOp.Result));
                    if (r != null && r.Cured) Say(spec, "next_cured", Next(r.Mesh));
                }
            }
            return 0;
        }

        static Func<int, int> Ids(MeshRoundingRepair r) { var s = RepairSnapshot.Extract(r); return v => 1000000000 + s.PointIdF(v); }

        static void Say(CaseSpec spec, string arm, string text) { Console.WriteLine($"EVAL\t{spec.Id}\t{arm}\t{text}"); Console.Out.Flush(); }

        static string State(RunOutcome o) => $"{(o.IsClean ? "clean" : o.HasGeometricDefect ? "leftover" : "marked")} I={o.Intersections} D={o.Degenerate} FC={o.FalseContacts} CC={o.CrossedContacts} T={o.FullTriangles}";

        static string Next(DMesh3 m)
        {
            AxisAlignedBox3d b = m.CachedBounds; Vector3d c = b.Center, e = 0.6 * b.Diagonal; int k = e.x >= e.y && e.x >= e.z ? 0 : e.y >= e.z ? 1 : 2;
            Vector3d lo = c - e, hi = c + e; hi[k] = c[k] + 0.0173 * e[k];
            var box = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(lo, hi)), NoSharedVertices = false }.Generate().MakeDMesh();
            using var cts = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(120));
            var op = new ExactMeshBoolean(new DMesh3(m, true), box, Ops.Intersection) { RoundingConflictSearch = true, AllowOpenMeshes = true, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority, Cancellation = cts.Token };
            var sw = Stopwatch.StartNew(); try { op.Compute(); } catch (OperationCanceledException) { return "timeout"; }
            MeshRoundingRepair r = op.Rounding; if (r == null) return "none " + op.Status;
            string state = r.IsClean ? "clean" : r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts > 0 ? "leftover" : "marked";
            return $"{state} status={op.Status} I={r.RemainingIntersections} D={r.RemainingDegenerate} FC={r.RemainingFalseContacts} T={r.Mesh.TriangleCount} area={MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).y:R} ms={sw.ElapsedMilliseconds}";
        }
    }
}
