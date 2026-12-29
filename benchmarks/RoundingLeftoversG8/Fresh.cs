using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;

namespace RoundingLeftoversG8
{
    // #4491: fresh models, the option off against on at two work limits. fresh dir id other out: seven booleans of a model, one FRESH row each (counts and times)
    static class Fresh
    {
        public static int Run(string[] a)
        {
            string dir = a[0], id = a[1], other = a[2], save = a[3]; bool once = a.Length > 4 && a[4] == "once", two = once || a.Length > 4 && a[4] == "two"; int number = 0; Generators.RealTimeoutSeconds = 60; MeshRoundingRepair.Short = two; MeshRoundingRepair.Last = 10;   // (the canaries as before)
            Func<CaseSpec, double, bool, RunOutcome> run = (spec, limit, raw) => {
                Generators.BeforeCompute = b => { b.RoundingConflictSearch = null; b.Orientation = ExactMeshBoolean.OrientationModes.Refuse; if (limit > 0) { b.RoundingLeftoverCure = true; b.RoundingLeftoverCureMaxPairTests = (long)(1e6 * limit); } };
                return Generators.Execute(spec, thingiDir: dir, computeRaw: raw);
            };
            // (the code is compiled by these: else the first boolean, always the one without the option, would look slower)
            foreach (var (seed, copies, small, far) in new[] { (16, 1, 2e-4, 0.0), (32, 1, 2e-4, 0.0), (6, 4, 1e-6, 1e3), (18, 4, 1e-6, 0.0) })
                foreach (bool on in new[] { false, true }) {
                    DMesh3[] ab = Bars.Sheets(seed, copies, small, far); new ExactMeshBoolean(ab[0], ab[1], ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true, RoundingLeftoverCure = on }.Compute();
                }
            // (once: off and 1 million, one time each. two: only off and 1 million, each twice in the order a b b a, a changing from boolean to boolean; the shorter time counts. The first column is then the cure at 300,000, and for leftovers the middle one as in PR 4673, with the searches of single vertices first, the last one without them)
            Func<RunOutcome, RunOutcome, RunOutcome> shorter = (x, y) => { x.BooleanWithRepairMs = Math.Min(x.BooleanWithRepairMs, y.BooleanWithRepairMs); return x; };
            Func<string, int> faces = m => m == "-" ? 0 : Generators.LoadMesh(Directory.GetFiles(dir, m + ".*").First()).TriangleCount; int own = faces(id), others = faces(other);
            foreach (CaseSpec spec in Step2Collect.Specs(id, other == "-" ? null : other, false)) {
                Faces = Math.Max(own, spec.Family == "thingi_pair" ? others : 0);
                RunOutcome off2 = null, on2 = null;
                if (once) on2 = run(spec, 1, false);
                else if (two) {
                    bool onFirst = number++ % 2 == 1; double p = onFirst ? 0.3 : 0, q = 0.3 - p;
                    RunOutcome a1 = run(spec, p, false), b1 = a1.Repair == null ? a1 : run(spec, q, false), b2 = a1.Repair == null ? a1 : run(spec, q, false), a2 = a1.Repair == null ? a1 : run(spec, p, false);
                    RunOutcome x = shorter(a1, a2), y = shorter(b1, b2); off2 = onFirst ? y : x; on2 = onFirst ? x : y;
                }
                RunOutcome off = off2 ?? run(spec, 0, false);
                if (off.Repair == null) { Say(spec, "none", off, off, off, off, "", off.BoolOp == null ? off.Note : off.BoolOp.Status.ToString()); continue; }
                RunOutcome low = on2 ?? run(spec, 3, false), high = off.IsClean || once ? low : two ? Before(() => shorter(run(spec, 0.3, false), run(spec, 0.3, false))) : run(spec, 12.5, false), one = off.IsClean || once ? low : two ? First(() => shorter(run(spec, 0.3, false), run(spec, 0.3, false))) : run(spec, 1, false);   // (1 million: an extra arm of the second half)
                string note = low.Repair == null || high.Repair == null || one.Repair == null ? "NO RESULT WITH THE OPTION" : off.IsClean ? (Same(off.BoolOp.Result, low.BoolOp.Result) ? "same" : "CHANGED") : "";
                Say(spec, off.IsClean ? "clean" : off.HasGeometricDefect ? "leftover" : "marked", off, low, high, one, note, off.BoolOp.Status.ToString());
                if (off.IsClean) continue;
                if (two && low.Repair != null && high.Repair != null) { DMesh3 raw = run(spec, 0, true).RawBeforeRepair; Console.WriteLine($"MOVE\t{spec.Id}\t{Move(off, low)}\t{Move(off, high)}\t{low.Repair.SmallerMoves}\t{low.Repair.SmallestMovePairTests}\t{Tests(low)}\t{Exact(raw, off)}\t{Exact(raw, low)}\t{Exact(raw, high)}\t{(one.Repair == null ? "-\t-\t-\t-\t-" : Move(off, one))}\t{(one.Repair == null ? "-" : Exact(raw, one))}"); }
                RunOutcome b = null;
                foreach (var (tag, on) in new[] { ("3", low), ("12.5", high), ("1", one) })
                    if (on.Repair != null && on.IsClean && (tag == "3" || (low.IsClean == false || Same(low.BoolOp.Result, on.BoolOp.Result) == false))) {     // (the same mesh is audited once)
                        b = b ?? run(spec, 0, true); var s = RepairSnapshot.Extract(on.Repair);
                        HybridCurePrototype.SaveForAudit(Path.Combine(save, spec.Id + "_" + tag + ".txt"), RepairSnapshot.Extract(b.Repair), on.Repair.Mesh, b.RawBeforeRepair, v => 1000000000 + s.PointIdF(v));
                    }
            }
            return 0;
        }

        static RunOutcome First(Func<RunOutcome> f) { MeshRoundingRepair.Last = 0; try { return f(); } finally { MeshRoundingRepair.Last = 10; } }

        // (the triangles of the larger model of a boolean)
        static int Faces;

        // the cure as in PR 4673
        static RunOutcome Before(Func<RunOutcome> f) { MeshRoundingRepair.Short = false; try { return f(); } finally { MeshRoundingRepair.Short = true; } }

        // the largest move of a point against the result without the option, over the diagonal and over the bound; the mean over the moved vertices over the bound; the change of the volume over the diagonal's cube (about the centre of the box) and over the volume
        // (not by the numbers of the exact points: those differ from run to run on larger models. Both are within the bound of the exact point, a vertex farther off took a free number)
        static string Move(RunOutcome off, RunOutcome on)
        {
            DMesh3 x = off.BoolOp.Result, y = on.BoolOp.Result; if (x == null || y == null) return "-\t-\t-\t-\t-"; double most = 0, sum = 0, d = x.CachedBounds.DiagonalLength; int n = 0; Vector3d o = x.CachedBounds.Center;
            foreach (int v in x.VertexIndices()) if (y.IsVertex(v)) { double m = x.GetVertex(v).Distance(y.GetVertex(v)); if (m > 2 * on.Repair.MaxLength) continue; if (m > 0) n++; sum += m; most = Math.Max(most, m); }
            double a = Vol(x, o), b = Vol(y, o); return string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:G4}\t{1:G4}\t{2:G4}\t{3:G4}\t{4:G4}", most / d, most / on.Repair.MaxLength, sum / Math.Max(1, n) / on.Repair.MaxLength, Math.Abs(a - b) / (d * d * d), Math.Abs(a - b) / Math.Abs(a));
        }

        static double Vol(DMesh3 m, Vector3d o) { double q = 0; foreach (int t in m.TriangleIndices()) { Index3i c = m.GetTriangle(t); q += (m.GetVertex(c.a) - o).Dot((m.GetVertex(c.b) - o).Cross(m.GetVertex(c.c) - o)) / 6; } return q; }

        // the change of the volume against the exact result, whose points are only rounded, over the diagonal's cube
        static string Exact(DMesh3 raw, RunOutcome on)
        {
            if (raw == null) return "-"; Vector3d o = raw.CachedBounds.Center; double d = raw.CachedBounds.DiagonalLength;
            return (Math.Abs(Vol(raw, o) - Vol(on.BoolOp.Result, o)) / (d * d * d)).ToString("G4", System.Globalization.CultureInfo.InvariantCulture);
        }

        // (the work of the cure, also where its result was not taken)
        static long Tests(RunOutcome o) { long n = 0; o.BoolOp?.Counts.TryGetValue("rounding_leftover_pair_tests", out n); return n; }

        static string D(RunOutcome o) { return o.Repair == null ? "-" : $"{o.Intersections},{o.Degenerate},{o.FalseContacts},{o.CrossedContacts},{o.RemovedResolvable},{o.ScaleDisparity}"; }

        static void Say(CaseSpec spec, string state, RunOutcome off, RunOutcome low, RunOutcome high, RunOutcome mini, string note, string status)
        {
            Func<RunOutcome, string> one = o => $"{(o.IsClean ? 1 : 0)}\t{D(o)}\t{o.BooleanWithRepairMs:F0}\t{Tests(o)}";
            Console.WriteLine($"FRESH\t{spec.Id}\t{state}\t{off.FullTriangles}\t{(off.Repair != null && off.Repair.Mesh.IsClosed() ? 1 : 0)}\t{one(off)}\t{one(low)}\t{one(high)}\t{note}\t{status}\t{one(mini)}\t{Faces}"); Console.Out.Flush();
        }

        static bool Same(DMesh3 x, DMesh3 y)
        {
            if (x == null || y == null || x.MaxVertexID != y.MaxVertexID || x.MaxTriangleID != y.MaxTriangleID || x.VertexCount != y.VertexCount || x.TriangleCount != y.TriangleCount) return false;
            return x.VertexIndices().All(v => y.IsVertex(v) && x.GetVertex(v) == y.GetVertex(v)) && x.TriangleIndices().All(t => y.IsTriangle(t) && x.GetTriangle(t) == y.GetTriangle(t));
        }
    }
}
