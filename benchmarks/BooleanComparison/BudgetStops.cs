using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

// The rounding budget on fan caps (#2378, #2380, #1630 O3c): per boolean, why the rounding stopped (the pair-test budget or the
// evaluation limit), the pair tests it counted against the exact tests the evaluations made, and whether the result is clean;
// with the filter of the added triangles' pairs (O3c) off and on, at the default budget and with the budget raised. Since #2380
// (b2) the budget counts the exact tests made (plus the box neighbours / 16), so the filter lowers the count: where neither run
// stops, the results, evaluations and clean flags must be equal; where the run without the filter stops, the one with it must
// stop no earlier and leave no more defects (the mode fails otherwise).
// The star-filtered pairs count the neighbours the star filter (O3a) took. Since O3b step 1 (#2412) the hub contraction lists
// only the star triangles the filter may not take, so the ones it leaves out are counted in their own column.
//   dotnet run --project benchmarks/BooleanComparison -c Release -- budget-stops [slices,...] [raised budget]
static class BudgetStops
{
    // the next double above a positive x, by its bits (Math.BitIncrement is not in net48)
    static double NextUp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1);

    static DMesh3 ShiftX(DMesh3 a, Func<double, double> step)
    {
        var b = new DMesh3(a);
        foreach (int vid in b.VertexIndices()) {
            Vector3d v = b.GetVertex(vid);
            v.x += step(v.x);
            b.SetVertex(vid, v);
        }
        return b;
    }

    static DMesh3 Blob(Vector3d c, int edgeVertices)
    {
        DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = edgeVertices, Radius = 1 }.Generate().MakeDMesh();
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v).Normalized;
            double s = 1 + 0.2 * Math.Sin(5 * p.x + 0.3) * Math.Sin(6 * p.y + 0.7) * Math.Sin(7 * p.z + 1.1);
            m.SetVertex(v, c + p * s);
        }
        return m;
    }

    static string Hash(DMesh3 m)
    {
        ulong h = 1469598103934665603UL;
        void Mix(long v) { h = (h ^ (ulong)v) * 1099511628211UL; }
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            Mix(v); Mix(BitConverter.DoubleToInt64Bits(p.x)); Mix(BitConverter.DoubleToInt64Bits(p.y)); Mix(BitConverter.DoubleToInt64Bits(p.z));
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i x = m.GetTriangle(t);
            Mix(t); Mix(x.a); Mix(x.b); Mix(x.c);
        }
        return h.ToString("X16");
    }

    public static int Run(string[] args)
    {
        int[] slices = args.Length > 0 ? args[0].Split(',').Select(int.Parse).ToArray() : new[] { 1920, 2400, 2880, 3840 };
        long raised = args.Length > 1 ? long.Parse(args[1]) : 100000000;
        var cases = new List<(string name, DMesh3 a, DMesh3 b)>();
        foreach (int n in slices) {
            DMesh3 a = new CappedCylinderGenerator { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = n }.Generate().MakeDMesh();
            double maxAbs = a.Vertices().Max(v => Math.Abs(v.x));
            double step = 2 * (NextUp(maxAbs) - maxAbs);
            cases.Add(($"cylinder {n}, 2-ulp shift", a, ShiftX(a, x => step)));
        }
        DMesh3 blob = Blob(Vector3d.Zero, 48);
        cases.Add(("blob 48, 2-ulp shift", blob, ShiftX(blob, x => 2 * (NextUp(Math.Abs(x) + 1) - (Math.Abs(x) + 1)))));
        cases.Add(("two blobs 64 that cross", Blob(Vector3d.Zero, 64), Blob(new Vector3d(0.7, 0.1, 0.05), 64)));
        int failed = 0;
        Console.WriteLine("| case | budget | O3c | stopped by | clean | result triangles | evaluations / limit | pair tests counted | exact pair tests made (old loop / added pairs) | star-filtered pairs (new side / added pairs) | hub batch: star triangles left out | rounding ms |");
        Console.WriteLine("|---|---:|---|---|---|---:|---:|---:|---:|---:|---:|---:|");
        foreach (var (name, a, b) in cases)
            foreach (long budget in new[] { 5000000L, raised }) {
              string refKey = null;
              bool refStopped = false;
              long refEvaluations = 0, refDefects = 0;
              foreach (bool on in new[] { false, true }) {
                MeshRoundingRepair.NoAddedStarOnThisThread = on == false;
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { RoundingMaxPairTests = budget, RoundingLeftoverCure = false };      // (the rounding alone)
                bool ok = op.Compute();
                MeshRoundingRepair.NoAddedStarOnThisThread = false;
                if (ok == false) { Console.WriteLine($"| {name} | {budget} | failed: {op.Error} |"); continue; }
                MeshRoundingRepair r = op.Rounding;
                long ms;
                op.PhaseMilliseconds.TryGetValue("rounding", out ms);
                string stop = r.EvaluationLimitReached == false ? "-" : r.StoppedByPairTests ? "pair tests" : "evaluations";
                string key = $"{op.Result.TriangleCount} {r.Evaluations} {op.RoundingClean} {Hash(op.Result)}";
                long defects = r.RemainingIntersections + r.RemainingDegenerate + r.RemainingFalseContacts;
                if (refKey == null) {
                    refKey = key; refStopped = r.EvaluationLimitReached; refEvaluations = r.Evaluations; refDefects = defects;
                } else if (refStopped == false && (r.EvaluationLimitReached || key != refKey)) {
                    failed++; Console.WriteLine($"{name}: O3c DIFFERS ({refKey} / {key})");
                } else if (refStopped && (r.Evaluations < refEvaluations || defects > refDefects)) {
                    failed++; Console.WriteLine($"{name}: O3c STOPS EARLIER OR LESS CLEAN ({refEvaluations} evaluations, {refDefects} defects / {r.Evaluations}, {defects})");
                }
                Console.WriteLine($"| {name} | {budget:N0} | {(on ? "on" : "off")} | {stop} | {(op.RoundingClean ? "yes" : "no")} | {op.Result.TriangleCount:N0} | {r.Evaluations:N0} / {r.MaxEvaluations:N0} | {r.PairTests:N0} | {r.ExactPairTests:N0} ({r.ExactPairTestsOld:N0} / {r.ExactPairTestsAdded:N0}) | {r.StarSkippedPairs:N0} / {r.StarSkippedAddedPairs:N0} | {r.HubBatchSkippedStar:N0} | {ms} |");
              }
            }
        return failed == 0 ? 0 : 1;
    }
}
