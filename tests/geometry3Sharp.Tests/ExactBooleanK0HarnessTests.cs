using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// K0 differential harness (root-cause plan class K0, #3165 / #3166): random unwelded touching boxes against a box coplanar with their
    /// faces, under all three operations, both operand orders, both arrangement paths, SafeRounding on and off and the exact similarities.
    /// Each run must succeed, be closed and clean, and have the volume the cell-count oracle gives; the two paths and the two orders must agree.
    /// A failure lists the case seed, so it can be replayed with <see cref="BooleanK0Cases.Make"/>.
    /// </summary>
    public class ExactBooleanK0HarnessTests
    {
        const double VolumeTol = 1e-9;

        static string Run(BooleanK0Case c, int op, bool swap, bool linear, bool safe, double scale, out double volume)
        {
            DMesh3 a = Scaled(c.A, scale), b = Scaled(c.B, scale);
            var o = (ExactMeshBoolean.Operations)op;
            var bo = swap ? new ExactMeshBoolean(b, a, o) : new ExactMeshBoolean(a, b, o);
            bo.ArrangementLinearCoplanarPairs = linear; bo.SafeRounding = safe; bo.SimplifyFlatRegions = false;
            bo.Compute();
            volume = double.NaN;
            if (bo.Status != ExactMeshBoolean.BooleanStatus.Success) return "status " + bo.Status;
            volume = BooleanOracle.Volume(bo.Result) / (scale * scale * scale);
            if (bo.Result.TriangleCount == 0) return c.HasPrism || c.ExpectedVolume(op) == 0 ? "" : "empty result";
            // (where the solid legitimately touches itself along an edge or at a corner NotCleanReason reports self-intersections: only the
            // balance of the oriented edges is checked then, which the T-junction defects of #3165 and #3166 break)
            return c.HasPrism || c.ExpectedNonManifold(op) ? Unbalanced(bo.Result) : MeshRobustRepair.NotCleanReason(bo.Result, true);
        }

        /// <summary> "" when every directed edge a-b has as many triangles on b-a (closed, consistently oriented, non-manifold edges allowed) </summary>
        static string Unbalanced(DMesh3 m)
        {
            var count = new Dictionary<(int, int), int>();
            void Add(int a, int b, int d) { count.TryGetValue((a, b), out int n); count[(a, b)] = n + d; }
            foreach (int t in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(t);
                for (int i = 0; i < 3; i++) { int a = f[i], b = f[(i + 1) % 3]; if (a < b) Add(a, b, 1); else Add(b, a, -1); }
            }
            int bad = count.Values.Count(n => n != 0);
            return bad == 0 ? "" : bad + " unbalanced edges";
        }

        static DMesh3 Scaled(DMesh3 m, double s)
        {
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) r.SetVertex(v, r.GetVertex(v) * s);
            return r;
        }

        /// <summary> the failures of one case over the whole matrix (empty: all fine); swap and order only for ops where the result is symmetric </summary>
        public static List<string> Check(BooleanK0Case c)
        {
            var f = new List<string>();
            foreach (int op in new[] { 0, 1, 2 })
                foreach (bool swap in new[] { false, true }) {
                    if (swap && op == 2) continue;      // A - B is not symmetric
                    foreach (bool linear in new[] { true, false })
                        foreach (bool safe in new[] { false, true })
                            foreach (double scale in new[] { 1.0, 0.25 }) {
                                if (scale != 1.0 && safe) continue;
                                string why = Run(c, op, swap, linear, safe, scale, out double vol);
                                string tag = $"{c} op{op} swap={swap} linear={linear} safe={safe} scale={scale}";
                                if (why != "") f.Add(tag + ": " + why);
                                else if (!c.HasPrism && Math.Abs(vol - c.ExpectedVolume(op)) > VolumeTol) f.Add(tag + $": volume {vol} expected {c.ExpectedVolume(op)}");
                            }
                }
            return f;
        }

        [Theory]
        [InlineData(0, 20)]
        [InlineData(20, 20)]
        [InlineData(40, 20)]
        [InlineData(60, 20)]
        public void Cases_AreCleanAndHaveTheOracleVolume(int first, int count)
        {
            var failures = new List<string>();
            for (int s = first; s < first + count; s++) failures.AddRange(Check(BooleanK0Cases.Make(s)));
            Assert.True(failures.Count == 0, failures.Count + " failures:\n" + string.Join("\n", failures.Take(25)));
        }

        /// <summary>
        /// seeds a sweep found unclean on the library before #3179 (1505: legacy path only, a third triangle on a flat edge; 4660 and 18757: the same
        /// defect on the default path and in other operations): they must stay clean
        /// </summary>
        [Theory]
        [InlineData(1505)]
        [InlineData(4660)]
        [InlineData(18757)]
        public void SweepFindings_StayClean(int seed)
        {
            var failures = Check(BooleanK0Cases.Make(seed));
            Assert.True(failures.Count == 0, string.Join("\n", failures));
        }

        /// <summary> a wider sweep on demand (not in CI): G3_K0_SEEDS="first,count" runs those seeds; reports the failures per seed </summary>
        [Fact]
        public void Sweep_FromEnvironment()
        {
            string spec = Environment.GetEnvironmentVariable("G3_K0_SEEDS");
            if (string.IsNullOrEmpty(spec)) return;
            string[] p = spec.Split(',');
            int first = int.Parse(p[0]), count = int.Parse(p[1]);
            var failures = new List<string>();
            for (int s = first; s < first + count; s++) failures.AddRange(Check(BooleanK0Cases.Make(s)));
            var seeds = failures.Select(x => x.Substring(0, x.IndexOf(' '))).Distinct().ToList();
            Assert.True(failures.Count == 0, failures.Count + " failures in " + seeds.Count + " of " + count + " seeds: " + string.Join(" ", seeds.Take(40)) + "\n" + string.Join("\n", failures.Take(15)));
        }

        /// <summary> the case generator itself: the input boxes are closed solids per part and the oracle volume of the union is positive </summary>
        [Fact]
        public void Generator_MakesValidInputs()
        {
            for (int s = 0; s < 60; s++) {
                var c = BooleanK0Cases.Make(s);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(c.B, true));
                Assert.True(c.ExpectedVolume(0) > 0 || c.HasPrism);
            }
        }
    }
}
