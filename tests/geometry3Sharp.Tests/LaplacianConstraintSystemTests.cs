using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// LaplacianMeshSmoother, LaplacianMeshDeformer and LaplacianCurveDeformer solve with one class (#4018, case 5). Two faults had been left in
    /// one of the three copies only: a constraint of a deleted vertex pulled vertex 0 (smoother; cured in the deformer before, R53), and
    /// RegionSmooth left the interior weight out on the constrained loops (#3930, wave R6).
    /// </summary>
    public class LaplacianConstraintSystemTests
    {
        // n x n cells, vertex (i, j) has the id j * (n + 1) + i
        static DMesh3 Sheet(int n, Func<int, int, double> height)
        {
            var m = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(i, j, height(i, j)));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static double Wavy(int i, int j) { return 0.4 * Math.Sin(1.7 * i + 0.9 * j); }


        // ---- the result is the minimum: against a dense elimination of the equations, written down here again

        // (A + W) x = A p (or 0) + W c with A = L * L (or L), W = weight^2 (or weight)
        static Vector3d[] Reference(double[,] L, Vector3d[] p, Dictionary<int, (Vector3d c, double w)> held, bool normal, bool keepShape)
        {
            int n = p.Length;
            double[,] A = L;
            if (normal) {
                A = new double[n, n];
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j)
                        for (int k = 0; k < n; ++k)
                            A[i, j] += L[k, i] * L[k, j];
            }
            double[,] M = (double[,])A.Clone();
            Vector3d[] b = new Vector3d[n];
            for (int i = 0; i < n && keepShape; ++i)
                for (int j = 0; j < n; ++j)
                    b[i] += A[i, j] * p[j];
            foreach (var h in held) {
                double w = normal ? h.Value.w * h.Value.w : h.Value.w;
                M[h.Key, h.Key] += w;
                b[h.Key] += w * h.Value.c;
            }
            for (int k = 0; k < n; ++k) {
                int best = Enumerable.Range(k, n - k).OrderByDescending(r => Math.Abs(M[r, k])).First();
                for (int j = 0; j < n; ++j) (M[k, j], M[best, j]) = (M[best, j], M[k, j]);
                (b[k], b[best]) = (b[best], b[k]);
                for (int r = k + 1; r < n; ++r) {
                    double f = M[r, k] / M[k, k];
                    for (int j = k; j < n; ++j) M[r, j] -= f * M[k, j];
                    b[r] -= f * b[k];
                }
            }
            for (int k = n - 1; k >= 0; --k) {
                for (int j = k + 1; j < n; ++j) b[k] -= M[k, j] * b[j];
                b[k] /= M[k, k];
            }
            return b;
        }

        static double[,] MeshLaplacian(DMesh3 m)
        {
            int n = m.MaxVertexID;
            double[,] L = new double[n, n];
            foreach (int e in m.EdgeIndices()) {
                Index2i v = m.GetEdgeV(e);
                double w = 1 / Math.Sqrt(m.GetVtxEdgeCount(v.a) + m.GetVtxEdgeCount(v.b));
                L[v.a, v.b] = L[v.b, v.a] = -w; L[v.a, v.a] += w; L[v.b, v.b] += w;
            }
            return L;
        }

        static Dictionary<int, (Vector3d c, double w)> Held(Vector3d[] p, Func<int, bool> where)
        {
            var held = new Dictionary<int, (Vector3d, double)>();
            for (int v = 0; v < p.Length; ++v)
                if (where(v)) held[v] = (p[v] + new Vector3d(0.3 * Math.Sin(v), 0.2 * Math.Cos(3 * v), 0.5 * Math.Sin(5 * v)), 0.5 + v % 4);
            return held;
        }

        static void AssertClose(Vector3d[] expected, Vector3d[] result, string what)
        {
            for (int v = 0; v < expected.Length; ++v)
                Assert.True(expected[v].Distance(result[v]) < 1e-5, $"{what}: vertex {v} at {result[v]}, expected {expected[v]}");
        }

        [Fact]
        public void Mesh_ResultIsTheMinimum()
        {
            DMesh3 m = Sheet(6, Wavy);
            Vector3d[] p = m.Vertices().ToArray(), smooth = new Vector3d[p.Length], deformed = new Vector3d[p.Length];
            double[,] L = MeshLaplacian(m);
            foreach (bool normal in new[] { true, false }) {
                var smoother = new LaplacianMeshSmoother(m) { UseSoftConstraintNormalEquations = normal };
                var deformer = new LaplacianMeshDeformer(m) { UseSoftConstraintNormalEquations = normal };
                // twice on one instance, with other constraints
                foreach (int every in new[] { 3, 5 }) {
                    var held = Held(p, v => v % every == 0);
                    smoother.ClearConstraints(); deformer.ClearConstraints();
                    foreach (var h in held) {
                        smoother.SetConstraint(h.Key, h.Value.c, h.Value.w);
                        deformer.SetConstraint(h.Key, h.Value.c, h.Value.w);
                    }
                    Assert.True(smoother.IsConstrained(every) && deformer.IsConstrained(every) && !smoother.IsConstrained(1) && !deformer.IsConstrained(1));
                    Vector3d[] flat = Reference(L, p, held, normal, false), shape = Reference(L, p, held, normal, true);
                    Assert.True(smoother.SolveMultipleCG(smooth) && deformer.SolveMultipleCG(deformed));
                    AssertClose(flat, smooth, "smoother, CG"); AssertClose(shape, deformed, "deformer, CG");
                    Assert.True(smoother.SolveMultipleRHS(smooth) && deformer.SolveMultipleRHS(deformed));
                    AssertClose(flat, smooth, "smoother, RHS"); AssertClose(shape, deformed, "deformer, RHS");
                }
            }
        }

        [Fact]
        public void ClearedConstraints_AreGoneAtOnce()
        {
            DMesh3 m = Sheet(6, Wavy);
            var mesh = new LaplacianMeshDeformer(m);
            var curve = new LaplacianCurveDeformer(new DCurve3(m.Vertices().Take(7).ToList(), false));
            foreach (bool rhs in new[] { false, true }) {
                Vector3d[] result = new Vector3d[m.MaxVertexID];
                for (int v = 0; v < 4; ++v) {
                    mesh.SetConstraint(v, new Vector3d(v, 0, 5), 10, v == 2);
                    curve.SetConstraint(v, new Vector3d(v, 0, 5), 10, v == 2);
                }
                Assert.True((rhs ? mesh.SolveMultipleRHS(result) : mesh.SolveMultipleCG(result)) && result[0].z > 4 && result[2] == new Vector3d(2, 0, 5));
                Assert.True((rhs ? curve.SolveMultipleRHS(result) : curve.SolveMultipleCG(result)) && result[0].z > 4 && result[2] == new Vector3d(2, 0, 5));
                // without a constraint the shape as it was has no energy
                mesh.ClearConstraints(); curve.ClearConstraints();
                Assert.False(mesh.IsConstrained(2) || curve.IsConstrained(2));
                Assert.True(rhs ? mesh.SolveMultipleRHS(result) : mesh.SolveMultipleCG(result));
                AssertClose(m.Vertices().ToArray(), result, "mesh");
                Assert.True(rhs ? curve.SolveMultipleRHS(result) : curve.SolveMultipleCG(result));
                AssertClose(m.Vertices().Take(7).ToArray(), result, "curve");
            }
        }

        [Fact]
        public void Smoother_NormalEquations_CountAtInitialize()
        {
            foreach (bool normal in new[] { true, false }) {
                DMesh3 m = Sheet(4, Wavy);
                Vector3d[] changed = new Vector3d[m.MaxVertexID], expected = new Vector3d[m.MaxVertexID];
                var smoother = new LaplacianMeshSmoother(m) { UseSoftConstraintNormalEquations = normal };
                var never = new LaplacianMeshSmoother(m) { UseSoftConstraintNormalEquations = normal };
                foreach (int v in m.VertexIndices())
                    if (m.IsBoundaryVertex(v)) { smoother.SetConstraint(v, m.GetVertex(v), 10); never.SetConstraint(v, m.GetVertex(v), 10); }
                Assert.True(smoother.Solve(changed));
                smoother.UseSoftConstraintNormalEquations = !normal;
                smoother.SetConstraint(12, new Vector3d(2, 2, 5), 3); never.SetConstraint(12, new Vector3d(2, 2, 5), 3);
                Assert.True(smoother.Solve(changed) && never.Solve(expected));
                Assert.Equal(expected, changed);
                // the next Initialize takes the new value
                smoother.Initialize();
                Assert.True(smoother.Solve(changed));
                Assert.True(changed[12].Distance(expected[12]) > 0.1);
            }
        }

        [Fact]
        public void LaterSolves_StartFromTheShapeAtInitialize()
        {
            foreach (bool rhs in new[] { false, true }) {
                DMesh3 m = Sheet(6, Wavy);
                Vector3d[] p = m.Vertices().ToArray(), result = new Vector3d[p.Length];
                var mesh = new LaplacianMeshDeformer(m);
                var line = new DCurve3(p.Take(7).ToList(), false);
                var curve = new LaplacianCurveDeformer(line);
                mesh.SetConstraint(0, new Vector3d(0, 0, 5), 10); mesh.SetConstraint(40, p[40], 10);
                curve.SetConstraint(0, new Vector3d(0, 0, 5), 10); curve.SetConstraint(6, p[6], 10);
                Assert.True(mesh.SolveAndUpdateMesh() && m.GetVertex(0).z > 4 && curve.SolveAndUpdateCurve() && line[0].z > 4);
                // the handle back: the shape is back, although the mesh and the curve are bent now
                mesh.SetConstraint(0, p[0], 10); curve.SetConstraint(0, p[0], 10);
                Assert.True(rhs ? mesh.SolveMultipleRHS(result) : mesh.SolveMultipleCG(result));
                AssertClose(p, result, "mesh");
                Assert.True(rhs ? curve.SolveMultipleRHS(result) : curve.SolveMultipleCG(result));
                AssertClose(p.Take(7).ToArray(), result, "curve");
            }
        }

        [Fact]
        public void Curve_ResultIsTheMinimum()
        {
            foreach (bool closed in new[] { false, true })
                foreach (bool normal in new[] { true, false }) {
                    const int n = 17;
                    Vector3d[] p = Enumerable.Range(0, n).Select(i => new Vector3d(i, Math.Sin(i), Math.Cos(2.1 * i))).ToArray(), result = new Vector3d[n];
                    double[,] L = new double[n, n];
                    for (int i = 0; i < (closed ? n : n - 1); ++i) {
                        int j = (i + 1) % n;
                        L[i, j] = L[j, i] = -1; L[i, i] += 1; L[j, j] += 1;
                    }
                    var held = Held(p, v => v % 4 == 0);
                    var deformer = new LaplacianCurveDeformer(new DCurve3(p.ToList(), closed)) { UseSoftConstraintNormalEquations = normal };
                    foreach (var h in held) deformer.SetConstraint(h.Key, h.Value.c, h.Value.w);
                    Vector3d[] expected = Reference(L, p, held, normal, true);
                    Assert.True(deformer.SolveMultipleCG(result) && deformer.ConvergeFailed == false);
                    AssertClose(expected, result, "CG");
                    Assert.True(deformer.SolveMultipleRHS(result) && deformer.ConvergeFailed == false);
                    AssertClose(expected, result, "RHS");
                    // a failed solve writes nothing and says so
                    deformer.SetConstraint(3, new Vector3d(0, double.NaN, 0), 1);
                    Vector3d[] untouched = new Vector3d[n];
                    Assert.True(deformer.SolveMultipleCG(untouched) == false && deformer.ConvergeFailed && untouched.All(v => v == Vector3d.Zero));
                    deformer.ConvergeFailed = false;
                    Assert.True(deformer.SolveMultipleRHS(untouched) == false && deformer.ConvergeFailed && untouched.All(v => v == Vector3d.Zero));
                }
        }

        [Fact]
        public void Curve_ParallelAndSerialRuns_SameBits()
        {
            Vector3d[] run(bool serial, bool rhs)
            {
                bool before = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = serial;
                try {
                    const int n = 600;
                    var deformer = new LaplacianCurveDeformer(new DCurve3(Enumerable.Range(0, n).Select(i => new Vector3d(i, Math.Sin(i), Math.Cos(2.1 * i))).ToList(), false));
                    for (int v = 0; v < n; v += 10) deformer.SetConstraint(v, new Vector3d(v, 3, 0), 1 + v % 3);
                    Vector3d[] result = new Vector3d[n];
                    Assert.True(rhs ? deformer.SolveMultipleRHS(result) : deformer.SolveMultipleCG(result));
                    return result;
                } finally {
                    gParallel.SerialOnThisThread = before;
                }
            }
            foreach (bool rhs in new[] { false, true }) {
                Vector3d[] serial = run(true, rhs);
                for (int k = 0; k < 3; ++k)
                    Assert.Equal(serial, run(false, rhs));
            }
        }


        [Fact]
        public void SeveralThreads_SolveOnOneInstance()
        {
            DMesh3 m = Sheet(16, Wavy);
            LaplacianMeshSmoother held()
            {
                var smoother = new LaplacianMeshSmoother(m);
                foreach (int v in m.VertexIndices())
                    if (m.IsBoundaryVertex(v)) smoother.SetConstraint(v, m.GetVertex(v), 10);
                return smoother;
            }
            foreach (bool rhs in new[] { false, true }) {
                Vector3d[] solve(LaplacianMeshSmoother smoother)
                {
                    Vector3d[] result = new Vector3d[m.MaxVertexID];
                    return (rhs ? smoother.SolveMultipleRHS(result) : smoother.SolveMultipleCG(result)) ? result : null;
                }
                Vector3d[] alone = solve(held());
                Assert.NotNull(alone);
                // a new instance each time: the first solve has to initialize; the second time the constraints have to be taken over
                for (int trial = 0; trial < 20; ++trial) {
                    var smoother = held();
                    for (int round = 0; round < 2; ++round) {
                        Vector3d[][] results = new Vector3d[4][];
                        Exception thrown = null;
                        var start = new System.Threading.Barrier(results.Length);
                        var threads = Enumerable.Range(0, results.Length).Select(t => new System.Threading.Thread(() => {
                            start.SignalAndWait();
                            try { results[t] = solve(smoother); } catch (Exception e) { thrown = e; }
                        })).ToArray();
                        foreach (var t in threads) t.Start();
                        foreach (var t in threads) t.Join();
                        Assert.Null(thrown);
                        foreach (Vector3d[] result in results)
                            Assert.Equal(alone, result);
                        Assert.Equal(alone, solve(smoother));
                        smoother.SetConstraint(0, m.GetVertex(0), 10);      // (the same again)
                    }
                }
            }
        }


        // ---- the smoother and constraints of deleted vertices

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Smoother_ConstraintOfADeletedVertex_HasNoEffect(string name)
        {
            Similarity s = Similarity.ByName(name);
            const int middle = 24;
            DMesh3 m = Invariance.Transformed(Sheet(6, Wavy), s);
            var smoother = new LaplacianMeshSmoother(m);
            smoother.SetConstraint(middle, s.Apply(new Vector3d(3, 3, 10)), 10, true);      // (first: the ones after it must still count)
            foreach (int v in m.VertexIndices())
                if (m.IsBoundaryVertex(v)) smoother.SetConstraint(v, m.GetVertex(v), 10);
            smoother.Initialize();
            Assert.Equal(MeshResult.Ok, m.RemoveVertex(middle));
            smoother.Initialize();          // (as the comment asks for after a change of the mesh)

            var never = new LaplacianMeshSmoother(m);
            foreach (int v in m.VertexIndices())
                if (smoother.IsConstrained(v)) never.SetConstraint(v, m.GetVertex(v), 10);
            foreach (bool rhs in new[] { false, true }) {
                Vector3d[] result = new Vector3d[m.MaxVertexID], expected = new Vector3d[m.MaxVertexID];
                Assert.True(rhs ? smoother.SolveMultipleRHS(result) : smoother.SolveMultipleCG(result));
                Assert.True(rhs ? never.SolveMultipleRHS(expected) : never.SolveMultipleCG(expected));
                Assert.Equal(expected, result);
                Assert.Equal(Vector3d.Zero, result[middle]);
            }
            Assert.True(smoother.SolveAndUpdateMesh());
            Assert.True(m.GetVertex(0).Distance(s.Apply(new Vector3d(0, 0, 0))) < 0.05 * s.Scale, "vertex 0 is at " + m.GetVertex(0));
        }


        // ---- RegionSmooth with an interior weight

        static int[] Middle(DMesh3 m, double from, double to)
        {
            return m.TriangleIndices().Where(t => { Vector3d c = m.GetTriCentroid(t); return c.x > from && c.x < to && c.y > from && c.y < to; }).ToArray();
        }

        [Fact]
        public void RegionSmooth_InteriorWeight_HoldsTheLoopsToo()
        {
            // The minimum has no more energy than the input p, so with the weight W on every vertex none moves further than |L p| / W: here one
            // vertex of height 1 and valence 6 among neighbours of valence 6. For the heights alone (the three axes are solved one by one)
            // |L p|^2 = (6 / sqrt(12))^2 + 6 / 12 = 3.5
            double last = 1;
            foreach (double weight in new[] { 0.5, 5, 100 }) {
                DMesh3 m = Sheet(8, (i, j) => (i == 3 && j == 4) ? 1 : 0);
                Assert.True(LaplacianMeshSmoother.TryRegionSmooth(m, Middle(m, 1, 7), 2, 0, false, 10, weight));
                double moved = Math.Abs(m.GetVertex(4 * 9 + 3).z - 1);
                Assert.True(moved <= Math.Sqrt(3.5) / weight + 1e-6, $"weight {weight}: moved by {moved}");
                Assert.True(moved < last, $"weight {weight}: moved by {moved}, a smaller weight by {last}");
                last = moved;
            }
        }

        [Fact]
        public void RegionSmooth_InteriorWeight_NegativeOrNaN_CountsAsNone()
        {
            DMesh3 none = Sheet(10, Wavy);
            int[] region = Middle(none, 2, 8);
            Assert.True(LaplacianMeshSmoother.TryRegionSmooth(none, region, 2, 0, false, 10, 0));
            foreach (double weight in new[] { -5, double.NaN }) {
                DMesh3 m = Sheet(10, Wavy);
                Assert.True(LaplacianMeshSmoother.TryRegionSmooth(m, region, 2, 0, false, 10, weight));
                Assert.Equal(none.Vertices().ToArray(), m.Vertices().ToArray());
            }
        }

        [Fact]
        public void RegionSmooth_InteriorWeight_IsAddedToTheWeightsOfBorderAndLoops()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(Sheet(10, Wavy), s);
                int[] region = Middle(Sheet(10, Wavy), 2, 8);
                DSubmesh3 part = new RegionOperator(m, region).Region;
                DMesh3 sub = part.SubMesh;
                // rings of the region from its border: weights 10, sqrt(10), 10^(1/4), and the interior weight 2
                var ring = new Dictionary<int, int>();
                foreach (int v in part.BaseBorderV) ring[part.BaseToSubV[v]] = 0;
                for (int k = 1; k <= 2; ++k)
                    foreach (int v in ring.Keys.ToArray())
                        foreach (int n in sub.VtxVerticesItr(v))
                            if (ring.ContainsKey(n) == false) ring[n] = k;
                var smoother = new LaplacianMeshSmoother(sub);
                double[] weight = { 10, Math.Sqrt(10), Math.Sqrt(Math.Sqrt(10)) };
                foreach (int v in sub.VertexIndices()) {
                    double w = ring.ContainsKey(v) ? weight[ring[v]] : 0;
                    smoother.SetConstraint(v, sub.GetVertex(v), Math.Sqrt(w * w + 4), ring.TryGetValue(v, out int r) && r == 0);
                }
                Assert.True(ring.Count < sub.VertexCount && smoother.SolveAndUpdateMesh());
                Assert.True(LaplacianMeshSmoother.TryRegionSmooth(m, region, 2, 0, false, 10, 2));
                foreach (int v in sub.VertexIndices())
                    Assert.True(sub.GetVertex(v).Distance(m.GetVertex(part.SubToBaseV[v])) <= s.Scale * (1e-7 + 64 * s.Resolution(10)), $"{s.Name}: vertex {v}");
            }
        }

        [Fact]
        public void RegionSmooth_InteriorWeight_PowerOfTwoScalesBitForBit_AllSimilaritiesTheSameShape()
        {
            DMesh3 plain = Sheet(10, Wavy);
            int[] region = Middle(plain, 2, 8);
            Assert.True(LaplacianMeshSmoother.TryRegionSmooth(plain, region, 2, 1, true, 10, 2));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(Sheet(10, Wavy), s);
                Assert.True(LaplacianMeshSmoother.TryRegionSmooth(m, region, 2, 1, true, 10, 2));
                foreach (int v in m.VertexIndices()) {
                    if (s.IsExact) Assert.Equal(s.Apply(plain.GetVertex(v)), m.GetVertex(v));
                    else Assert.True(s.Apply(plain.GetVertex(v)).Distance(m.GetVertex(v)) <= s.Scale * (1e-6 + 64 * s.Resolution(10)), $"{s.Name}: vertex {v}");
                }
            }
        }
    }
}
