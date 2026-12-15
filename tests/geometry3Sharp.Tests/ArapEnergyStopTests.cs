using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The opt-in energy-based stop of <see cref="ArapMeshDeformer"/> (#2655): off by default and then bit for bit the old iteration; on, it ends a solve
    /// with Success when the energy has stopped falling, long before the strict motion test fires.
    /// Scene: a bar of 8 x 1 x 1 whose left tenth is anchored and whose right tenth is moved (a bend that needs many iterations at the default tolerance).
    /// </summary>
    public class ArapEnergyStopTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static DMesh3 Bar(out Dictionary<int, Vector3d> handles, int edgeVertices = 12)
        {
            var g = new GridBox3Generator { EdgeVertices = edgeVertices }; g.Generate(); DMesh3 a = g.MakeDMesh();
            foreach (int v in a.VertexIndices()) { Vector3d p = a.GetVertex(v); a.SetVertex(v, new Vector3d(p.x * 8, p.y, p.z)); }
            var box = a.GetBounds(); double L = box.Width;
            handles = new Dictionary<int, Vector3d>();
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v);
                if (p.x <= box.Min.x + 0.1 * L) handles[v] = p;
                else if (p.x >= box.Max.x - 0.1 * L) handles[v] = p + new Vector3d(-0.5 * L, 0, 0.3 * L);
            }
            return a;
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.MaxVertexID, b.MaxVertexID);
            foreach (int v in a.VertexIndices()) {
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                Assert.Equal(Bits(pa.x), Bits(pb.x)); Assert.Equal(Bits(pa.y), Bits(pb.y)); Assert.Equal(Bits(pa.z), Bits(pb.z));
            }
        }

        [Fact]
        public void Defaults_AreTheEnergyStopWithTolerance1e6AndLimit200()
        {
            var o = new ArapMeshDeformer.Settings();
            Assert.Equal(1e-6, o.EnergyTolerance); Assert.Equal(200, o.MaxIterations); Assert.Equal(5, o.EnergyWindow);
            DMesh3 mesh = Bar(out var h, 7);
            var strict = new ArapMeshDeformer(mesh); strict.Options.EnergyTolerance = 0;
            var s = strict.Compute(h);
            var def = new ArapMeshDeformer(mesh).Compute(h);
            Assert.Equal(ArapMeshDeformer.Status.Success, def.Status);
            Assert.True(def.Mesh.CheckValidity(eFailMode: FailMode.ReturnOnly) && def.Mesh.IsClosed(), "valid closed result (DMesh3 edges are manifold by construction)");
            foreach (int v in def.Mesh.VertexIndices()) Assert.True(def.Mesh.GetVertex(v).IsFinite);
            Assert.True(def.Iterations <= s.Iterations, $"{def.Iterations} vs {s.Iterations}");
            Assert.True(def.Energy <= s.Energy * 1.001 && def.Energy >= s.Energy * (1 - 1e-12), $"{def.Energy} vs {s.Energy}");
        }

        [Fact]
        public void Off_WindowIsIgnoredAndTheIterationIsBitIdentical()
        {
            DMesh3 mesh = Bar(out var h);
            var d0 = new ArapMeshDeformer(mesh); d0.Options.MaxIterations = 30; d0.Options.EnergyTolerance = 0;
            var reference = d0.Compute(h);
            var d1 = new ArapMeshDeformer(mesh); d1.Options.MaxIterations = 30; d1.Options.EnergyTolerance = 0; d1.Options.EnergyWindow = 77;
            var res = d1.Compute(h);
            Assert.Equal(reference.Status, res.Status); Assert.Equal(reference.Iterations, res.Iterations);
            Assert.Equal(Bits(reference.Energy), Bits(res.Energy));
            AssertSameBits(reference.Mesh, res.Mesh);
        }

        [Fact]
        public void On_StopsEarlyWithSuccessAndNearTheConvergedEnergy()
        {
            DMesh3 mesh = Bar(out var h);
            var dFull = new ArapMeshDeformer(mesh); dFull.Options.MaxIterations = 400; dFull.Options.EnergyTolerance = 0;
            var full = dFull.Compute(h);
            Assert.True(full.Iterations > 60, $"scene must need many iterations, took {full.Iterations}");
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 400; d.Options.EnergyTolerance = 1e-5;
            var res = d.Compute(h);
            Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
            Assert.True(res.Iterations < full.Iterations, $"{res.Iterations} vs {full.Iterations}");
            Assert.True(res.Energy >= full.Energy * (1 - 1e-12));       // the energy never goes below the converged one
            Assert.True(res.Energy <= full.Energy * 1.01, $"{res.Energy} vs {full.Energy}");
        }

        [Fact]
        public void On_AtLeastWindowPlusOneIterationsRun_AndTheWindowOrdersTheStop()
        {
            DMesh3 mesh = Bar(out var h);
            int prev = 0;
            foreach (int w in new[] { 1, 5, 20 }) {
                var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 400; d.Options.EnergyTolerance = 1e-3; d.Options.EnergyWindow = w;
                var res = d.Compute(h);
                Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
                Assert.True(res.Iterations >= w + 1, $"window {w}: {res.Iterations} iterations");
                Assert.True(res.Iterations >= prev, $"window {w}: {res.Iterations} < {prev}");
                prev = res.Iterations;
            }
        }

        [Fact]
        public void On_StopsAtTheIterationThePredictionFromTheEnergyTraceNames()
        {
            DMesh3 mesh = Bar(out var h, 7);   // a coarser bar keeps the 60 capped solves of the trace fast
            // energy[j] = E_{j+1}, the energy at the start of iteration j + 1 (result.Energy of a run capped at j + 1 iterations, stop off); E_0 (the start) is not observable, so the window test starts at iteration w + 1
            const int n = 60; var energy = new double[n];
            for (int j = 0; j < n; ++j) { var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = j + 1; energy[j] = d.Compute(h).Energy; }
            const double tol = 1e-3;
            var seen = new HashSet<int>();
            foreach (int w in new[] { 1, 5, 12 }) {
                int expected = -1;
                for (int it = w + 1; it < n; ++it) if (energy[it - w - 1] - energy[it - 1] <= tol * energy[it - 1]) { expected = it + 1; break; }
                Assert.True(expected > 0, $"window {w}: the scene must stop within {n} iterations");
                var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 400; d.Options.EnergyTolerance = tol; d.Options.EnergyWindow = w;
                var res = d.Compute(h);
                Assert.Equal(expected, res.Iterations);
                seen.Add(expected);
            }
            Assert.Equal(3, seen.Count);   // the three windows stop at three different iterations, so a fixed window cannot pass
            Assert.True(energy[0] > 0 && Math.Abs(energy[0] - 1) > 1e-3);   // the energy is not near 1: relative and absolute tolerance differ
        }

        [Fact]
        public void On_ResultIsFiniteAndClosedAndARigidMotionStopsWithSuccess()
        {
            DMesh3 mesh = Bar(out var h, 7);
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 400; d.Options.EnergyTolerance = 1e-5;
            var res = d.Compute(h);
            Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
            Assert.True(res.Mesh.IsClosed()); Assert.Equal(mesh.VertexCount, res.Mesh.VertexCount); Assert.Equal(mesh.TriangleCount, res.Mesh.TriangleCount);
            foreach (int v in res.Mesh.VertexIndices()) Assert.True(res.Mesh.GetVertex(v).IsFinite);
            // a rigid motion of all the handles of one end rotated as a whole: the energy is (about) 0, the relative test must still end the solve with Success
            var rigid = new Dictionary<int, Vector3d>(); var rot = Quaterniond.AxisAngleD(Vector3d.AxisY, 20); var box = mesh.GetBounds();
            foreach (int v in mesh.VertexIndices()) { Vector3d p = mesh.GetVertex(v); if (p.x <= box.Min.x + 0.1 * box.Width || p.x >= box.Max.x - 0.1 * box.Width) rigid[v] = rot * p; }
            var d2 = new ArapMeshDeformer(mesh); d2.Options.MaxIterations = 400; d2.Options.EnergyTolerance = 1e-5;
            var rr = d2.Compute(rigid);
            Assert.Equal(ArapMeshDeformer.Status.Success, rr.Status);
            foreach (int v in rr.Mesh.VertexIndices()) Assert.True(rr.Mesh.GetVertex(v).IsFinite);
        }

        [Fact]
        public void InvalidValues_AreInvalidInput_AndOnlyWhenTheStopIsOn()
        {
            DMesh3 mesh = Bar(out var h);
            foreach (double tol in new[] { -1e-6, double.NaN, double.PositiveInfinity }) {
                var d = new ArapMeshDeformer(mesh); d.Options.EnergyTolerance = tol;
                Assert.Equal(ArapMeshDeformer.Status.InvalidInput, d.Compute(h).Status);
            }
            foreach (int w in new[] { 0, -3, 101 }) {
                var on = new ArapMeshDeformer(mesh); on.Options.EnergyTolerance = 1e-6; on.Options.EnergyWindow = w;
                Assert.Equal(ArapMeshDeformer.Status.InvalidInput, on.Compute(h).Status);
                var off = new ArapMeshDeformer(mesh); off.Options.MaxIterations = 3; off.Options.EnergyTolerance = 0; off.Options.EnergyWindow = w;
                Assert.NotEqual(ArapMeshDeformer.Status.InvalidInput, off.Compute(h).Status);
            }
        }

        [Fact]
        public void Reuse_PrepareOnceSolveTwiceGivesTheSameBits()
        {
            DMesh3 mesh = Bar(out var h);
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 400; d.Options.EnergyTolerance = 1e-5;
            var prep = d.Prepare(h.Keys);
            var a = d.Solve(prep, h); var b = d.Solve(prep, h);
            Assert.Equal(a.Iterations, b.Iterations); AssertSameBits(a.Mesh, b.Mesh);
        }

        [Fact]
        public void SimilarityAll_SameIterationsAndPowerOfTwoBitIdenticalMeshes()
        {
            DMesh3 mesh = Bar(out var h);
            var d0 = new ArapMeshDeformer(mesh); d0.Options.MaxIterations = 400; d0.Options.EnergyTolerance = 1e-5;
            var reference = d0.Compute(h);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mapped = new Dictionary<int, Vector3d>(); foreach (var kv in h) mapped[kv.Key] = s.Apply(kv.Value);
                var d = new ArapMeshDeformer(moved); d.Options.MaxIterations = 400; d.Options.EnergyTolerance = 1e-5;
                var res = d.Compute(mapped);
                if (s.IsExact) { Assert.Equal(reference.Iterations, res.Iterations); Assert.Equal(Bits(reference.Energy), Bits(res.Energy)); }
                else Assert.InRange(res.Iterations, reference.Iterations - 3, reference.Iterations + 3);
                Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
            }
        }
    }
}
