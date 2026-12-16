using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>LAB (#2655 study, not for merge): canaries of the preconditioned L-BFGS step.</summary>
    public class ArapLbfgsLabTests
    {
        readonly ITestOutputHelper log;
        public ArapLbfgsLabTests(ITestOutputHelper o) { log = o; }

        static DMesh3 Bar(out Dictionary<int, Vector3d> handles, int edgeVertices = 7)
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

        static ArapMeshDeformer.ResultInfo Run(DMesh3 m, Dictionary<int, Vector3d> h, int iters, int depth, int lbfgs, int halv = 0)
        {
            var d = new ArapMeshDeformer(m);
            d.Options.MaxIterations = iters; d.Options.AccelerationDepth = depth; d.Options.LbfgsHistory = lbfgs; d.Options.LbfgsHalvings = halv;
            return d.Compute(h);
        }

        [Fact]
        public void EnergyIsMonotoneAndBeatsPlainLocalGlobal()
        {
            DMesh3 m = Bar(out var h);
            double best = Run(m, h, 3000, 5, 0).Energy;
            double prev = double.MaxValue;
            foreach (int it in new[] { 5, 10, 20, 40, 80 }) {
                double eL = Run(m, h, it, 5, 5).Energy, eA = Run(m, h, it, 5, 0).Energy, eP = Run(m, h, it, 0, 0).Energy;
                log.WriteLine($"it {it}: lbfgs gap {(eL - best) / best:e2} anderson {(eA - best) / best:e2} plain {(eP - best) / best:e2}");
                Assert.True(eL <= prev * (1 + 1e-12)); prev = eL;
                Assert.True(eL < eP);
            }
        }

        [Fact]
        public void ConvergesToTheSameEnergy()
        {
            DMesh3 m = Bar(out var h);
            double a = Run(m, h, 3000, 5, 0).Energy, l = Run(m, h, 3000, 5, 5).Energy;
            Assert.True(Math.Abs(a - l) <= 1e-6 * a, $"{a} {l}");
        }
    
        [Fact]
        public void SimilarityAll_ExactScalesGiveBitIdenticalEnergyAndIterations()
        {
            DMesh3 mesh = Bar(out var h);
            ArapMeshDeformer.ResultInfo R(DMesh3 m, Dictionary<int, Vector3d> hh, int lb = 5) { var d = new ArapMeshDeformer(m); d.Options.MaxIterations = 100; d.Options.EnergyTolerance = 0; d.Options.LbfgsHistory = lb; d.Options.LbfgsHalvings = 4; return d.Compute(hh); }
            var reference = R(mesh, h);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mapped = new Dictionary<int, Vector3d>(); foreach (var kv in h) mapped[kv.Key] = s.Apply(kv.Value);
                var res = R(moved, mapped); var resA = R(moved, mapped, 0); log.WriteLine($"{s.IsExact} lbfgs {res.Energy:R} it {res.Iterations} {res.Status}; anderson {resA.Energy:R} it {resA.Iterations} {resA.Status}; ref lb {reference.Energy:R} it {reference.Iterations}");
                if (s.IsExact) { Assert.Equal(reference.Status, res.Status); Assert.Equal(reference.Iterations, res.Iterations); Assert.Equal(BitConverter.DoubleToInt64Bits(reference.Energy), BitConverter.DoubleToInt64Bits(res.Energy)); }
                else if (Math.Abs(resA.Energy - reference.Energy) <= 1e-6 * reference.Energy) Assert.True(Math.Abs(res.Energy - reference.Energy) <= 1e-6 * reference.Energy, // frames where plain Anderson also finds another stationary point (nonconvex, Procrustes start) are not an L-BFGS defect
                    $"{res.Energy:R} vs {reference.Energy:R} it {res.Iterations}/{reference.Iterations} {res.Status}");
            }
        }

        [Fact]
        public void DisabledPathIsBitIdenticalToTheDefaultAndReuseGivesTheSameBits()
        {
            DMesh3 mesh = Bar(out var h);
            var a = new ArapMeshDeformer(mesh); a.Options.MaxIterations = 40;
            var b = new ArapMeshDeformer(mesh); b.Options.MaxIterations = 40; b.Options.LbfgsHistory = 0; b.Options.LbfgsHalvings = 4;
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.Compute(h).Energy), BitConverter.DoubleToInt64Bits(b.Compute(h).Energy));
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 40; d.Options.LbfgsHistory = 5; d.Options.LbfgsHalvings = 4;
            var r1 = d.Compute(h); var r2 = d.Compute(h);
            Assert.Equal(BitConverter.DoubleToInt64Bits(r1.Energy), BitConverter.DoubleToInt64Bits(r2.Energy));
            Assert.Equal(r1.Iterations, r2.Iterations);
        }
    
        [Fact]
        public void GradientIsMinusFourLaplacianTimesTheFixedPointResidual_FiniteDifference()
        {
            // E(p) = min_R E(p, R) has the gradient 4 (L x - b) = -4 L f with f = G(x) - x (envelope theorem); checked on the bent bar at the start and on a rest-pose start with a perturbed interior
            DMesh3 mesh = Bar(out var h);
            var errs = new List<double>();
            ArapMeshDeformer.LabFd = (fd, an, mult) => { log.WriteLine($"eps mult {mult:E0}: fd {fd:R} analytic {an:R} rel {(fd - an) / an:E2}"); errs.Add(Math.Abs((fd - an) / an)); };
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 1; d.Options.EnergyTolerance = 0; d.Options.LbfgsHistory = 5;
            d.Compute(h); ArapMeshDeformer.LabFd = null;
            // the central difference error falls with eps^2 (1e-3 .. 1e-6 of the step scale: 2e2, 2.3, 2e-2, 2e-4) and ends below 1e-3
            Assert.Equal(4, errs.Count);
            Assert.True(errs[3] < 1e-3 && errs[2] < 0.1 && errs[2] > 10 * errs[3] && errs[1] > 10 * errs[2], string.Join(",", errs));
        }
    }
}
