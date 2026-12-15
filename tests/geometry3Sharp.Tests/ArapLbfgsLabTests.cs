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
    }
}
