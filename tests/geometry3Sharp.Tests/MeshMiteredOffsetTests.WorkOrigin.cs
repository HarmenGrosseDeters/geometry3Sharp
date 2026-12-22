// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression, invariance, and reuse tests for #2214 (MeshMiteredOffset returning
    /// InsideOut on clean positively oriented inputs because subtracting a non-exact box midpoint
    /// rounded workVerts and flipped Orient3d). Uses public APIs only so tools/new_tests_on_base.py
    /// compiles it against origin/master and observes failure on the unpatched library.
    /// </summary>
    public class MeshMiteredOffsetTests_WorkOrigin
    {
        const string CylinderChain2214 = "cylinder 5 44 | Remesh 122460 | MiteredOffset 10395";

        static readonly Lazy<(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> CylCase2214 =
            new Lazy<(DMesh3, MeshMiteredOffset.OffsetModes, double, double)>(() => BuildCase(CylinderChain2214));

        static (DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml) BuildCase(string chainText)
        {
            PipelineChain chain = PipelineChain.Parse(chainText);
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            for (int i = 0; i < chain.Steps.Count - 1; ++i) {
                FuzzStepResult r = PipelineFuzzer.FindStep(chain.Steps[i].Name, PipelineFuzzer.AllSteps)
                    .Run(new DMesh3(m), new Random(chain.Steps[i].Seed));
                if (!r.Skipped && r.Mesh != null)
                    m = r.Mesh;
            }
            int seed = chain.Steps[chain.Steps.Count - 1].Seed;
            var rng = new Random(seed);
            bool outward = rng.Next(2) == 0;
            double frac = 0.01 + 0.05 * rng.NextDouble();
            double ml = 2.0 + 3.0 * rng.NextDouble();
            AxisAlignedBox3d b = m.CachedBounds;
            double ext = Math.Max(b.Width, Math.Max(b.Height, b.Depth));
            return (m, outward ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.Inward, ext * frac, ml);
        }

        /// <summary>
        /// Clean, closed, positively oriented solid spanning x in [-0.3, +0.7] (asymmetric box midpoint 0.2,
        /// ulp(0.2) = 2.78e-17) with an inward-oriented tetrahedron cavity whose corner (-1e-17, 0, 0) lies
        /// strictly inside the slanted wall x + y = 0. Subtracting the non-exact midpoint 0.2 flips Orient3d
        /// across x + y = 0, poking the cavity outside the solid and causing InsideOut on master; with the
        /// exact work-frame origin (origin.x = 0) the input remains strictly clean and offsets with Success.
        /// </summary>
        static DMesh3 MakeAsymmetricNearOriginHollowSolid()
        {
            var m = new DMesh3();

            // 1. Positively oriented triangular prism on x + y <= 0, x in [-0.3, 0.3], y in [-0.3, 0.3], z in [-0.5, 0.5].
            int v0 = m.AppendVertex(new Vector3d(-0.3, -0.3, -0.5));
            int v1 = m.AppendVertex(new Vector3d(0.3, -0.3, -0.5));
            int v2 = m.AppendVertex(new Vector3d(-0.3, 0.3, -0.5));
            int v3 = m.AppendVertex(new Vector3d(-0.3, -0.3, 0.5));
            int v4 = m.AppendVertex(new Vector3d(0.3, -0.3, 0.5));
            int v5 = m.AppendVertex(new Vector3d(-0.3, 0.3, 0.5));
            m.AppendTriangle(v0, v2, v1); // -Z
            m.AppendTriangle(v3, v4, v5); // +Z
            m.AppendTriangle(v0, v3, v5); m.AppendTriangle(v0, v5, v2); // -X
            m.AppendTriangle(v0, v1, v4); m.AppendTriangle(v0, v4, v3); // -Y
            m.AppendTriangle(v1, v2, v5); m.AppendTriangle(v1, v5, v4); // slanted x + y = 0 (+X, +Y outward)

            // 2. Inward-oriented tetrahedron cavity strictly inside the prism, with corner c0 at x + y = -1e-17 < 0.
            Vector3d pc0 = new Vector3d(-1e-17, 0.0, 0.0);
            Vector3d pc1 = new Vector3d(-0.20, -0.05, -0.15);
            Vector3d pc2 = new Vector3d(-0.05, -0.20, -0.15);
            Vector3d pc3 = new Vector3d(-0.15, -0.15, 0.15);
            int c0 = m.AppendVertex(pc0);
            int c1 = m.AppendVertex(pc1);
            int c2 = m.AppendVertex(pc2);
            int c3 = m.AppendVertex(pc3);
            // Orient cavity faces inward (negative signed volume so cavity has winding 0 inside the prism).
            void AppendInward(int a, int b, int c, Vector3d opp)
            {
                Vector3d pa = m.GetVertex(a), pb = m.GetVertex(b), pc = m.GetVertex(c);
                // Inward normal points toward opp: (pb - pa) x (pc - pa) . (opp - pa) > 0
                if ((pb - pa).Cross(pc - pa).Dot(opp - pa) > 0)
                    m.AppendTriangle(a, b, c);
                else
                    m.AppendTriangle(a, c, b);
            }
            AppendInward(c0, c1, c2, pc3);
            AppendInward(c0, c1, c3, pc2);
            AppendInward(c0, c2, c3, pc1);
            AppendInward(c1, c2, c3, pc0);

            // 3. Disjoint positively oriented box at x in [0.5, 0.7] so total box X-range is [-0.3, 0.7] (midpoint 0.2).
            DMesh3 box = QuadBooleanScenarioShapes.Box(new Vector3d(0.5, -0.3, -0.5), new Vector3d(0.7, 0.3, 0.5), 2);
            MeshEditor.Append(m, box);
            return m;
        }

        static void AssertCleanOutwardResult(DMesh3 input, MeshMiteredOffset op, double d, double ml, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: status={op.Status} err={op.Error}");
            DMesh3 res = op.Result;
            Assert.NotNull(res);
            Assert.True(res.TriangleCount > 0, label);
            Assert.True(res.IsClosed(), $"{label}: not closed");
            Assert.True(res.CheckValidity(false, FailMode.ReturnOnly), $"{label}: invalid topology");
            Assert.True(Invariance.AllFinite(res), $"{label}: non-finite vertices");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
            Assert.True(op.RoundingClean, $"{label}: RoundingClean should be true");
            Assert.True(Invariance.Volume(res) > Invariance.Volume(input), $"{label}: outward volume must grow");

            double lo = 0.90 * d;
            double hi = ml * Math.Sqrt(3.0) * 1.05 * d;
            var tree = new DMeshAABBTree3(input, autoBuild: true);
            foreach (int vid in res.VertexIndices()) {
                tree.FindNearestTriangleByClosestPoint(res.GetVertex(vid), out double dist);
                Assert.True(dist >= lo, $"{label}: vertex {vid} at {dist / d:F4}*d < 0.9*d");
                Assert.True(dist <= hi, $"{label}: vertex {vid} at {dist / d:F4}*d > upper bound");
            }
        }

        [Fact]
        public void CylinderChain_2214_Identity_NeverReturnsInsideOut()
        {
            var (input, mode, d, ml) = CylCase2214.Value;
            Assert.Equal(MeshMiteredOffset.OffsetModes.Outward, mode);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true));

            var op = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = mode, Distance = d, MiterLimit = ml };
            op.Compute();
            Assert.NotEqual(MeshMiteredOffset.OffsetStatus.InsideOut, op.Status);
            if (op.Status == MeshMiteredOffset.OffsetStatus.Success) {
                AssertCleanOutwardResult(input, op, d, ml, "2214 identity");
            } else {
                // On non-inverting frames the remeshed cylinder's 3e-15 cap flap hits the documented #2062 thin-blade refusal.
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Equal(MeshMiteredOffsetThinBladeTests.ThinBladeRefusalText + MeshMiteredOffset.RoundedOffsetAdvice, op.Error);
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        [InlineData(5)]
        [InlineData(6)]
        [InlineData(7)]
        public void CylinderChain_2214_SimilarityAll_NeverReturnsInsideOut(int frameIdx)
        {
            var (input, mode, d, ml) = CylCase2214.Value;
            Similarity s = Similarity.All().ElementAt(frameIdx);
            DMesh3 transformed = Invariance.Transformed(input, s);
            double ds = s.ApplyLength(d);
            var op = new MeshMiteredOffset { Mesh = transformed, Mode = mode, Distance = ds, MiterLimit = ml };
            op.Compute();

            Assert.True(op.Status != MeshMiteredOffset.OffsetStatus.InsideOut,
                $"{s.Name}: clean positive input must not return InsideOut ({op.Error})");

            if (op.Status == MeshMiteredOffset.OffsetStatus.Success) {
                AssertCleanOutwardResult(transformed, op, ds, ml, s.Name);
            } else {
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Equal(MeshMiteredOffsetThinBladeTests.ThinBladeRefusalText + MeshMiteredOffset.RoundedOffsetAdvice, op.Error);
            }
        }

        [Fact]
        public void AsymmetricNearOrigin_HollowSolid_CleanInputSucceedsInsteadOfInsideOut()
        {
            DMesh3 input = MakeAsymmetricNearOriginHollowSolid();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true));
            Assert.True(Invariance.Volume(input) > 0);

            double d = 0.05;
            double ml = 4.0;
            var op = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = ml };
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            AssertCleanOutwardResult(input, op, d, ml, "asymmetric hollow solid");

            // Exact 2^k scale invariance (both 2^-10 and 2^10 stay bit-identical to identity when mapped back).
            DMesh3 refMesh = new DMesh3(op.Result);
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 scaled = Invariance.Transformed(input, s);
                double ds = s.ApplyLength(d);
                var sop = new MeshMiteredOffset { Mesh = scaled, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = ds, MiterLimit = ml };
                Assert.True(sop.Compute(), $"{s.Name}: {sop.Status}: {sop.Error}");
                AssertCleanOutwardResult(scaled, sop, ds, ml, s.Name);
                Assert.Equal("", Invariance.Difference(refMesh, Invariance.MappedBack(sop.Result, s)));
            }

            // Reuse & determinism: run a different mesh on the same instance, then re-run input and verify bit-identity.
            var (cyl, cylMode, cylD, cylMl) = CylCase2214.Value;
            op.Mesh = new DMesh3(cyl);
            op.Mode = cylMode;
            op.Distance = cylD;
            op.MiterLimit = cylMl;
            op.Compute();
            Assert.NotEqual(MeshMiteredOffset.OffsetStatus.InsideOut, op.Status);

            op.Mesh = new DMesh3(input);
            op.Mode = MeshMiteredOffset.OffsetModes.Outward;
            op.Distance = d;
            op.MiterLimit = ml;
            Assert.True(op.Compute(), $"reuse: {op.Status}: {op.Error}");
            Assert.Equal("", Invariance.Difference(refMesh, op.Result));
        }
    }
}
