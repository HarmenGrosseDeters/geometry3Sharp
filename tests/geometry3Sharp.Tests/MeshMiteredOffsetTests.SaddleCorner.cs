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
    /// Regression, invariance, reuse, and boundary tests for #2213 (MeshMiteredOffset Outward
    /// failing with result vertex distance below 0.9*d on clean solids with non-hemispherical /
    /// saddle vertex umbrellas where !hasBackStop). Uses public APIs only so new_tests_on_base.py
    /// runs it against origin/master and observes failure on the unpatched library.
    /// </summary>
    public class MeshMiteredOffsetTests_SaddleCorner
    {
        const string TorusChain = "torus 9 0 | CertifiedRemesh 417218 | MiteredOffset 894062";
        const string BoxChain = "box 1 98 | Smooth 945148 | Remesh 444168 | MiteredOffset 120966";

        static readonly Lazy<(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> TorusCase =
            new Lazy<(DMesh3, MeshMiteredOffset.OffsetModes, double, double)>(() => BuildCase(TorusChain));
        static readonly Lazy<(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml)> BoxCase =
            new Lazy<(DMesh3, MeshMiteredOffset.OffsetModes, double, double)>(() => BuildCase(BoxChain));
        static readonly Lazy<DMesh3> TorusRefResult = new Lazy<DMesh3>(() => RunRef(TorusCase.Value));
        static readonly Lazy<DMesh3> BoxRefResult = new Lazy<DMesh3>(() => RunRef(BoxCase.Value));

        static DMesh3 RunRef((DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml) c)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(c.mesh), Mode = c.mode, Distance = c.d, MiterLimit = c.ml };
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            return op.Result;
        }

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

        static (DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, double ml) GetCase(string name) =>
            name == "torus" ? TorusCase.Value : BoxCase.Value;

        static DMesh3 GetRefResult(string name) =>
            name == "torus" ? TorusRefResult.Value : BoxRefResult.Value;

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
        public void TorusChain_2213_Outward_SucceedsCleanlyAndRespectsDistanceBound()
        {
            var (input, mode, d, ml) = TorusCase.Value;
            Assert.Equal(MeshMiteredOffset.OffsetModes.Outward, mode);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true));

            var op = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = mode, Distance = d, MiterLimit = ml };
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            AssertCleanOutwardResult(input, op, d, ml, "2213 torus");
        }

        [Fact]
        public void BoxChain_2213_Outward_SucceedsCleanlyAndRespectsDistanceBound()
        {
            var (input, mode, d, ml) = BoxCase.Value;
            Assert.Equal(MeshMiteredOffset.OffsetModes.Outward, mode);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true));

            var op = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = mode, Distance = d, MiterLimit = ml };
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            AssertCleanOutwardResult(input, op, d, ml, "2213 box");
        }

        [Theory]
        [InlineData("torus", 0, 2)]
        [InlineData("torus", 2, 4)]
        [InlineData("torus", 4, 6)]
        [InlineData("torus", 6, 8)]
        [InlineData("box", 0, 2)]
        [InlineData("box", 2, 4)]
        [InlineData("box", 4, 6)]
        [InlineData("box", 6, 8)]
        public void Reproducers_2213_SimilarityAll_ExactPow2AndConsistentAcrossFrames(string caseName, int startIdx, int endIdx)
        {
            var (input, mode, d, ml) = GetCase(caseName);
            DMesh3 refMesh = GetRefResult(caseName);
            double refVol = Invariance.Volume(refMesh);

            var sims = Similarity.All().ToArray();
            for (int i = startIdx; i < Math.Min(endIdx, sims.Length); ++i) {
                Similarity s = sims[i];
                DMesh3 transformed = Invariance.Transformed(input, s);
                double ds = s.ApplyLength(d);
                var op = new MeshMiteredOffset { Mesh = transformed, Mode = mode, Distance = ds, MiterLimit = ml };
                Assert.True(op.Compute(), $"{caseName} {s.Name}: {op.Status}: {op.Error}");
                AssertCleanOutwardResult(transformed, op, ds, ml, $"{caseName} {s.Name}");

                DMesh3 mappedBack = Invariance.MappedBack(op.Result, s);
                double volBack = Invariance.Volume(mappedBack);
                Assert.InRange(volBack, refVol * (1.0 - 1e-4), refVol * (1.0 + 1e-4));

                if (s.IsExact && !s.IsRotated && s.Translation == Vector3d.Zero) {
                    Assert.Equal("", Invariance.Difference(refMesh, mappedBack));
                }
            }
        }

        [Fact]
        public void Reproducers_2213_ReuseDeterminismAndMiterLimitOne()
        {
            var (torus, tMode, tDist, tMl) = TorusCase.Value;
            var (box, bMode, bDist, bMl) = BoxCase.Value;

            var op = new MeshMiteredOffset { Mesh = new DMesh3(torus), Mode = tMode, Distance = tDist, MiterLimit = tMl };
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            DMesh3 firstTorus = new DMesh3(op.Result);

            // Switch to second solid on same instance, then switch back and verify bit-identical determinism.
            op.Mesh = new DMesh3(box);
            op.Mode = bMode;
            op.Distance = bDist;
            op.MiterLimit = bMl;
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            AssertCleanOutwardResult(box, op, bDist, bMl, "reuse box");

            op.Mesh = new DMesh3(torus);
            op.Mode = tMode;
            op.Distance = tDist;
            op.MiterLimit = tMl;
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            Assert.Equal("", Invariance.Difference(firstTorus, op.Result));

            // Minimum MiterLimit = 1.0 must still keep the unit offset ball intact and stay within bounds.
            op.MiterLimit = 1.0;
            Assert.True(op.Compute(), $"MiterLimit=1: {op.Status}: {op.Error}");
            AssertCleanOutwardResult(torus, op, tDist, 1.0, "torus ml=1.0");
        }

        [Fact]
        public void TorusChain_2213_LargeOffsetExceedingShortestIncidentEdge_SucceedsCleanly()
        {
            // Uses d larger than the shortest incident edge at the !hasBackStop saddle vertex (maxLenNorm < 1.0),
            // verifying that the min(0.02, 0.25 * lenNorm) overlap margin seals the seam without overshooting neighbors.
            var (torus, _, _, _) = TorusCase.Value;
            double d = 0.25;
            double ml = 3.0;
            var op = new MeshMiteredOffset { Mesh = new DMesh3(torus), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = ml };
            Assert.True(op.Compute(), $"{op.Status}: {op.Error}");
            AssertCleanOutwardResult(torus, op, d, ml, "torus large d=0.25");
        }

        /// <summary>
        /// Closed, 2-manifold 9-vertex / 14-triangle cone over a non-convex U-channel base in x = -1 with apex
        /// v = (0, 0, 0). Because the base U-channel wraps around (0, 0) in YZ, the 8 face normals at v span
        /// strictly more than any open hemisphere (max_u min_i (u . n_i) ≈ -0.182 < 0 => !hasBackStop in every
        /// rotation), while all 8 incident edges have x = -1 < 0 so v has a non-empty Voronoi cell and corner
        /// polyhedron (with both convex and reflex incident edges). Shortest incident edge length is
        /// sqrt(1 + 0.4^2 + 0.6^2) ≈ 1.232883.
        /// </summary>
        static DMesh3 MakeProceduralSaddleUChannelCone()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0.0, 0.0, 0.0)); // 0: saddle apex (!hasBackStop)
            var polyYZ = new (double y, double z)[] {
                (-1.0, -1.2), // 1: outer bottom-left
                ( 1.0, -1.2), // 2: outer bottom-right
                ( 1.0,  0.8), // 3: outer top-right
                ( 0.4,  0.8), // 4: inner top-right
                ( 0.4, -0.6), // 5: inner bottom-right (reflex)
                (-0.4, -0.6), // 6: inner bottom-left (reflex)
                (-0.4,  0.8), // 7: inner top-left
                (-1.0,  0.8), // 8: outer top-left
            };
            foreach (var (y, z) in polyYZ)
                m.AppendVertex(new Vector3d(-1.0, y, z));

            for (int i = 0; i < 8; ++i)
                m.AppendTriangle(0, 1 + i, 1 + (i + 1) % 8);

            // Flat base in x = -1 facing -X:
            m.AppendTriangle(1, 8, 6);
            m.AppendTriangle(6, 8, 7);
            m.AppendTriangle(1, 6, 5);
            m.AppendTriangle(1, 5, 2);
            m.AppendTriangle(2, 5, 4);
            m.AppendTriangle(2, 4, 3);
            return m;
        }

        [Fact]
        public void ProceduralSaddleVertex_BelowAndAboveShortestEdge_SucceedsCleanly()
        {
            DMesh3 cone = MakeProceduralSaddleUChannelCone();
            Assert.True(cone.IsClosed());
            Assert.True(cone.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cone, checkSelfIntersections: true));

            // Confirm apex 0 has shortest incident edge ≈ 1.2329 and umbrella normals spanning > a hemisphere (!hasBackStop).
            double minEdge = double.PositiveInfinity;
            foreach (int eid in cone.VtxEdgesItr(0)) {
                Index2i ev = cone.GetEdgeV(eid);
                minEdge = Math.Min(minEdge, cone.GetVertex(ev.a).Distance(cone.GetVertex(ev.b)));
            }
            Assert.InRange(minEdge, 1.23, 1.24);

            var apexNormals = new List<Vector3d>();
            foreach (int tid in cone.VtxTrianglesItr(0))
                apexNormals.Add(cone.GetTriNormal(tid));
            // Any positive-hemisphere axis u must satisfy u.n_i > 0 for all i; verify no octant/grid direction does.
            double bestMinDot = double.NegativeInfinity;
            for (int ix = -4; ix <= 4; ++ix)
                for (int iy = -4; iy <= 4; ++iy)
                    for (int iz = -4; iz <= 4; ++iz) {
                        if (ix == 0 && iy == 0 && iz == 0) continue;
                        Vector3d u = new Vector3d(ix, iy, iz).Normalized;
                        double minDot = double.PositiveInfinity;
                        foreach (var n in apexNormals) minDot = Math.Min(minDot, u.Dot(n));
                        if (minDot > bestMinDot) bestMinDot = minDot;
                    }
            Assert.True(bestMinDot < -0.1, $"expected !hasBackStop umbrella (bestMinDot < -0.1), got {bestMinDot:F4}");

            // Test Outward at d strictly below minEdge (1e-4, 0.05, 0.5) and strictly above minEdge (1.5, 2.0).
            foreach (double d in new[] { 1e-4, 0.05, 0.5, 1.5, 2.0 }) {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(cone), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = 4.0 };
                Assert.True(op.Compute(), $"d={d}: {op.Status}: {op.Error}");
                AssertCleanOutwardResult(cone, op, d, 4.0, $"procedural saddle d={d}");
            }

            // Minimum MiterLimit = 1.0 on the saddle apex.
            var opMl1 = new MeshMiteredOffset { Mesh = new DMesh3(cone), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.05, MiterLimit = 1.0 };
            Assert.True(opMl1.Compute(), $"ml=1: {opMl1.Status}: {opMl1.Error}");
            AssertCleanOutwardResult(cone, opMl1, 0.05, 1.0, "procedural saddle ml=1.0");

            // Exact unrounded check at d = 1e-8 (where ulp(|vPos|) / d ≈ 2.2e-8): kills not only rhs = 0.0
            // but also tiny positive margins <= 1e-10 that fall below max(clipEps, c * ulp(|vPos|) / dWork).
            var opSmall = new MeshMiteredOffset {
                Mesh = new DMesh3(cone),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 1e-8,
                MiterLimit = 4.0,
                SafeRounding = false
            };
            Assert.True(opSmall.Compute(), $"d=1e-8 SafeRounding=false: {opSmall.Status}: {opSmall.Error}");
            Assert.NotNull(opSmall.Result);
            Assert.True(opSmall.Result.IsClosed());
            Assert.True(Invariance.AllFinite(opSmall.Result));
        }

        [Theory]
        [InlineData(0.05)] // strictly below shortest incident edge (~1.2329)
        [InlineData(1.5)]  // strictly above shortest incident edge (~1.2329)
        public void ProceduralSaddleVertex_SimilarityAll_ExactPow2AndConsistent(double d)
        {
            DMesh3 cone = MakeProceduralSaddleUChannelCone();
            var refOp = new MeshMiteredOffset { Mesh = new DMesh3(cone), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = 4.0 };
            Assert.True(refOp.Compute(), $"ref d={d}: {refOp.Status}: {refOp.Error}");
            AssertCleanOutwardResult(cone, refOp, d, 4.0, $"procedural saddle ref d={d}");
            double refVol = Invariance.Volume(refOp.Result);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(cone, s);
                double ds = s.ApplyLength(d);
                var op = new MeshMiteredOffset { Mesh = transformed, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = ds, MiterLimit = 4.0 };
                Assert.True(op.Compute(), $"d={d} {s.Name}: {op.Status}: {op.Error}");
                AssertCleanOutwardResult(transformed, op, ds, 4.0, $"procedural saddle d={d} {s.Name}");

                DMesh3 mappedBack = Invariance.MappedBack(op.Result, s);
                double volBack = Invariance.Volume(mappedBack);
                Assert.InRange(volBack, refVol * (1.0 - 1e-4), refVol * (1.0 + 1e-4));

                if (s.IsExact && !s.IsRotated && s.Translation == Vector3d.Zero) {
                    Assert.Equal("", Invariance.Difference(refOp.Result, mappedBack));
                }
            }
        }
    }
}
