using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Pins Reducer.MinCollapseTriangleQuality default = 1e-4 (#2229), keeping MeshRefinerBase and Remesher at 0.
    /// Includes a procedural needle fixture (zero-area triangles at 0, none at 1e-4), guard mutant killers
    /// (floor removed, comparison flipped, area vs quality swapped), Similarity.All() invariance, and determinism.
    /// </summary>
    public class ReducerMinCollapseQualityDefaultTests
    {
        sealed class SubclassReducer : Reducer
        {
            public SubclassReducer() : base() { }
        }

        sealed class CollapseProbe : Reducer
        {
            public CollapseProbe(DMesh3 m) : base(m) { }
            public bool WouldReject(int a, int b, Vector3d p)
            {
                int eid = mesh.FindEdge(a, b);
                Index2i et = mesh.GetEdgeT(eid);
                begin_quality_check(a, b, et.a, et.b);
                return collapse_creates_flip_or_invalid(a, b, ref p, et.a, et.b)
                    || collapse_creates_flip_or_invalid(b, a, ref p, et.a, et.b);
            }
        }

        // Subdivided box (12 vertices/edge): plain Reducer with MinCollapseTriangleQuality = 0 leaves zero-area
        // crease triangles (area / diag^2 < 1e-12, NotCleanReason "degenerate triangles"); default 1e-4 leaves none.
        static DMesh3 NeedleBox()
        {
            return new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 12,
                NoSharedVertices = false,
            }.Generate().MakeDMesh();
        }

        static int CountNearZeroAreaTriangles(DMesh3 m)
        {
            double d = m.GetBounds().DiagonalLength;
            double thresh = 1e-12 * d * d;
            return m.TriangleIndices().Count(t => m.GetTriArea(t) < thresh);
        }

        static double MinQuality(DMesh3 m)
        {
            double minQ = double.PositiveInfinity;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref a, ref b, ref c);
                double q = MeshRefinerBase.TriangleQuality(ref a, ref b, ref c);
                if (q < minQ) minQ = q;
            }
            return minQ;
        }

        [Fact]
        public void DefaultValue_Is1e4OnReducer_AndZeroOnBaseAndRemesher()
        {
            DMesh3 m = new DMesh3();
            Assert.Equal(1e-4, new Reducer(m).MinCollapseTriangleQuality);
            Assert.Equal(1e-4, new SubclassReducer().MinCollapseTriangleQuality);
            Assert.Equal(0.0, new MeshRefinerBase(m).MinCollapseTriangleQuality);
            Assert.Equal(0.0, new Remesher(m).MinCollapseTriangleQuality);
            Assert.Equal(0.0, new RemesherPro(m).MinCollapseTriangleQuality);
        }

        [Theory]
        [InlineData(true, false)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        public void NeedleFixture_ZeroAreaAtZero_NoneAtDefault1e4(bool preventFoldOver, bool preventSelfIntersections)
        {
            DMesh3 input = NeedleBox();
            int target = (input.TriangleCount / 4) & ~1;

            DMesh3 atZero = new DMesh3(input);
            new Reducer(atZero) {
                MinCollapseTriangleQuality = 0,
                PreventFoldOver = preventFoldOver,
                PreventSelfIntersections = preventSelfIntersections,
            }.ReduceToTriangleCount(target);
            Assert.True(CountNearZeroAreaTriangles(atZero) > 0, "fixture must produce zero-area triangles at 0");
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(atZero, true));

            DMesh3 atDefault = new DMesh3(input);
            var r = new Reducer(atDefault) {
                PreventFoldOver = preventFoldOver,
                PreventSelfIntersections = preventSelfIntersections,
            };
            Assert.Equal(1e-4, r.MinCollapseTriangleQuality);
            r.ReduceToTriangleCount(target);

            Assert.Equal(0, CountNearZeroAreaTriangles(atDefault));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(atDefault, true));
            Assert.True(atDefault.IsClosed());
            Assert.True(atDefault.CheckValidity(false, FailMode.ReturnOnly));
            Assert.All(atDefault.Vertices(), v => Assert.True(v.IsFinite));
            Assert.Equal(target, atDefault.TriangleCount);
            Assert.True(MinQuality(atDefault) >= 1e-4, $"min quality {MinQuality(atDefault):G6}");
        }

        [Fact]
        public void ComparisonGuard_AllowsGoodTrianglesAndImprovingPreExistingSliver_RejectsWorseningSliver()
        {
            // 1. Kills flipping `!(qNew < MinCollapseTriangleQuality)` so good collapses get refused:
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            int sphereTarget = sphere.TriangleCount / 2;
            new Reducer(sphere).ReduceToTriangleCount(sphereTarget);
            Assert.Equal(sphereTarget, sphere.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sphere, true));

            // 2. Kills flipping `!(qNew < TriangleQuality(old))`: build a fan around edge (0, 1) where
            // triangle (0, 2, 3) is a pre-existing sliver with quality ~1.15e-5 < 1e-4.
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 1e-5, 0));
            int v1 = m.AppendVertex(new Vector3d(0, 1.0, 0));
            int v2 = m.AppendVertex(new Vector3d(-1, 0, 0));
            int v3 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 2.0, 0));
            // edge (v0, v1) shared by (v0, v3, v1) and (v0, v1, v2); pre-existing sliver (v0, v2, v3)
            m.AppendTriangle(v0, v3, v1);
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v1, v3, v4);
            m.AppendTriangle(v1, v4, v2);

            Vector3d a0 = m.GetVertex(v0), a2 = m.GetVertex(v2), a3 = m.GetVertex(v3);
            double qOld = MeshRefinerBase.TriangleQuality(ref a0, ref a2, ref a3);
            Assert.True(qOld > 0 && qOld < 1e-4, $"qOld = {qOld:G6}");

            var probe = new CollapseProbe(m);
            // Moving v0 to y = 2e-5 keeps quality below 1e-4 (~2.31e-5) but strictly improves qOld -> MUST be allowed.
            Vector3d better = new Vector3d(0, 2e-5, 0);
            double qBetter = MeshRefinerBase.TriangleQuality(ref better, ref a2, ref a3);
            Assert.True(qBetter > qOld && qBetter < 1e-4);
            Assert.False(probe.WouldReject(v0, v1, better));

            // Moving v0 to y = 1e-6 keeps quality below 1e-4 (~1.15e-6) and worsens qOld -> MUST be rejected.
            Vector3d worse = new Vector3d(0, 1e-6, 0);
            double qWorse = MeshRefinerBase.TriangleQuality(ref worse, ref a2, ref a3);
            Assert.True(qWorse > 0 && qWorse < qOld);
            Assert.True(probe.WouldReject(v0, v1, worse));
        }

        [Fact]
        public void AreaVsQualityGuard_ScaleInvariantAtHugeNeedleAndTinySphere()
        {
            // Kills swapping dimensionless TriangleQuality for raw triangle area:
            // (a) Scaled up by 2^12: a needle with quality ~1e-8 still has raw area >> 1e-4.
            DMesh3 unit = NeedleBox();
            int target = (unit.TriangleCount / 4) & ~1;
            DMesh3 refOut = new DMesh3(unit);
            new Reducer(refOut).ReduceToTriangleCount(target);

            Similarity bigSim = new Similarity("scale 2^12", Math.Pow(2, 12), Matrix3d.Identity, Vector3d.Zero);
            DMesh3 big = Invariance.Transformed(unit, bigSim);
            new Reducer(big).ReduceToTriangleCount(target);
            Assert.Equal(0, CountNearZeroAreaTriangles(big));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(big, true));
            Assert.Equal("", Invariance.Difference(refOut, Invariance.MappedBack(big, bigSim)));

            // (b) Scaled down by 2^-10: every good equilateral triangle has raw area ~1e-7 << 1e-4.
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            int sTarget = sphere.TriangleCount / 2;
            DMesh3 refSphere = new DMesh3(sphere);
            new Reducer(refSphere).ReduceToTriangleCount(sTarget);

            Similarity smallSim = new Similarity("scale 2^-10", Math.Pow(2, -10), Matrix3d.Identity, Vector3d.Zero);
            DMesh3 tiny = Invariance.Transformed(sphere, smallSim);
            new Reducer(tiny).ReduceToTriangleCount(sTarget);
            Assert.Equal(sTarget, tiny.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tiny, true));
            Assert.Equal("", Invariance.Difference(refSphere, Invariance.MappedBack(tiny, smallSim)));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void NeedleFixture_InvariantUnderSimilarityAll(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 input = NeedleBox();
            int target = (input.TriangleCount / 4) & ~1;

            DMesh3 baseline = new DMesh3(input);
            new Reducer(baseline).ReduceToTriangleCount(target);

            DMesh3 transformed = Invariance.Transformed(input, sim);
            new Reducer(transformed).ReduceToTriangleCount(target);

            Assert.Equal(0, CountNearZeroAreaTriangles(transformed));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(transformed, true));
            Assert.True(transformed.IsClosed());
            Assert.True(transformed.CheckValidity(false, FailMode.ReturnOnly));
            Assert.All(transformed.Vertices(), v => Assert.True(v.IsFinite));
            Assert.Equal(target, transformed.TriangleCount);
            Assert.True(MinQuality(transformed) >= 1e-4, $"frame {frame}: min quality {MinQuality(transformed):G6}");

            DMesh3 mapped = Invariance.MappedBack(transformed, sim);
            if (sim.IsExact) {
                Assert.Equal("", Invariance.Difference(baseline, mapped));
            } else {
                double baseVol = ResultChecks.Volume(baseline);
                double mappedVol = ResultChecks.Volume(mapped);
                Assert.True(Math.Abs(mappedVol - baseVol) <= 1e-5 * Math.Abs(baseVol),
                    $"frame {frame}: volume {mappedVol:G8} vs {baseVol:G8}");
                AxisAlignedBox3d b0 = baseline.GetBounds(), b1 = mapped.GetBounds();
                Assert.True(b0.Min.Distance(b1.Min) <= 1e-5 && b0.Max.Distance(b1.Max) <= 1e-5,
                    $"frame {frame}: bounds differ");
            }
        }

        [Fact]
        public void DefaultReducer_RepeatedRunsAndPartitionedReducer_DeterministicAndNeedleFree()
        {
            DMesh3 input = NeedleBox();
            int target = (input.TriangleCount / 4) & ~1;

            DMesh3 r1 = new DMesh3(input), r2 = new DMesh3(input);
            new Reducer(r1).ReduceToTriangleCount(target);
            new Reducer(r2).ReduceToTriangleCount(target);
            Assert.Equal("", Invariance.Difference(r1, r2));

            DMesh3 part1 = new PartitionedReducer() { MaxThreads = 1, MinTriangles = 0 }.Reduce(input, 1e-4);
            DMesh3 part2 = new PartitionedReducer() { MaxThreads = 2, MinTriangles = 0 }.Reduce(input, 1e-4);
            Assert.Equal("", Invariance.Difference(part1, part2));
            Assert.True(part2.TriangleCount < input.TriangleCount, $"{part2.TriangleCount} vs {input.TriangleCount}");
            Assert.Equal(0, CountNearZeroAreaTriangles(part2));
            Assert.True(MinQuality(part2) >= 1e-4, $"min quality {MinQuality(part2):G6}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part2, true));
        }
    }
}
