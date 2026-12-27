using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #2429: the measures of lost and added surface leave out the triangles that a repair did not touch, and report the same bit for bit </summary>
    public class MeshRobustRepairUnchangedTests
    {
        static long Bits(double x) { return BitConverter.DoubleToInt64Bits(x); }

        static DMesh3 Ball(double radius = 1, int n = 8)
        {
            return new DMesh3(new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh(), false, MeshComponents.None);
        }

        // a copy with some corners moved, some triangles gone, and a small part more; its vertices and triangles in another order for some seeds
        static DMesh3 Edited(DMesh3 m, int seed)
        {
            var rnd = new Random(seed);
            m = new DMesh3(m);
            double by = Math.Pow(10, -rnd.Next(1, 14));
            for (int k = rnd.Next(6); k > 0; --k) {
                int v = rnd.Next(m.MaxVertexID);
                m.SetVertex(v, (1 + by) * m.GetVertex(v));
            }
            for (int k = rnd.Next(6); k > 0; --k)
                m.RemoveTriangle(m.TriangleIndices().ElementAt(rnd.Next(m.TriangleCount)));
            if (rnd.Next(2) == 0) {
                DMesh3 more = Ball(0.2, 3);
                MeshTransforms.Translate(more, new Vector3d(rnd.NextDouble(), 1.1, 0));
                MeshEditor.Append(m, more);
            }
            return rnd.Next(2) == 0 ? Invariance.Permuted(m, seed) : m;
        }

        static void Same(MeshRobustRepairLostArea.Report all, MeshRobustRepairLostArea.Report some, string what)
        {
            Assert.True(Bits(all.InputArea) == Bits(some.InputArea) && Bits(all.LostArea) == Bits(some.LostArea) && Bits(all.LostOutsideArea) == Bits(some.LostOutsideArea)
                && Bits(all.LostOpenArea) == Bits(some.LostOpenArea) && Bits(all.MovedArea) == Bits(some.MovedArea) && Bits(all.LayerArea) == Bits(some.LayerArea), what + ": area");
            Assert.True(Bits(all.MaxDistance) == Bits(some.MaxDistance), what + ": distance " + all.MaxDistance + ", " + some.MaxDistance);
            Assert.Equal(all.LostTriangles, some.LostTriangles);
        }

        // (60 seeds, in four cases of about 3 s)
        [Theory]
        [InlineData(1)] [InlineData(16)] [InlineData(31)] [InlineData(46)]
        public void TheReportIsTheSameWithoutTheUnchangedTriangles(int first)
        {
            int fewer = 0, lost = 0;
            for (int seed = first; seed < first + 15; ++seed) {
                DMesh3 m = Ball(), e = Edited(m, seed);
                var pair = new MeshRobustRepairLostArea.Unchanged(m, e);
                foreach ((DMesh3 a, DMesh3 b) in new[] { (m, e), (e, m) })
                    foreach (double tolerance in new[] { 0, 1e-15, 1e-9, 1e-3 })
                        foreach (bool farthest in new[] { true, false }) {
                            string what = "seed " + seed + (a == m ? " lost " : " added ") + tolerance + " " + farthest;
                            MeshRobustRepairLostArea.Report all = MeshRobustRepairLostArea.Measure(a, b, tolerance, farthest: farthest), some = MeshRobustRepairLostArea.Measure(a, b, tolerance, farthest: farthest, unchanged: pair);
                            Same(all, some, what);
                            fewer += some.Samples < all.Samples ? 1 : 0;
                            lost += all.LostArea > 0 ? 1 : 0;
                            Same(MeshRobustRepairLostArea.Measure(a, b, tolerance, classify: true, moved: 2 * tolerance, farthest: farthest),
                                MeshRobustRepairLostArea.Measure(a, b, tolerance, classify: true, moved: 2 * tolerance, farthest: farthest, unchanged: pair), what + " sorted");
                        }
            }
            Assert.InRange(fewer, 75, 120);         // (of 240; none with a tolerance below the rounding)
            Assert.InRange(lost, 25, 225);
        }

        [Fact]
        public void WhatIsUnchanged()
        {
            DMesh3 m = Ball(), e = new DMesh3(m);
            e.SetVertex(5, 1.5 * e.GetVertex(5));
            e = Invariance.Permuted(e, 3);
            var pair = new MeshRobustRepairLostArea.Unchanged(m, e);
            int around = m.VtxTrianglesItr(5).Count();
            Assert.Equal(m.TriangleCount - around, pair.Of(m).Count(x => x));
            Assert.Equal(m.TriangleCount - around, pair.Of(e).Count(x => x));
            foreach (int t in m.VtxTrianglesItr(5))
                Assert.False(pair.Of(m)[t]);
            Assert.Null(pair.Of(new DMesh3(m)));
            // (a mesh that has changed since is asked for in full)
            e.SetVertex(0, 1.1 * e.GetVertex(0));
            Assert.Null(pair.Of(m));
            Same(MeshRobustRepairLostArea.Measure(m, e, 1e-6), MeshRobustRepairLostArea.Measure(m, e, 1e-6, unchanged: pair), "changed since");
        }

        static string Numbers(MeshRobustRepair r)
        {
            return string.Join(" ", new[] { r.LostArea, r.LostAreaShare, r.LostOutsideArea, r.LostAreaMaxDistance, r.LostSurfaceShare, r.LostOpenSurfaceShare, r.AddedSurfaceShare, r.FilledSpaceShare }.Select(x => Bits(x).ToString("x")))
                + " " + r.ResultLosses + " " + r.ResultPath + " " + string.Join(",", r.LostTriangleIds ?? new List<int>());
        }
        static MeshRobustRepair Repair(DMesh3 m, bool filledSpace)
        {
            return new MeshRobustRepair(m) { MarkLostSurface = true, MeasureAddedSurface = true, MeasureFilledSpace = filledSpace, MeasureResultVolumeIoU = true, MeasureLostArea = true };
        }

        // (the filled space is not measured with the unchanged triangles and takes most of the time of these small repairs: once for each path)
        [Theory]
        [InlineData(1, MeshRobustRepair.ResultPaths.PassThrough, true)]
        [InlineData(2, MeshRobustRepair.ResultPaths.PassThrough, false)]
        [InlineData(3, MeshRobustRepair.ResultPaths.ExactResolve, true)]
        [InlineData(4, MeshRobustRepair.ResultPaths.Repair, true)]
        [InlineData(5, MeshRobustRepair.ResultPaths.Repair, false)]
        [InlineData(6, MeshRobustRepair.ResultPaths.ExactResolve, false)]
        [InlineData(7, MeshRobustRepair.ResultPaths.Repair, false)]
        [InlineData(8, MeshRobustRepair.ResultPaths.Repair, false)]
        [InlineData(9, MeshRobustRepair.ResultPaths.ExactResolve, false)]
        [InlineData(10, MeshRobustRepair.ResultPaths.Repair, false)]
        [InlineData(11, MeshRobustRepair.ResultPaths.Repair, false)]
        [InlineData(12, MeshRobustRepair.ResultPaths.ExactResolve, false)]
        public void ARepairReportsTheSame(int seed, MeshRobustRepair.ResultPaths path, bool filledSpace)
        {
            DMesh3 m = seed == 1 ? Ball() : Edited(Ball(), seed);
            if (seed % 3 == 0) {            // (two bodies that cross)
                DMesh3 other = Ball(0.7);
                MeshTransforms.Translate(other, new Vector3d(1, 0.1, 0.05));
                MeshEditor.Append(m, other);
            }
            MeshRobustRepair r = Repair(new DMesh3(m), filledSpace), full = Repair(new DMesh3(m), filledSpace);
            r.Apply();
            try {
                MeshRobustRepair.DisableApplyCacheOnThisThread = true;
                full.Apply();
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = false;
            }
            Assert.Equal(path, r.ResultPath);
            Assert.True(r.Mesh.IsSameMesh(full.Mesh, true, Epsilon: 0));
            Assert.Equal(Numbers(full), Numbers(r));
            string first = Numbers(r);
            r.Mesh = new DMesh3(m);         // (used again)
            r.Apply();
            Assert.Equal(first, Numbers(r));
            foreach (Similarity s in Similarity.All().Where(s => s.IsExact)) {
                MeshRobustRepair scaled = Repair(Invariance.Transformed(m, s), filledSpace);
                scaled.Apply();
                Assert.Equal(Bits(r.AddedSurfaceShare), Bits(scaled.AddedSurfaceShare));
                Assert.Equal(Bits(r.LostAreaShare), Bits(scaled.LostAreaShare));
                Assert.Equal(Bits(r.LostSurfaceShare), Bits(scaled.LostSurfaceShare));
            }
        }
    }
}
