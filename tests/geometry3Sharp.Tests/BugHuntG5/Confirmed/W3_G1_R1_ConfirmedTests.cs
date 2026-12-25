using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G1_R1_ConfirmedTests
    {
        private static bool IsFiniteDouble(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }

        private static bool IsFiniteVec(Vector3d v)
        {
            return IsFiniteDouble(v.x) && IsFiniteDouble(v.y) && IsFiniteDouble(v.z);
        }

        private static double BruteForceDipoleSum(
            IPointSet pts,
            Func<int, double> areaF,
            Vector3d query)
        {
            double sum = 0.0;
            double invFourPi = 1.0 / (4.0 * Math.PI);
            foreach (int vid in pts.VertexIndices())
            {
                Vector3d v = pts.GetVertex(vid);
                if (!IsFiniteVec(v))
                    continue;
                Vector3d n = pts.GetVertexNormal(vid);
                double a = areaF(vid);
                Vector3d dv = v - query;
                double len2 = dv.x * dv.x + dv.y * dv.y + dv.z * dv.z;
                if (len2 == 0.0 || a == 0.0)
                    continue;
                double len = Math.Sqrt(len2);
                double len3 = len2 * len;
                double dot = n.x * dv.x + n.y * dv.y + n.z * dv.z;
                sum += (a * invFourPi) * (dot / len3);
            }
            return sum;
        }

        private static DMesh3 BuildLargeZSpanCloud(out int qId, out int pId, out Vector3d pPos)
        {
            double zMin = 1.5 * Math.Pow(2.0, -24);
            double zMax = Math.Pow(2.0, 29);
            double epsX = Math.Pow(2.0, -26);

            DMesh3 mesh = new DMesh3(false, false, false, false);
            for (int i = 0; i < 30; ++i)
                mesh.AppendVertex(new Vector3d(-1.0, 0.0, zMin));
            qId = mesh.AppendVertex(new Vector3d(0.0, 0.0, zMin));
            pPos = new Vector3d(epsX, 0.0, zMin);
            pId = mesh.AppendVertex(pPos);
            for (int i = 0; i < 30; ++i)
                mesh.AppendVertex(new Vector3d(1.0, 0.0, zMax));
            return mesh;
        }

        private static DMesh3 BuildFibonacciSphereCloud(int count, double radius, Vector3d center)
        {
            DMesh3 mesh = new DMesh3(true, false, false, false);
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < count; ++i)
            {
                double y = 1.0 - (2.0 * (i + 0.5)) / count;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                Vector3d n = new Vector3d(Math.Cos(theta) * r, y, Math.Sin(theta) * r);
                Vector3d p = center + radius * n;
                mesh.AppendVertex(new NewVertexInfo(p, (Vector3f)n));
            }
            return mesh;
        }

        [Fact]
        public void FindNearestPoint_LargeZSpan_DoesNotFalselyPruneExactMatch_Midpoint()
        {
            DMesh3 mesh = BuildLargeZSpanCloud(out int qId, out int pId, out Vector3d pPos);
            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: false);
            tree.Build(PointAABBTree3.BuildStrategy.TopDownMidpoint);

            int found = tree.FindNearestPoint(pPos);
            Assert.NotEqual(qId, found);
            Assert.Equal(pId, found);
        }

        [Fact]
        public void FindNearestPoint_LargeZSpan_DoesNotFalselyPruneExactMatch_Median()
        {
            DMesh3 mesh = BuildLargeZSpanCloud(out int qId, out int pId, out Vector3d pPos);
            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: false);
            tree.Build(PointAABBTree3.BuildStrategy.TopDownMedian);

            int found = tree.FindNearestPoint(pPos);
            Assert.NotEqual(qId, found);
            Assert.Equal(pId, found);
        }

        [Fact]
        public void FindNearestPoint_SmallCloudAtLargeOffset_DoesNotFalselyPruneExactMatch()
        {
            double z0 = Math.Pow(2.0, 29);
            double z1 = z0 + 3.0 * Math.Pow(2.0, -23);
            double epsX = Math.Pow(2.0, -25);

            DMesh3 mesh = new DMesh3(false, false, false, false);
            for (int i = 0; i < 30; ++i)
                mesh.AppendVertex(new Vector3d(-1.0, 0.0, z0));
            int qId = mesh.AppendVertex(new Vector3d(0.0, 0.0, z0));
            Vector3d pPos = new Vector3d(epsX, 0.0, z0);
            int pId = mesh.AppendVertex(pPos);
            for (int i = 0; i < 30; ++i)
                mesh.AppendVertex(new Vector3d(1.0, 0.0, z1));

            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: true);
            int found = tree.FindNearestPoint(pPos);
            Assert.NotEqual(qId, found);
            Assert.Equal(pId, found);
        }

        [Fact]
        public void FindNearestPoint_NegativeMaxDist_ReturnsInvalidID()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            Random rng = new Random(101);
            for (int i = 0; i < 50; ++i)
                mesh.AppendVertex(new Vector3d(rng.NextDouble() * 4.0 - 2.0, rng.NextDouble() * 4.0 - 2.0, rng.NextDouble() * 4.0 - 2.0));

            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: true);
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero, -1.0));
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero, -5.0));
        }

        [Fact]
        public void FindNearestPoint_NaNMaxDist_ReturnsInvalidID()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            Random rng = new Random(102);
            for (int i = 0; i < 50; ++i)
                mesh.AppendVertex(new Vector3d(rng.NextDouble() * 4.0 - 2.0, rng.NextDouble() * 4.0 - 2.0, rng.NextDouble() * 4.0 - 2.0));

            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: true);
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero, double.NaN));
        }

        [Fact]
        public void FastWindingNumber_AfterRebuildWithDifferentStrategy_MatchesDirectDipoleSum()
        {
            DMesh3 mesh = new DMesh3(true, false, false, false);
            for (int k = 0; k < 48; ++k)
            {
                double x = k / 47.0;
                double y = ((k % 8) - 3.5) * 0.1;
                double z = ((k / 8) - 2.5) * 0.1;
                mesh.AppendVertex(new NewVertexInfo(new Vector3d(x, y, z), new Vector3f(0.0f, 1.0f, 0.0f)));
            }
            for (int k = 0; k < 16; ++k)
            {
                double x = 9.0 + k / 15.0;
                double y = ((k % 4) - 1.5) * 0.1;
                double z = ((k / 4) - 1.5) * 0.1;
                mesh.AppendVertex(new NewVertexInfo(new Vector3d(x, y, z), new Vector3f(0.0f, 1.0f, 0.0f)));
            }

            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: false);
            tree.LeafMaxPointCount = 16;
            tree.FWNAreaEstimateF = vid => 100.0;
            tree.Build(PointAABBTree3.BuildStrategy.TopDownMedian);

            Vector3d query = new Vector3d(5.0, 50.0, 0.0);
            double expected = BruteForceDipoleSum(mesh, vid => 100.0, query);
            double beforeRebuild = tree.FastWindingNumber(query);
            Assert.True(Math.Abs(beforeRebuild - expected) <= 0.02 * Math.Abs(expected));

            tree.Build(PointAABBTree3.BuildStrategy.TopDownMidpoint);
            double afterRebuild = tree.FastWindingNumber(query);
            Assert.True(Math.Abs(afterRebuild - expected) <= 0.02 * Math.Abs(expected));
        }

        [Fact]
        public void FastWindingNumber_AfterChangingAreaEstimateAndRebuild_UsesNewAreas()
        {
            int count = 128;
            DMesh3 mesh = BuildFibonacciSphereCloud(count, 1.0, Vector3d.Zero);
            double pointArea = (4.0 * Math.PI) / count;

            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: true);
            double defaultResult = tree.FastWindingNumber(Vector3d.Zero);
            Assert.True(defaultResult > 5.0);

            tree.FWNAreaEstimateF = vid => pointArea;
            tree.Build();
            double updatedResult = tree.FastWindingNumber(Vector3d.Zero);
            Assert.True(Math.Abs(updatedResult - 1.0) < 0.05);
        }

        [Fact]
        public void FastWindingNumber_WithoutVertexNormals_ThrowsConsistentlyForSmallPointSet()
        {
            DMesh3 small10 = new DMesh3(false, false, false, false);
            for (int i = 0; i < 10; ++i)
                small10.AppendVertex(new Vector3d(i, 0.0, 0.0));
            PointAABBTree3 tree10 = new PointAABBTree3(small10, autoBuild: true);
            Assert.Throws<Exception>(() => tree10.FastWindingNumber(new Vector3d(0.0, 5.0, 0.0)));

            DMesh3 small40 = new DMesh3(false, false, false, false);
            for (int i = 0; i < 40; ++i)
                small40.AppendVertex(new Vector3d(i, i % 5, i / 5));
            PointAABBTree3 tree40 = new PointAABBTree3(small40, autoBuild: true);
            Assert.Throws<Exception>(() => tree40.FastWindingNumber(new Vector3d(0.0, 5.0, 0.0)));
        }

        [Fact]
        public void DoTraversal_NextBoxFReturnsFalse_VisitsNoPointsEvenOnSmallTree()
        {
            DMesh3 cube = new DMesh3(false, false, false, false);
            for (int ix = 0; ix <= 1; ++ix)
                for (int iy = 0; iy <= 1; ++iy)
                    for (int iz = 0; iz <= 1; ++iz)
                        cube.AppendVertex(new Vector3d(ix * 10.0, iy * 10.0, iz * 10.0));

            PointAABBTree3 tree = new PointAABBTree3(cube, autoBuild: true);
            int boxVisits = 0;
            int pointVisits = 0;
            tree.DoTraversal(new PointAABBTree3.TreeTraversal
            {
                NextBoxF = (box, depth) =>
                {
                    boxVisits++;
                    return false;
                },
                NextPointF = vid => pointVisits++
            });

            Assert.True(boxVisits >= 1);
            Assert.Equal(0, pointVisits);
        }

        [Fact]
        public void TotalVolumeAndTotalExtentSum_SingleLeafCube_IncludeRootBox()
        {
            DMesh3 cube = new DMesh3(false, false, false, false);
            for (int ix = 0; ix <= 1; ++ix)
                for (int iy = 0; iy <= 1; ++iy)
                    for (int iz = 0; iz <= 1; ++iz)
                        cube.AppendVertex(new Vector3d(ix * 10.0, iy * 10.0, iz * 10.0));

            PointAABBTree3 tree = new PointAABBTree3(cube, autoBuild: true);
            Assert.True(Math.Abs(tree.TotalVolume() - 1000.0) < 1e-9);
            Assert.True(Math.Abs(tree.TotalExtentSum() - 15.0) < 1e-9);
        }

        [Fact]
        public void DoTraversal_MultiLevelTree_CallsNextBoxFAtDepthZeroAndIncludesRootInTotalVolume()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            for (int ix = 0; ix < 4; ++ix)
                for (int iy = 0; iy < 4; ++iy)
                    for (int iz = 0; iz < 4; ++iz)
                        mesh.AppendVertex(new Vector3d(ix * (10.0 / 3.0), iy * (10.0 / 3.0), iz * (10.0 / 3.0)));

            PointAABBTree3 tree = new PointAABBTree3(mesh, autoBuild: false);
            tree.LeafMaxPointCount = 16;
            tree.Build();

            int depthZeroCount = 0;
            tree.DoTraversal(new PointAABBTree3.TreeTraversal
            {
                NextBoxF = (box, depth) =>
                {
                    if (depth == 0)
                        depthZeroCount++;
                    return true;
                }
            });

            Assert.Equal(1, depthZeroCount);
            Assert.True(tree.TotalVolume() > tree.Bounds.Volume);
        }

        [Fact]
        public void Bounds_EmptyPointSet_IsFiniteEmptyBoxNotInfiniteWithNaNCenter()
        {
            DMesh3 empty = new DMesh3(false, false, false, false);
            PointAABBTree3 tree = new PointAABBTree3(empty, autoBuild: true);

            AxisAlignedBox3d b = tree.Bounds;
            Assert.Equal(AxisAlignedBox3d.Empty, b);
            Assert.True(IsFiniteVec(b.Min));
            Assert.True(IsFiniteVec(b.Max));
            Assert.True(IsFiniteVec(b.Center));
        }
}
}
