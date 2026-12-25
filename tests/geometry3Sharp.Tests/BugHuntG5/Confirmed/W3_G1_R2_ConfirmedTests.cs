using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G1_R2_ConfirmedTests
    {
        private sealed class ArrayPointSet : IPointSet
        {
            private readonly Vector3d[] _verts;
            private readonly Vector3f[] _normals;
            private readonly bool[] _valid;
            private readonly bool _hasNormals;
            private int _timestamp;

            public ArrayPointSet(Vector3d[] verts, Vector3f[] normals, bool[] valid, int timestamp = 1)
            {
                _verts = verts;
                _normals = normals;
                _valid = valid;
                _hasNormals = normals != null;
                _timestamp = timestamp;
            }

            public int VertexCount
            {
                get
                {
                    int c = 0;
                    for (int i = 0; i < _valid.Length; ++i)
                        if (_valid[i]) c++;
                    return c;
                }
            }

            public int MaxVertexID { get { return _verts.Length; } }
            public bool HasVertexNormals { get { return _hasNormals; } }
            public bool HasVertexColors { get { return false; } }
            public Vector3d GetVertex(int i) { return _verts[i]; }
            public Vector3f GetVertexNormal(int i) { return _hasNormals ? _normals[i] : Vector3f.AxisY; }
            public Vector3f GetVertexColor(int i) { return Vector3f.One; }
            public bool IsVertex(int vID) { return vID >= 0 && vID < _valid.Length && _valid[vID]; }

            public IEnumerable<int> VertexIndices()
            {
                for (int i = 0; i < _valid.Length; ++i)
                    if (_valid[i]) yield return i;
            }

            public int Timestamp { get { return _timestamp; } }
        }

        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        private static bool IsFinite(Vector3d v)
        {
            return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
        }

        private static DMesh3 MakeRandomPointMesh(int count, int seed, double scale, Vector3d offset)
        {
            var rng = new Random(seed);
            var mesh = new DMesh3(false, false, false, false);
            for (int i = 0; i < count; ++i)
            {
                double x = offset.x + (rng.NextDouble() * 2.0 - 1.0) * scale;
                double y = offset.y + (rng.NextDouble() * 2.0 - 1.0) * scale;
                double z = offset.z + (rng.NextDouble() * 2.0 - 1.0) * scale;
                mesh.AppendVertex(new Vector3d(x, y, z));
            }
            return mesh;
        }

        private static DMesh3 MakeOrientedSphereCloud(int count, double radius, Vector3d center, out double[] areas)
        {
            var mesh = new DMesh3(true, false, false, false);
            areas = new double[count];
            double patchArea = 4.0 * Math.PI * radius * radius / count;
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < count; ++i)
            {
                double y = 1.0 - (2.0 * (i + 0.5)) / count;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                Vector3d n = new Vector3d(Math.Cos(theta) * r, y, Math.Sin(theta) * r);
                Vector3d p = center + radius * n;
                mesh.AppendVertex(new NewVertexInfo(p, new Vector3f(n)));
                areas[i] = patchArea;
            }
            return mesh;
        }

        private static double BruteForcePointWinding(IPointSet ps, Func<int, double> areaF, Vector3d q)
        {
            double sum = 0.0;
            double invFourPi = 1.0 / (4.0 * Math.PI);
            foreach (int vid in ps.VertexIndices())
            {
                Vector3d x = ps.GetVertex(vid);
                if (!IsFinite(x))
                    continue;
                Vector3d dv = x - q;
                double len = dv.Length;
                if (len == 0.0)
                    continue;
                Vector3d n = ps.GetVertexNormal(vid);
                double a = areaF(vid);
                sum += (a * invFourPi) * (n.x * dv.x + n.y * dv.y + n.z * dv.z) / (len * len * len);
            }
            return sum;
        }

        [Fact]
        public void S1_FindNearestPoint_LargeCoordBoxShrinkage_MidpointAndMedian()
        {
            double x0 = 8e8;
            double u = 1.0 / 8388608.0;
            double x1 = x0 + u;

            var mesh = new DMesh3(false, false, false, false);
            for (int k = 0; k < 40; ++k)
                mesh.AppendVertex(new Vector3d(x0 - 10.0, -1.0 + 0.05 * k, 0.0));

            Vector3d pt = new Vector3d(x1, 0.0, 0.0);
            int ptId = mesh.AppendVertex(pt);
            for (int k = 1; k <= 19; ++k)
                mesh.AppendVertex(new Vector3d(x0, -(double)k / 19.0, 0.0));

            Vector3d q = new Vector3d(x1, 4e-8, 0.0);
            mesh.AppendVertex(q);
            for (int k = 1; k <= 19; ++k)
                mesh.AppendVertex(new Vector3d(x1, (double)k / 19.0, 0.0));

            PointAABBTree3.BuildStrategy[] strategies =
            {
                PointAABBTree3.BuildStrategy.TopDownMidpoint,
                PointAABBTree3.BuildStrategy.TopDownMedian
            };

            foreach (var strategy in strategies)
            {
                var tree = new PointAABBTree3(mesh, autoBuild: false);
                tree.Build(strategy);

                int foundDefault = tree.FindNearestPoint(pt);
                Assert.Equal(ptId, foundDefault);

                int foundBounded = tree.FindNearestPoint(pt, 4e-8);
                Assert.Equal(ptId, foundBounded);
            }
        }

        [Fact]
        public void S1_Bounds_ContainsAllPoints_AtLargeCoordinates()
        {
            double x0 = 8e8;
            double x1 = x0 + 1.0 / 8388608.0;
            Vector3d p0 = new Vector3d(x0, 0.0, 0.0);
            Vector3d p1 = new Vector3d(x1, 0.0, 0.0);

            var mesh = new DMesh3(false, false, false, false);
            mesh.AppendVertex(p0);
            mesh.AppendVertex(p1);

            var tree = new PointAABBTree3(mesh, autoBuild: true);
            AxisAlignedBox3d bounds = tree.Bounds;

            Assert.True(bounds.Contains(p0));
            Assert.True(bounds.Contains(p1));
        }

        [Fact]
        public void S2_Build_WithInvalidVertex_DoesNotDuplicateOrLeakVertexZero()
        {
            Vector3d[] vertsA =
            {
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(double.PositiveInfinity, 0.0, 0.0),
                new Vector3d(4.0, 0.0, 0.0)
            };
            Vector3f[] normalsA =
            {
                new Vector3f(1.0f, 0.0f, 0.0f),
                new Vector3f(0.0f, 1.0f, 0.0f),
                new Vector3f(1.0f, 0.0f, 0.0f)
            };
            bool[] validA = { true, true, true };
            var psA = new ArrayPointSet(vertsA, normalsA, validA);

            PointAABBTree3.BuildStrategy[] strategies =
            {
                PointAABBTree3.BuildStrategy.TopDownMidpoint,
                PointAABBTree3.BuildStrategy.TopDownMedian
            };

            foreach (var strategy in strategies)
            {
                var treeA = new PointAABBTree3(psA, autoBuild: false);
                treeA.Build(strategy);

                var visitedA = new List<int>();
                treeA.DoTraversal(new PointAABBTree3.TreeTraversal
                {
                    NextPointF = (vid) => visitedA.Add(vid)
                });

                Assert.Equal(2, visitedA.Count);
                Assert.Contains(0, visitedA);
                Assert.Contains(2, visitedA);

                Vector3d query = new Vector3d(0.0, 0.0, 0.0);
                double expectedW = BruteForcePointWinding(psA, (vid) => 1.0, query);
                double actualW = treeA.FastWindingNumber(query);
                Assert.True(Math.Abs(actualW - expectedW) < 1e-12);
            }

            Vector3d[] vertsB =
            {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(5.0, 0.0, 0.0),
                new Vector3d(double.NaN, 0.0, 0.0)
            };
            bool[] validB = { false, true, true };
            var psB = new ArrayPointSet(vertsB, null, validB);

            foreach (var strategy in strategies)
            {
                var treeB = new PointAABBTree3(psB, autoBuild: false);
                treeB.Build(strategy);

                int nearest = treeB.FindNearestPoint(new Vector3d(0.0, 0.0, 0.0));
                Assert.Equal(1, nearest);

                var visitedB = new List<int>();
                treeB.DoTraversal(new PointAABBTree3.TreeTraversal
                {
                    NextPointF = (vid) => visitedB.Add(vid)
                });
                Assert.Single(visitedB);
                Assert.Equal(1, visitedB[0]);
            }
        }

        [Fact]
        public void S3_Rebuild_DifferentStrategy_InvalidatesFastWindingCache()
        {
            var mesh = new DMesh3(true, false, false, false);
            var areas = new List<double>();

            int rowsA = 15;
            int colsA = 20;
            double areaA = 1.0 / (rowsA * colsA);
            for (int r = 0; r < rowsA; ++r)
            {
                for (int c = 0; c < colsA; ++c)
                {
                    double x = (c + 0.5) / colsA;
                    double y = (r + 0.5) / rowsA;
                    mesh.AppendVertex(new NewVertexInfo(new Vector3d(x, y, 0.0), new Vector3f(0.0f, 0.0f, 1.0f)));
                    areas.Add(areaA);
                }
            }

            int rowsB = 10;
            int colsB = 10;
            double areaB = 1.0 / (rowsB * colsB);
            for (int r = 0; r < rowsB; ++r)
            {
                for (int c = 0; c < colsB; ++c)
                {
                    double x = 5.0 + (c + 0.5) / colsB;
                    double y = (r + 0.5) / rowsB;
                    mesh.AppendVertex(new NewVertexInfo(new Vector3d(x, y, 0.0), new Vector3f(0.0f, 0.0f, -1.0f)));
                    areas.Add(areaB);
                }
            }

            var tree = new PointAABBTree3(mesh, autoBuild: false);
            tree.LeafMaxPointCount = 20;
            tree.FWNAreaEstimateF = (vid) => areas[vid];
            tree.Build(PointAABBTree3.BuildStrategy.TopDownMedian);

            Vector3d[] queries =
            {
                new Vector3d(0.5, 0.5, -2.0),
                new Vector3d(5.5, 0.5, -2.0),
                new Vector3d(3.0, 0.5, -3.0),
                new Vector3d(0.5, 4.0, -2.0)
            };

            foreach (Vector3d q in queries)
                tree.FastWindingNumber(q);

            tree.Build(PointAABBTree3.BuildStrategy.TopDownMidpoint);

            foreach (Vector3d q in queries)
            {
                double expected = BruteForcePointWinding(mesh, (vid) => areas[vid], q);
                double actual = tree.FastWindingNumber(q);
                Assert.True(Math.Abs(actual - expected) < 0.02);
            }
        }

        [Fact]
        public void S3_Rebuild_UpdatedAreaEstimateF_InvalidatesFastWindingCache()
        {
            double[] areas;
            var mesh = MakeOrientedSphereCloud(200, 1.0, Vector3d.Zero, out areas);

            var tree = new PointAABBTree3(mesh, autoBuild: true);
            tree.FWNAreaEstimateF = (vid) => areas[vid];

            Vector3d q = new Vector3d(0.1, -0.05, 0.08);
            double w1 = tree.FastWindingNumber(q);
            Assert.True(Math.Abs(w1 - 1.0) < 0.05);

            tree.FWNAreaEstimateF = (vid) => 3.0 * areas[vid];
            tree.Build();

            double expected2 = BruteForcePointWinding(mesh, (vid) => 3.0 * areas[vid], q);
            double w2 = tree.FastWindingNumber(q);
            Assert.True(Math.Abs(w2 - expected2) < 0.1);
        }

        [Fact]
        public void S4_FindNearestPoint_NegativeAndNaNMaxDist_ReturnsInvalidID()
        {
            var mesh = MakeRandomPointMesh(64, 42, 2.0, Vector3d.Zero);
            var tree = new PointAABBTree3(mesh, autoBuild: true);

            Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero, -5.0));
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero, double.NegativeInfinity));
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero, double.NaN));
        }

        [Fact]
        public void S5_FastWindingNumber_WithoutVertexNormals_ConsistentAcrossTreeDepth()
        {
            var smallMesh = MakeRandomPointMesh(20, 11, 2.0, Vector3d.Zero);
            var smallTree = new PointAABBTree3(smallMesh, autoBuild: true);
            Assert.False(smallMesh.HasVertexNormals);
            Assert.Throws<Exception>(() => smallTree.FastWindingNumber(new Vector3d(0.0, 0.5, 0.0)));

            var mediumMesh = MakeRandomPointMesh(50, 12, 2.0, Vector3d.Zero);
            var mediumTree = new PointAABBTree3(mediumMesh, autoBuild: true);
            Assert.False(mediumMesh.HasVertexNormals);
            Assert.Throws<Exception>(() => mediumTree.FastWindingNumber(new Vector3d(0.0, 0.5, 0.0)));
        }

        [Fact]
        public void S6_DoTraversal_CallsNextBoxFOnRoot_AndPrunesSmallTrees()
        {
            var smallMesh = new DMesh3(false, false, false, false);
            for (int i = 0; i < 10; ++i)
                smallMesh.AppendVertex(new Vector3d(i, i, i));

            var smallTree = new PointAABBTree3(smallMesh, autoBuild: true);
            int smallBoxes = 0;
            int smallPoints = 0;
            bool sawRootSmall = false;
            smallTree.DoTraversal(new PointAABBTree3.TreeTraversal
            {
                NextBoxF = (box, depth) =>
                {
                    smallBoxes++;
                    if (depth == 0) sawRootSmall = true;
                    return false;
                },
                NextPointF = (vid) => smallPoints++
            });

            Assert.True(sawRootSmall);
            Assert.Equal(1, smallBoxes);
            Assert.Equal(0, smallPoints);

            var largeMesh = MakeRandomPointMesh(80, 99, 5.0, new Vector3d(5.0, 5.0, 5.0));
            var largeTree = new PointAABBTree3(largeMesh, autoBuild: true);
            int largeBoxes = 0;
            int largePoints = 0;
            bool sawRootLarge = false;
            largeTree.DoTraversal(new PointAABBTree3.TreeTraversal
            {
                NextBoxF = (box, depth) =>
                {
                    largeBoxes++;
                    if (depth == 0) sawRootLarge = true;
                    return false;
                },
                NextPointF = (vid) => largePoints++
            });

            Assert.True(sawRootLarge);
            Assert.Equal(1, largeBoxes);
            Assert.Equal(0, largePoints);
        }

        [Fact]
        public void S6_TotalVolumeAndExtentSum_IncludeRootBox_SmallAndLargeTrees()
        {
            var cubeCorners = new DMesh3(false, false, false, false);
            for (int ix = 0; ix <= 1; ++ix)
                for (int iy = 0; iy <= 1; ++iy)
                    for (int iz = 0; iz <= 1; ++iz)
                        cubeCorners.AppendVertex(new Vector3d(ix * 10.0, iy * 10.0, iz * 10.0));

            var smallTree = new PointAABBTree3(cubeCorners, autoBuild: true);
            Assert.True(Math.Abs(smallTree.TotalVolume() - 1000.0) < 1e-9);
            Assert.True(Math.Abs(smallTree.TotalExtentSum() - 15.0) < 1e-9);

            var twoClusters = new DMesh3(false, false, false, false);
            for (int i = 0; i < 16; ++i)
                twoClusters.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            for (int i = 0; i < 16; ++i)
                twoClusters.AppendVertex(new Vector3d(10.0, 10.0, 10.0));

            var splitTree = new PointAABBTree3(twoClusters, autoBuild: true);
            Assert.True(Math.Abs(splitTree.TotalVolume() - 1000.0) < 1e-9);
            Assert.True(Math.Abs(splitTree.TotalExtentSum() - 15.0) < 1e-9);
        }

        [Fact]
        public void S7_EmptyPointSet_BoundsIsEmptyAndFinite()
        {
            var empty = new DMesh3(false, false, false, false);
            PointAABBTree3.BuildStrategy[] strategies =
            {
                PointAABBTree3.BuildStrategy.TopDownMidpoint,
                PointAABBTree3.BuildStrategy.TopDownMedian
            };

            foreach (var strategy in strategies)
            {
                var tree = new PointAABBTree3(empty, autoBuild: false);
                tree.Build(strategy);

                Assert.Equal(DMesh3.InvalidID, tree.FindNearestPoint(Vector3d.Zero));
                Assert.Equal(0.0, tree.FastWindingNumber(Vector3d.Zero));

                AxisAlignedBox3d b = tree.Bounds;
                Assert.True(IsFinite(b.Min));
                Assert.True(IsFinite(b.Max));
                Assert.True(IsFinite(b.Center));
                Assert.Equal(AxisAlignedBox3d.Empty, b);
            }
        }
}
}
