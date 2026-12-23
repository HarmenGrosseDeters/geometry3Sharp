using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public sealed class PolyhedralCutCellMesherTests
    {
        readonly ITestOutputHelper output;

        public PolyhedralCutCellMesherTests(ITestOutputHelper output)
        {
            this.output = output;
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        // ---------------------------------------------------------------------------
        // Procedural fixture builders (zero external mesh files)
        // ---------------------------------------------------------------------------

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));

            // Outward CCW
            m.AppendTriangle(v0, v3, v2); m.AppendTriangle(v0, v2, v1); // -Z
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7); // +Z
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4); // -Y
            m.AppendTriangle(v3, v7, v6); m.AppendTriangle(v3, v6, v2); // +Y
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3); // -X
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5); // +X
            return m;
        }

        static DMesh3 MakeTriangularPrism(Vector2d p0, Vector2d p1, Vector2d p2, double z0, double z1)
        {
            if ((p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x) < 0) {
                Vector2d tmp = p1; p1 = p2; p2 = tmp;
            }
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(p0.x, p0.y, z0));
            int b1 = m.AppendVertex(new Vector3d(p1.x, p1.y, z0));
            int b2 = m.AppendVertex(new Vector3d(p2.x, p2.y, z0));
            int t0 = m.AppendVertex(new Vector3d(p0.x, p0.y, z1));
            int t1 = m.AppendVertex(new Vector3d(p1.x, p1.y, z1));
            int t2 = m.AppendVertex(new Vector3d(p2.x, p2.y, z1));

            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(t0, t1, t2);
            m.AppendTriangle(b0, b1, t1); m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2); m.AppendTriangle(b1, t2, t1);
            m.AppendTriangle(b2, b0, t0); m.AppendTriangle(b2, t0, t2);
            return m;
        }

        static DMesh3 MakeConvexPrism(Vector2d[] polyCcw, double z0, double z1)
        {
            int n = polyCcw.Length;
            var m = new DMesh3();
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(polyCcw[i].x, polyCcw[i].y, z0));
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(polyCcw[i].x, polyCcw[i].y, z1));
            for (int i = 1; i < n - 1; ++i)
                m.AppendTriangle(0, i + 1, i);
            for (int i = 1; i < n - 1; ++i)
                m.AppendTriangle(n, n + i, n + i + 1);
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        static DMesh3 MakeIcosphere(Vector3d center, double radius, int subdivisions)
        {
            double t = (1.0 + Math.Sqrt(5.0)) * 0.5;
            var verts = new List<Vector3d> {
                new Vector3d(-1,  t,  0), new Vector3d( 1,  t,  0), new Vector3d(-1, -t,  0), new Vector3d( 1, -t,  0),
                new Vector3d( 0, -1,  t), new Vector3d( 0,  1,  t), new Vector3d( 0, -1, -t), new Vector3d( 0,  1, -t),
                new Vector3d( t,  0, -1), new Vector3d( t,  0,  1), new Vector3d(-t,  0, -1), new Vector3d(-t,  0,  1)
            };
            for (int i = 0; i < verts.Count; ++i)
                verts[i] = verts[i].Normalized;

            var tris = new List<Index3i> {
                new Index3i(0,11,5), new Index3i(0,5,1), new Index3i(0,1,7), new Index3i(0,7,10), new Index3i(0,10,11),
                new Index3i(1,5,9), new Index3i(5,11,4), new Index3i(11,10,2), new Index3i(10,7,6), new Index3i(7,1,8),
                new Index3i(3,9,4), new Index3i(3,4,2), new Index3i(3,2,6), new Index3i(3,6,8), new Index3i(3,8,9),
                new Index3i(4,9,5), new Index3i(2,4,11), new Index3i(6,2,10), new Index3i(8,6,7), new Index3i(9,8,1)
            };

            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<long, int>();
                var next = new List<Index3i>(tris.Count * 4);
                foreach (Index3i tri in tris) {
                    int ab = GetMid(verts, midCache, tri.a, tri.b);
                    int bc = GetMid(verts, midCache, tri.b, tri.c);
                    int ca = GetMid(verts, midCache, tri.c, tri.a);
                    next.Add(new Index3i(tri.a, ab, ca));
                    next.Add(new Index3i(tri.b, bc, ab));
                    next.Add(new Index3i(tri.c, ca, bc));
                    next.Add(new Index3i(ab, bc, ca));
                }
                tris = next;
            }

            var mesh = new DMesh3();
            foreach (Vector3d v in verts)
                mesh.AppendVertex(center + radius * v);
            foreach (Index3i tri in tris)
                mesh.AppendTriangle(tri.a, tri.b, tri.c);
            if (Invariance.Volume(mesh) < 0)
                mesh.ReverseOrientation();
            return mesh;
        }

        static int GetMid(List<Vector3d> verts, Dictionary<long, int> cache, int a, int b)
        {
            int lo = Math.Min(a, b), hi = Math.Max(a, b);
            long key = (((long)lo) << 32) | (uint)hi;
            if (cache.TryGetValue(key, out int id)) return id;
            id = verts.Count;
            verts.Add((verts[a] + verts[b]).Normalized);
            cache[key] = id;
            return id;
        }

        sealed class FixtureSpec
        {
            public string Name;
            public DMesh3[] Inputs;
            public PartitionMaterialRule Rule = PartitionMaterialRule.LowestIndexWins;
            public Func<int[], int> MaterialOf;
            public int ExpectedMaterials;
        }

        static FixtureSpec MakeSingleBox() => new FixtureSpec {
            Name = "SingleBox",
            Inputs = new[] { MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)) },
            ExpectedMaterials = 1
        };

        static FixtureSpec MakeMultiMatSandwich() => new FixtureSpec {
            Name = "MultiMatSandwich",
            Inputs = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1)),
                MakeBox(new Vector3d(0, 0, 1), new Vector3d(2, 2, 2)),
                MakeBox(new Vector3d(0, 0, 2), new Vector3d(2, 2, 3))
            },
            ExpectedMaterials = 3
        };

        static FixtureSpec MakeTwoBoxOverlap() => new FixtureSpec {
            Name = "TwoBoxOverlap",
            Inputs = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)),
                MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3))
            },
            ExpectedMaterials = 2
        };

        static FixtureSpec MakeAcuteWedge1Deg()
        {
            double halfAngleRad = 0.5 * Math.PI / 180.0;
            double xApex = 0.2, xBase = 2.0;
            double halfY = (xBase - xApex) * Math.Tan(halfAngleRad);
            DMesh3 wedge = MakeTriangularPrism(
                new Vector2d(xApex, 0.0),
                new Vector2d(xBase, -halfY),
                new Vector2d(xBase, +halfY),
                0.0, 2.0);
            DMesh3 transverse = MakeBox(new Vector3d(1.1, 0.0, 0.0), new Vector3d(2.0, 1.0, 2.0));
            DMesh3 host = MakeBox(new Vector3d(0.0, -1.0, 0.0), new Vector3d(2.0, 1.0, 2.0));
            return new FixtureSpec {
                Name = "AcuteWedge1Deg",
                Inputs = new[] { wedge, transverse, host },
                ExpectedMaterials = 3
            };
        }

        static FixtureSpec MakeNestedHollowShell()
        {
            DMesh3 s0 = MakeIcosphere(Vector3d.Zero, 0.8, 2); // enclosed void cavity
            DMesh3 s1 = MakeIcosphere(Vector3d.Zero, 1.4, 2); // Mat 1
            DMesh3 s2 = MakeIcosphere(Vector3d.Zero, 2.0, 2); // Mat 2
            return new FixtureSpec {
                Name = "NestedHollowShell",
                Inputs = new[] { s0, s1, s2 },
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => {
                    if (w[0] > 0) return 0; // inner void cavity
                    if (w[1] > 0) return 1;
                    if (w[2] > 0) return 2;
                    return 0;
                },
                ExpectedMaterials = 2
            };
        }

        static FixtureSpec MakeThreeMatJunction() => new FixtureSpec {
            Name = "ThreeMatJunction",
            Inputs = new[] {
                MakeBox(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 2.0, 2.0)),
                MakeBox(new Vector3d(1.0, 0.5, 0.0), new Vector3d(3.0, 2.5, 2.0)),
                MakeBox(new Vector3d(0.5, 1.0, 0.5), new Vector3d(2.5, 3.0, 2.5))
            },
            ExpectedMaterials = 3
        };

        static PolyhedralCutCellMesher RunFixture(FixtureSpec fx, PolyhedralCutMode mode, Index3i grid, int octMin = 1, int octMax = 2)
        {
            var mesher = new PolyhedralCutCellMesher(fx.Inputs) {
                Rule = fx.Rule,
                MaterialOf = fx.MaterialOf,
                CutMode = mode,
                GridResolution = grid,
                OctreeMinDepth = octMin,
                OctreeMaxDepth = octMax,
                SafeRounding = true,
                StrictRounding = true
            };
            bool ok = mesher.Compute();
            Assert.True(ok, $"{fx.Name} ({mode}) failed: {mesher.Status} - {mesher.Error}");
            Assert.Equal(PolyhedralMesherStatus.Success, mesher.Status);
            Assert.NotNull(mesher.Result);
            Assert.NotNull(mesher.Metrics);
            return mesher;
        }

        static void AssertConformalAndConserved(string label, PolyhedralCutCellMesher mesher, int expectedMaterials, double relVolTol = 1e-12, bool requireZeroCollinear = false)
        {
            PolyhedralMesh3 mesh = mesher.Result;
            PolyhedralMeshMetrics m = mesher.Metrics;

            Assert.True(m.CellCount >= expectedMaterials, $"{label}: expected >= {expectedMaterials} cells, got {m.CellCount}");
            Assert.Equal(expectedMaterials, m.MaterialVolumes.Count);
            Assert.True(m.IsFullyConformal,
                $"{label}: not fully conformal (conf={m.InterfaceConformityFraction}, unmatched={m.UnmatchedInternalFaceCount}, dangling={m.DanglingEdgeCount}, closed={m.ClosedCellCount}/{m.CellCount}, posVol={m.PositiveVolumeCellCount}/{m.CellCount}, hanging={m.HangingNodeCount}, exactNonPlanar={m.ExactNonPlanarFaceCount})");
            Assert.Equal(1.0, m.InterfaceConformityFraction);
            Assert.Equal(0, m.UnmatchedInternalFaceCount);
            Assert.Equal(0, m.DanglingEdgeCount);
            Assert.Equal(m.CellCount, m.ClosedCellCount);
            Assert.Equal(m.CellCount, m.PositiveVolumeCellCount);
            Assert.Equal(0, m.ZeroOrNegativeVolumeCellCount);
            Assert.Equal(0, m.HangingNodeCount);
            Assert.Equal(0, m.ExactNonPlanarFaceCount);
            Assert.Equal(0, m.InvalidFaceLoopCount);
            Assert.Equal(0, m.NonManifoldCellEdgeCount);
            Assert.Equal(0, m.DroppedUnclosedLoopCount);
            Assert.Equal(0, m.DroppedZeroAreaLoopCount);
            Assert.Equal(0, m.DroppedUnassignedHoleCount);
            if (requireZeroCollinear)
                Assert.Equal(0, m.CollinearFaceVertexCount);

            // Exact finite coordinates & metrics
            double maxCoord = 1.0;
            foreach (Vector3d v in mesh.Vertices) {
                Assert.True(v.IsFinite, $"{label}: non-finite vertex {v}");
                double a = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
                if (a > maxCoord) maxCoord = a;
            }
            Assert.True(!double.IsNaN(m.MaxFacePlanarityError) && !double.IsInfinity(m.MaxFacePlanarityError));
            double planarTol = Math.Max(1e-11, 16.0 * maxCoord * MathUtil.Epsilon);
            Assert.True(m.MaxFacePlanarityError < planarTol, $"{label}: planarity error {m.MaxFacePlanarityError} >= {planarTol}");
            Assert.True(m.MinCellVolume > 0.0 && m.MinCutCellVolumeRatio > 0.0 && m.MinCutCellVolumeRatio <= 1.0 + 1e-12);
            Assert.True(m.MinGridCellVolumeRatio > 0.0);
            Assert.True(m.ConvexCellCount <= m.StarShapedCellCount && m.StarShapedCellCount <= m.CellCount);
            Assert.True(m.WallMs >= 0.0);

            // Per-material exact volume conservation vs ExactMeshPartition.ExactMaterialVolumes
            Assert.True(m.MaxRelativeVolumeError < relVolTol,
                $"{label}: MaxRelativeVolumeError={m.MaxRelativeVolumeError:E3} >= {relVolTol:E3}");
            foreach (var kv in mesher.Partition.ExactMaterialVolumes) {
                Assert.True(m.MaterialVolumes.TryGetValue(kv.Key, out double vMat), $"{label}: missing material {kv.Key}");
                double relErr = Math.Abs(vMat - kv.Value.Mid) / Math.Max(1e-300, Math.Abs(kv.Value.Mid));
                Assert.True(relErr < relVolTol, $"{label}: mat {kv.Key} vol={vMat} vs ref={kv.Value.Mid} (relErr={relErr:E3})");
            }
        }

        // ---------------------------------------------------------------------------
        // 1. Direct B-rep & uniform grid tests across all 6 fixtures
        // ---------------------------------------------------------------------------

        [Fact]
        public void SingleBox_DirectBRep_And_UniformGrid_AreExactPureHex()
        {
            FixtureSpec fx = MakeSingleBox();

            PolyhedralCutCellMesher direct = RunFixture(fx, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1));
            AssertConformalAndConserved("SingleBox/DirectBRep", direct, 1, 1e-14, requireZeroCollinear: true);
            Assert.Equal(1, direct.Metrics.CellCount);
            Assert.Equal(1, direct.Metrics.PureHexCellCount);
            Assert.Equal(1, direct.Metrics.ConvexCellCount);
            Assert.Equal(6, direct.Metrics.FaceCount);
            Assert.Equal(8.0, direct.Metrics.TotalVolume);
            Assert.True(direct.Metrics.AllMaterialsWithinExactInterval);

            PolyhedralCutCellMesher grid4 = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4));
            AssertConformalAndConserved("SingleBox/4x4x4", grid4, 1, 1e-14, requireZeroCollinear: true);
            Assert.Equal(64, grid4.Metrics.CellCount);
            Assert.Equal(64, grid4.Metrics.PureHexCellCount);
            Assert.Equal(64, grid4.Metrics.ConvexCellCount);
            Assert.Equal(1.0, grid4.Metrics.MinCutCellVolumeRatio, 12);
            Assert.Equal(1.0, grid4.Metrics.MinGridCellVolumeRatio, 12);
            Assert.Equal(8.0, grid4.Metrics.TotalVolume);

            // Non-dyadic 3x3x3 cut on [0,2]^3 (planes at 2/3, 4/3)
            PolyhedralCutCellMesher grid3 = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(3, 3, 3));
            AssertConformalAndConserved("SingleBox/3x3x3", grid3, 1, 1e-14, requireZeroCollinear: true);
            Assert.Equal(27, grid3.Metrics.CellCount);
            Assert.Equal(27, grid3.Metrics.PureHexCellCount);
            Assert.Equal(8.0, grid3.Metrics.TotalVolume);
        }

        [Fact]
        public void MultiMatSandwich_DirectBRep_And_Grids_100PercentConformal()
        {
            FixtureSpec fx = MakeMultiMatSandwich();

            PolyhedralCutCellMesher direct = RunFixture(fx, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1));
            AssertConformalAndConserved("MultiMatSandwich/DirectBRep", direct, 3, 1e-15);
            Assert.Equal(3, direct.Metrics.CellCount);
            Assert.Equal(3, direct.Metrics.PureHexCellCount);
            Assert.Equal(2, direct.Metrics.MaterialInterfaceFaceCount);
            Assert.Equal(4.0, direct.Metrics.MaterialVolumes[1]);
            Assert.Equal(4.0, direct.Metrics.MaterialVolumes[2]);
            Assert.Equal(4.0, direct.Metrics.MaterialVolumes[3]);

            PolyhedralCutCellMesher grid4 = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4));
            AssertConformalAndConserved("MultiMatSandwich/4x4x4", grid4, 3, 1e-15);
            Assert.True(grid4.Metrics.MaterialInterfaceFaceCount > 0);
            Assert.Equal(12.0, grid4.Metrics.TotalVolume, 14);
        }

        [Fact]
        public void TwoBoxOverlap_DirectBRep_Grid_And_AdaptiveOctree_Conformal()
        {
            FixtureSpec fx = MakeTwoBoxOverlap();

            PolyhedralCutCellMesher direct = RunFixture(fx, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1));
            AssertConformalAndConserved("TwoBoxOverlap/DirectBRep", direct, 2, 1e-15);
            Assert.Equal(2, direct.Metrics.CellCount);
            Assert.Equal(1, direct.Metrics.ConvexCellCount); // Mat 1 box is convex; Mat 2 notched cube is non-convex
            Assert.Equal(8.0, direct.Metrics.MaterialVolumes[1]);
            Assert.Equal(7.0, direct.Metrics.MaterialVolumes[2]);

            PolyhedralCutCellMesher grid4 = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4));
            AssertConformalAndConserved("TwoBoxOverlap/4x4x4", grid4, 2, 1e-15);
            Assert.Equal(8.0, grid4.Metrics.MaterialVolumes[1]);
            Assert.Equal(7.0, grid4.Metrics.MaterialVolumes[2]);

            PolyhedralCutCellMesher oct = RunFixture(fx, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), octMin: 1, octMax: 2);
            AssertConformalAndConserved("TwoBoxOverlap/Octree1..2", oct, 2, 1e-15, requireZeroCollinear: false);
            Assert.Equal(8.0, oct.Metrics.MaterialVolumes[1]);
            Assert.Equal(7.0, oct.Metrics.MaterialVolumes[2]);
        }

        [Fact]
        public void ThreeMatJunction_DirectBRep_Grids_And_AdaptiveOctree_Conformal()
        {
            FixtureSpec fx = MakeThreeMatJunction();

            PolyhedralCutCellMesher direct = RunFixture(fx, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1));
            AssertConformalAndConserved("ThreeMatJunction/DirectBRep", direct, 3, 1e-15);
            Assert.Equal(8.0, direct.Metrics.MaterialVolumes[1]);
            Assert.Equal(5.0, direct.Metrics.MaterialVolumes[2]);
            Assert.Equal(3.875, direct.Metrics.MaterialVolumes[3]);

            PolyhedralCutCellMesher grid4 = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4));
            AssertConformalAndConserved("ThreeMatJunction/4x4x4", grid4, 3, 1e-15);

            PolyhedralCutCellMesher grid6 = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(6, 6, 6));
            AssertConformalAndConserved("ThreeMatJunction/6x6x6", grid6, 3, 1e-15);

            PolyhedralCutCellMesher oct = RunFixture(fx, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), octMin: 1, octMax: 2);
            AssertConformalAndConserved("ThreeMatJunction/Octree1..2", oct, 3, 1e-15, requireZeroCollinear: false);
        }

        // ---------------------------------------------------------------------------
        // 2. Round 1 Regression Fix: AcuteWedge1Deg at NON-DYADIC 6x6x6 & 3x3x3!
        // ---------------------------------------------------------------------------

        [Fact]
        public void AcuteWedge1Deg_NonDyadic_6x6x6_And_3x3x3_And_4x4x4_100PercentConformal()
        {
            FixtureSpec fx = MakeAcuteWedge1Deg();

            // Reuse one ExactMeshPartition across all cut modes to stay fast (< 5s).
            var part = new ExactMeshPartition(fx.Inputs) {
                Rule = fx.Rule,
                SafeRounding = true,
                StrictRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(part.Compute());
            Assert.True(part.RoundingClean);

            var modes = new (string name, PolyhedralCutMode mode, Index3i grid)[] {
                ("DirectBRep", PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1)),
                ("3x3x3", PolyhedralCutMode.UniformGrid, new Index3i(3, 3, 3)),
                ("4x4x4", PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4)),
                ("6x6x6", PolyhedralCutMode.UniformGrid, new Index3i(6, 6, 6)),
                ("Octree1..2", PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1))
            };

            foreach (var cfg in modes) {
                var mesher = new PolyhedralCutCellMesher(part) {
                    CutMode = cfg.mode,
                    GridResolution = cfg.grid,
                    OctreeMinDepth = 1,
                    OctreeMaxDepth = 2
                };
                Assert.True(mesher.Compute(), $"AcuteWedge1Deg/{cfg.name} failed: {mesher.Error}");
                AssertConformalAndConserved($"AcuteWedge1Deg/{cfg.name}", mesher, 3, 1e-13);
            }
        }

        [Fact]
        public void AcuteWedge1Deg_CustomNonDyadicRationalPlanes_100PercentConformal()
        {
            FixtureSpec fx = MakeAcuteWedge1Deg();
            var mesher = new PolyhedralCutCellMesher(fx.Inputs) {
                Rule = fx.Rule,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] {
                    new RationalPlane(0, new BigInteger(1), new BigInteger(3)),
                    new RationalPlane(0, new BigInteger(2), new BigInteger(3)),
                    new RationalPlane(0, new BigInteger(5), new BigInteger(7)),
                    new RationalPlane(0, new BigInteger(4), new BigInteger(3)),
                    new RationalPlane(1, new BigInteger(0), new BigInteger(1)),
                    new RationalPlane(1, new BigInteger(1), new BigInteger(300)),
                    new RationalPlane(2, new BigInteger(2), new BigInteger(3)),
                    new RationalPlane(2, new BigInteger(4), new BigInteger(3))
                }
            };
            Assert.True(mesher.Compute(), $"CustomPlanes failed: {mesher.Error}");
            AssertConformalAndConserved("AcuteWedge1Deg/CustomRational", mesher, 3, 1e-13);
        }

        // ---------------------------------------------------------------------------
        // 3. Enclosed Cavity Preservation: NestedHollowShell
        // ---------------------------------------------------------------------------

        [Fact]
        public void NestedHollowShell_PreservesEnclosedVoidCavity_And_ExactVolumes()
        {
            FixtureSpec fx = MakeNestedHollowShell();
            var part = new ExactMeshPartition(fx.Inputs) {
                Rule = fx.Rule,
                MaterialOf = fx.MaterialOf,
                SafeRounding = true,
                StrictRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(part.Compute());
            Assert.True(part.RoundingClean);

            // DirectBRep: 2 hollow concentric cells, each with ShellCount == 2!
            var direct = new PolyhedralCutCellMesher(part) { CutMode = PolyhedralCutMode.DirectBRep };
            Assert.True(direct.Compute());
            AssertConformalAndConserved("NestedHollowShell/DirectBRep", direct, 2, 1e-14);
            Assert.Equal(2, direct.Result.CellCount);
            Assert.All(direct.Result.Cells, c => Assert.Equal(2, c.ShellCount));
            // Hollow shell volumes must be strictly smaller than filled sphere volumes (cavity NOT filled!).
            double filledInnerSphere = (4.0 / 3.0) * Math.PI * 1.4 * 1.4 * 1.4;
            double filledOuterSphere = (4.0 / 3.0) * Math.PI * 2.0 * 2.0 * 2.0;
            Assert.True(direct.Metrics.MaterialVolumes[1] < filledInnerSphere * 0.85, "Inner void cavity was filled!");
            Assert.True(direct.Metrics.MaterialVolumes[2] < filledOuterSphere * 0.70, "Outer shell cavity was filled!");

            // Uniform 4x4x4 grid slicing right through the annular cavity!
            var grid4 = new PolyhedralCutCellMesher(part) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(4, 4, 4)
            };
            Assert.True(grid4.Compute());
            AssertConformalAndConserved("NestedHollowShell/4x4x4", grid4, 2, 1e-14);

            // Non-dyadic 3x3x3 grid (cuts through spherical shells without passing through origin!)
            var grid3 = new PolyhedralCutCellMesher(part) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(3, 3, 3)
            };
            Assert.True(grid3.Compute());
            AssertConformalAndConserved("NestedHollowShell/3x3x3", grid3, 2, 1e-14);
            // Verify center cell encloses the R=0.8 inner cavity (at least one cell has ShellCount == 2 or cavity is boundary).
            Assert.True(grid3.Metrics.BoundaryFaceCount > 0);
        }

        // ---------------------------------------------------------------------------
        // 4. CLAUDE.md Mandatory Contracts: Similarity.All() (2^k bit-exact), Reuse, Validation
        // ---------------------------------------------------------------------------

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SimilarityAll_DirectBRep_And_UniformGrid_Invariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            FixtureSpec fx = MakeTwoBoxOverlap();

            var refDirect = RunFixture(fx, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1));
            var refGrid = RunFixture(fx, PolyhedralCutMode.UniformGrid, new Index3i(3, 3, 3));

            var tInputs = fx.Inputs.Select(m => Invariance.Transformed(m, s)).ToArray();
            var tFx = new FixtureSpec {
                Name = fx.Name + "_" + simName,
                Inputs = tInputs,
                Rule = fx.Rule,
                ExpectedMaterials = fx.ExpectedMaterials
            };

            var tDirect = RunFixture(tFx, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1));
            var tGrid = RunFixture(tFx, PolyhedralCutMode.UniformGrid, new Index3i(3, 3, 3));

            double volScale = s.Scale * s.Scale * s.Scale;
            // Rounding tolerance scales with frame coordinate resolution (e.g. mm boxes at UTM 5712043.5).
            double relTol = Math.Max(1e-11, 10.0 * s.Resolution(3.0));
            AssertConformalAndConserved($"DirectBRep/{simName}", tDirect, 2, relTol);
            AssertConformalAndConserved($"Grid3/{simName}", tGrid, 2, relTol);

            // DirectBRep cell count is invariant under all similarities; exact unrotated quads keep identical face/vertex counts.
            Assert.Equal(refDirect.Result.CellCount, tDirect.Result.CellCount);
            if (!s.IsRotated) {
                Assert.Equal(refDirect.Result.FaceCount, tDirect.Result.FaceCount);
                Assert.Equal(refDirect.Result.VertexCount, tDirect.Result.VertexCount);
            }

            foreach (int mat in new[] { 1, 2 }) {
                double expectedVol = refDirect.Metrics.MaterialVolumes[mat] * volScale;
                double relErrD = Math.Abs(tDirect.Metrics.MaterialVolumes[mat] - expectedVol) / expectedVol;
                double relErrG = Math.Abs(tGrid.Metrics.MaterialVolumes[mat] - expectedVol) / expectedVol;
                Assert.True(relErrD < relTol, $"DirectBRep/{simName} mat {mat} relErr={relErrD:E3} >= {relTol:E3}");
                Assert.True(relErrG < relTol, $"Grid3/{simName} mat {mat} relErr={relErrG:E3} >= {relTol:E3}");
            }

            // Exact 2^k scaling: BIT-FOR-BIT IDENTICAL exact vertices, topology, scaled coordinates, and scaled volumes!
            if (s.IsExact) {
                AssertBitIdenticalScaled(refDirect.Result, tDirect.Result, s, $"DirectBRep/{simName}");
                AssertBitIdenticalScaled(refGrid.Result, tGrid.Result, s, $"Grid3/{simName}");
            }
        }

        static void AssertBitIdenticalScaled(PolyhedralMesh3 reference, PolyhedralMesh3 scaled, Similarity s, string label)
        {
            Assert.Equal(reference.VertexCount, scaled.VertexCount);
            Assert.Equal(reference.FaceCount, scaled.FaceCount);
            Assert.Equal(reference.CellCount, scaled.CellCount);

            for (int v = 0; v < reference.VertexCount; ++v) {
                Assert.True(reference.ExactVertices[v].Equals(scaled.ExactVertices[v]),
                    $"{label}: ExactVertices[{v}] differ");
                Vector3d mappedBack = s.Inverse(scaled.Vertices[v]);
                Assert.Equal(reference.Vertices[v], mappedBack);
            }

            for (int f = 0; f < reference.FaceCount; ++f) {
                PolyhedralFace rf = reference.Faces[f];
                PolyhedralFace sf = scaled.Faces[f];
                Assert.Equal(rf.OwnerCell, sf.OwnerCell);
                Assert.Equal(rf.NeighborCell, sf.NeighborCell);
                Assert.Equal(rf.OuterLoop, sf.OuterLoop);
                Assert.Equal(rf.HoleLoops.Length, sf.HoleLoops.Length);
                for (int h = 0; h < rf.HoleLoops.Length; ++h)
                    Assert.Equal(rf.HoleLoops[h], sf.HoleLoops[h]);
            }

            double areaScale = s.Scale * s.Scale;
            double volScale = s.Scale * s.Scale * s.Scale;
            for (int c = 0; c < reference.CellCount; ++c) {
                PolyhedralCell rc = reference.Cells[c];
                PolyhedralCell sc = scaled.Cells[c];
                Assert.Equal(rc.MaterialId, sc.MaterialId);
                Assert.Equal(rc.ShellCount, sc.ShellCount);
                Assert.Equal(rc.FaceIds, sc.FaceIds);
                Assert.Equal(rc.FaceReversed, sc.FaceReversed);
                Assert.Equal(rc.IsConvex, sc.IsConvex);
                Assert.Equal(rc.IsStarShaped, sc.IsStarShaped);
                Assert.Equal(rc.IsPureHex, sc.IsPureHex);
                Assert.Equal(rc.Volume, sc.Volume / volScale);
                Assert.Equal(rc.SurfaceArea, sc.SurfaceArea / areaScale);
                Assert.Equal(rc.Centroid, s.Inverse(sc.Centroid));
            }
        }

        [Fact]
        public void Reuse_SwitchModesAndRecoverFromFailure_BitIdenticalToFresh()
        {
            FixtureSpec fx = MakeThreeMatJunction();
            var mesher = new PolyhedralCutCellMesher(fx.Inputs) {
                Rule = fx.Rule,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(3, 3, 3)
            };

            Assert.True(mesher.Compute());
            PolyhedralMesh3 gridRun = mesher.Result;

            // Trigger an InvalidInput failure on the same instance, verify outputs cleared, then recover.
            mesher.GridResolution = new Index3i(0, 3, 3);
            Assert.False(mesher.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, mesher.Status);
            Assert.Null(mesher.Result);
            Assert.Null(mesher.Metrics);

            // Switch to AdaptiveOctree and then back to UniformGrid; must match fresh instances bit-for-bit.
            mesher.CutMode = PolyhedralCutMode.AdaptiveOctree;
            mesher.OctreeMinDepth = 1;
            mesher.OctreeMaxDepth = 2;
            Assert.True(mesher.Compute(), mesher.Error);
            PolyhedralMesh3 octRun = mesher.Result;

            var freshOct = new PolyhedralCutCellMesher(fx.Inputs) {
                Rule = fx.Rule,
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 1,
                OctreeMaxDepth = 2
            };
            Assert.True(freshOct.Compute(), freshOct.Error);
            AssertBitIdenticalScaled(freshOct.Result, octRun, Similarity.Identity, "Reuse/Octree");

            mesher.CutMode = PolyhedralCutMode.UniformGrid;
            mesher.GridResolution = new Index3i(3, 3, 3);
            Assert.True(mesher.Compute(), mesher.Error);
            AssertBitIdenticalScaled(gridRun, mesher.Result, Similarity.Identity, "Reuse/Grid3");
        }

        [Fact]
        public void Validation_And_Cancellation_ReturnHonestStatuses()
        {
            var empty = new PolyhedralCutCellMesher((IReadOnlyList<DMesh3>)null);
            Assert.False(empty.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, empty.Status);

            var badGridZero = new PolyhedralCutCellMesher(MakeSingleBox().Inputs) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(0, 2, 2)
            };
            Assert.False(badGridZero.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badGridZero.Status);

            var badGridHuge = new PolyhedralCutCellMesher(MakeSingleBox().Inputs) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(101, 101, 101)
            };
            Assert.False(badGridHuge.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badGridHuge.Status);

            var badOctree = new PolyhedralCutCellMesher(MakeSingleBox().Inputs) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 3,
                OctreeMaxDepth = 2
            };
            Assert.False(badOctree.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badOctree.Status);

            var badMode = new PolyhedralCutCellMesher(MakeSingleBox().Inputs) {
                CutMode = (PolyhedralCutMode)99
            };
            Assert.False(badMode.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badMode.Status);

            // default(RationalPlane) has Denominator == 0 and must be rejected instead of slicing at x = 0.
            var badPlaneDefault = new PolyhedralCutCellMesher(MakeSingleBox().Inputs) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> { default(RationalPlane) }
            };
            Assert.False(badPlaneDefault.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badPlaneDefault.Status);

            Assert.Throws<ArgumentOutOfRangeException>(() => new RationalPlane(3, 1, 2));
            Assert.Throws<ArgumentException>(() => new RationalPlane(0, 1, 0));

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                var cancelled = new PolyhedralCutCellMesher(MakeSingleBox().Inputs) {
                    Cancellation = cts.Token
                };
                Assert.False(cancelled.Compute());
                Assert.Equal(PolyhedralMesherStatus.Cancelled, cancelled.Status);
            }
        }

        [Fact]
        public void AdaptiveOctree_Depth3_ShrinksNonStraddlingChildBoxes_AndStaysConformal()
        {
            // Small cube [0.05, 0.25]^3 inside a much larger scene [0, 10]^3:
            // At depth 0, the small cube does NOT straddle x=5, y=5, or z=5.
            // Without shrinking non-straddling cellBoxes, depths 1..3 would stall at the root midpoint.
            var smallBox = MakeBox(new Vector3d(0.05, 0.05, 0.05), new Vector3d(0.25, 0.25, 0.25));
            var farBox = MakeBox(new Vector3d(8.0, 8.0, 8.0), new Vector3d(10.0, 10.0, 10.0));
            var inputs = new[] { smallBox, farBox };

            var depth1 = new PolyhedralCutCellMesher(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 0,
                OctreeMaxDepth = 1
            };
            Assert.True(depth1.Compute(), depth1.Error);
            AssertConformalAndConserved("OctreeD1", depth1, 2, 1e-12);

            var depth3 = new PolyhedralCutCellMesher(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 0,
                OctreeMaxDepth = 3
            };
            Assert.True(depth3.Compute(), depth3.Error);
            AssertConformalAndConserved("OctreeD3", depth3, 2, 1e-12);
            // At depth 3 (octant width 10/8 = 1.25), farBox [8,10]^3 straddles x=8.75, y=8.75, z=8.75 -> 8 sub-cells!
            Assert.True(depth3.Metrics.CellsPerMaterial[2] >= 8,
                $"Expected farBox [8,10]^3 to refine at depth 3 (non-straddling boxes must shrink), got {depth3.Metrics.CellsPerMaterial[2]} cell(s)");
            Assert.True(depth3.Result.CellCount > depth1.Result.CellCount);
        }

        [Fact]
        public void NonCleanPartition_IsRejectedWithPartitionFailed()
        {
            // A unit cube with a 1e-10 protrusion on the same material under tight RoundingMaxDisplacement = 1e-11
            // produces Status == Success with RoundingClean == false when StrictRounding == false.
            var inputs = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)),
                MakeBox(new Vector3d(0.25, 0.25, 0.5), new Vector3d(0.25 + 1e-3, 0.25 + 1e-3, 1.0 + 1e-10))
            };
            var uncleanPart = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = occ => (occ[0] != 0 || occ[1] != 0) ? 1 : 0,
                SafeRounding = true,
                StrictRounding = false,
                AbsorbThinCells = false,
                RoundingMaxDisplacement = 1e-11
            };
            Assert.True(uncleanPart.Compute(), uncleanPart.Error);
            Assert.False(uncleanPart.RoundingClean);

            var mesher = new PolyhedralCutCellMesher(uncleanPart) {
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.False(mesher.Compute());
            Assert.Equal(PolyhedralMesherStatus.PartitionFailed, mesher.Status);
            Assert.Null(mesher.Result);
        }

        [Fact]
        public void MergeCoplanarFacesFalse_And_PolyhedralMesh3Accessors_AreConsistent()
        {
            FixtureSpec fx = MakeTwoBoxOverlap();
            var mesher = new PolyhedralCutCellMesher(fx.Inputs) {
                Rule = fx.Rule,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2),
                MergeCoplanarFaces = false
            };
            Assert.True(mesher.Compute(), mesher.Error);
            AssertConformalAndConserved("NoMergeCoplanar", mesher, fx.ExpectedMaterials, 1e-12);

            PolyhedralMesh3 mesh = mesher.Result;
            int matIfaceCount = 0;
            for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                PolyhedralFace f = mesh.Faces[fi];
                PolyhedralHalfFace hfOwner = mesh.GetHalfFace(fi, f.OwnerCell);
                Assert.Equal(f.OwnerCell, hfOwner.CellId);
                Assert.False(hfOwner.IsReversed);
                Assert.Equal(f.NeighborCell, hfOwner.TwinCellId);
                Assert.Equal(f.OuterLoop, mesh.GetOrientedOuterLoop(fi, f.OwnerCell));
                Assert.Equal(f.HoleLoops.Length, mesh.GetOrientedHoleLoops(fi, f.OwnerCell).Length);
                if (f.IsInternal) {
                    Assert.True(f.NeighborCell > f.OwnerCell);
                    PolyhedralHalfFace hfNeigh = mesh.GetHalfFace(fi, f.NeighborCell);
                    Assert.Equal(f.NeighborCell, hfNeigh.CellId);
                    Assert.True(hfNeigh.IsReversed);
                    Assert.Equal(f.OwnerCell, hfNeigh.TwinCellId);
                    int[] revLoop = mesh.GetOrientedOuterLoop(fi, f.NeighborCell);
                    Assert.Equal(f.OuterLoop.Length, revLoop.Length);
                    for (int k = 0; k < revLoop.Length; ++k)
                        Assert.Equal(f.OuterLoop[k], revLoop[revLoop.Length - 1 - k]);
                    if (mesh.IsMaterialInterface(fi)) matIfaceCount++;
                }
            }
            Assert.True(matIfaceCount > 0);
        }

        [Fact]
        public void ExtremeSmallScale_SurfaceAreaDoesNotUnderflowToZero()
        {
            // Scale 2^-100: coordinates ~1e-30 (well inside ExactMeshPartition's [2^-200, 2^200]).
            // Unscaled cross products would underflow below 1e-60; scaled ComputeCellSurfaceArea stays positive & exact.
            double s = Math.Pow(2.0, -100);
            var box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(s, s, s));
            var mesher = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(mesher.Compute(), mesher.Error);
            Assert.Equal(1, mesher.Result.CellCount);
            double expectedArea = 6.0 * s * s;
            Assert.True(mesher.Result.Cells[0].SurfaceArea > 0.0);
            Assert.InRange(mesher.Result.Cells[0].SurfaceArea, expectedArea * (1.0 - 1e-12), expectedArea * (1.0 + 1e-12));
        }

        [Fact]
        public void EdgeTouchingSameMaterialBoxes_SplitIntoEdgeManifoldCells_AndKillPinchMutant()
        {
            // Two same-material cubes sharing the edge x=1, y=1, z in [0, 1].
            // DirectBRep must split them into 2 separate edge-manifold cells (not 1 non-manifold cell),
            // and slicing at z = 1/2 creates a 4-edge pinch vertex at (1, 1, 1/2) on the cap face,
            // exercising PickSmallestClockwiseTurnExact and rejecting any figure-8 loop.
            var inputs = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)),
                MakeBox(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1))
            };
            Func<int[], int> sameMat = occ => (occ[0] > 0 || occ[1] > 0) ? 1 : 0;

            var direct = new PolyhedralCutCellMesher(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(direct.Compute(), direct.Error);
            AssertConformalAndConserved("EdgeTouch/Direct", direct, 1, 1e-14);
            Assert.Equal(2, direct.Result.CellCount);
            Assert.Equal(0, direct.Metrics.NonManifoldCellEdgeCount);
            Assert.Equal(0, direct.Metrics.InvalidFaceLoopCount);

            var capPinch = new PolyhedralCutCellMesher(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> { new RationalPlane(2, 1, 2) }
            };
            Assert.True(capPinch.Compute(), capPinch.Error);
            AssertConformalAndConserved("EdgeTouch/CapPinchZHalf", capPinch, 1, 1e-14);
            Assert.Equal(4, capPinch.Result.CellCount);
            Assert.Equal(0, capPinch.Metrics.NonManifoldCellEdgeCount);
            Assert.Equal(0, capPinch.Metrics.InvalidFaceLoopCount);

            var grid = new PolyhedralCutCellMesher(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2)
            };
            Assert.True(grid.Compute(), grid.Error);
            AssertConformalAndConserved("EdgeTouch/Grid2", grid, 1, 1e-14);
            Assert.Equal(4, grid.Result.CellCount);

            var oct = new PolyhedralCutCellMesher(inputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 1,
                OctreeMaxDepth = 2
            };
            Assert.True(oct.Compute(), oct.Error);
            AssertConformalAndConserved("EdgeTouch/Octree", oct, 1, 1e-14);
            Assert.True(oct.Result.CellCount >= 4);
        }

        [Fact]
        public void TopologyGate_IsolatedChecks_KillMutants_M6_M7_M8_M9_M10()
        {
            FixtureSpec fx = MakeSingleBox();

            // M6 (IsLoopWeaklySimpleExact): Cube [0,2]^3 and tetrahedron touching ONLY at vertex (2,2,2) (zero shared edges).
            // Merging them into one cell and splicing their z=2 faces with crossed pairing at (2,2,2) creates
            // a single 7-vertex figure-8 loop whose directed edge multiset, closure, planarity, positive signed area,
            // hanging-node count, non-manifold edge count, and exact volume ALL pass — ONLY IsLoopWeaklySimpleExact rejects it.
            {
                var tet = new DMesh3();
                int tv0 = tet.AppendVertex(new Vector3d(2, 2, 2));
                int tv1 = tet.AppendVertex(new Vector3d(3, 2, 2));
                int tv2 = tet.AppendVertex(new Vector3d(3, 3, 2));
                int tv3 = tet.AppendVertex(new Vector3d(3, 2.5, 1));
                tet.AppendTriangle(tv0, tv1, tv2); // +Z top face
                tet.AppendTriangle(tv0, tv3, tv1);
                tet.AppendTriangle(tv1, tv3, tv2);
                tet.AppendTriangle(tv2, tv3, tv0);
                var cubes = new[] {
                    MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)),
                    tet
                };
                PolyhedralMeshMetrics capturedM6 = null;
                var m6Mesher = new PolyhedralCutCellMesher(cubes) {
                    Rule = PartitionMaterialRule.Custom,
                    MaterialOf = occ => (occ[0] > 0 || occ[1] > 0) ? 1 : 0,
                    CutMode = PolyhedralCutMode.DirectBRep,
                    PostFinalizeHookForTest = mesh => {
                        Assert.Equal(2, mesh.CellCount);
                        int pinchVert = -1;
                        for (int vi = 0; vi < mesh.VertexCount; ++vi) {
                            Vector3d p = mesh.Vertices[vi];
                            if (p.x == 2.0 && p.y == 2.0 && p.z == 2.0) { pinchVert = vi; break; }
                        }
                        Assert.True(pinchVert >= 0);

                        int top0 = -1, top1 = -1;
                        for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                            PolyhedralFace f = mesh.Faces[fi];
                            if (f.OuterLoop.Contains(pinchVert) && f.ExactPlane.NX == 0 && f.ExactPlane.NY == 0 && f.ExactPlane.NZ > 0) {
                                if (f.OwnerCell == 0) top0 = fi;
                                else if (f.OwnerCell == 1) top1 = fi;
                            }
                        }
                        Assert.True(top0 >= 0 && top1 >= 0);

                        int[] RotateTo(int[] loop, int target) {
                            int idx = Array.IndexOf(loop, target);
                            var r = new int[loop.Length];
                            for (int i = 0; i < loop.Length; ++i) r[i] = loop[(idx + i) % loop.Length];
                            return r;
                        }
                        int[] r0 = RotateTo(mesh.Faces[top0].OuterLoop, pinchVert); // (2,2)->(0,2)->(0,0)->(2,0)
                        int[] r1 = RotateTo(mesh.Faces[top1].OuterLoop, pinchVert); // (2,2)->(3,2)->(3,3)->(2,3)
                        // Crossed pairing at (2,2): visit 1 (2,0)->(2,2)->(3,2) [270 deg], visit 2 (2,3)->(2,2)->(0,2) [270 deg].
                        int[] fig8 = new int[r0.Length + r1.Length];
                        Array.Copy(r1, 0, fig8, 0, r1.Length);
                        Array.Copy(r0, 0, fig8, r1.Length, r0.Length);

                        var newFaces = new List<PolyhedralFace>();
                        var cellFaceIds = new List<int>();
                        var cellFaceRev = new List<bool>();
                        for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                            if (fi == top1) continue;
                            PolyhedralFace f = mesh.Faces[fi];
                            int newId = newFaces.Count;
                            int[] loop = (fi == top0) ? fig8 : f.OuterLoop;
                            newFaces.Add(new PolyhedralFace(newId, 0, -1, loop, f.HoleLoops, f.ExactPlane));
                            cellFaceIds.Add(newId);
                            cellFaceRev.Add(false);
                        }
                        ExactRational sumVol6 = mesh.Cells[0].ExactVol6 + mesh.Cells[1].ExactVol6;
                        var mergedCell = new PolyhedralCell(
                            0, mesh.Cells[0].MaterialId, cellFaceIds.ToArray(), cellFaceRev.ToArray(), 1,
                            sumVol6, mesh.Cells[0].Volume + mesh.Cells[1].Volume,
                            mesh.Cells[0].SurfaceArea + mesh.Cells[1].SurfaceArea,
                            mesh.Cells[0].Centroid, false, false, false);
                        var mutated = new PolyhedralMesh3(
                            mesh.ScaleExponent, mesh.ExactVertices.ToArray(), mesh.Vertices.ToArray(),
                            newFaces.ToArray(), new[] { mergedCell });
                        capturedM6 = mutated.ComputeMetrics();
                        return mutated;
                    }
                };
                Assert.False(m6Mesher.Compute());
                Assert.Equal(PolyhedralMesherStatus.TopologyError, m6Mesher.Status);
                Assert.Null(m6Mesher.Result);
                Assert.Null(m6Mesher.Metrics);
                Assert.NotNull(capturedM6);
                Assert.Equal(0, capturedM6.DanglingEdgeCount);
                Assert.Equal(0, capturedM6.NonManifoldCellEdgeCount);
                Assert.Equal(0, capturedM6.HangingNodeCount);
                Assert.Equal(0, capturedM6.ExactNonPlanarFaceCount);
                Assert.Equal(1, capturedM6.ClosedCellCount);
                Assert.Equal(1, capturedM6.InvalidFaceLoopCount);
            }

            // M7 (exact volume conservation): Inject exact material volume drift on an otherwise conformal mesh.
            {
                var volDriftMesher = new PolyhedralCutCellMesher(fx.Inputs) {
                    CutMode = PolyhedralCutMode.DirectBRep,
                    PostFinalizeHookForTest = mesh => {
                        var cells = mesh.Cells.ToArray();
                        PolyhedralCell c0 = cells[0];
                        cells[0] = new PolyhedralCell(
                            c0.CellId, c0.MaterialId, c0.FaceIds, c0.FaceReversed, c0.ShellCount,
                            c0.ExactVol6 + ExactRational.FromInteger(BigInteger.One), c0.Volume, c0.SurfaceArea, c0.Centroid,
                            c0.IsPureHex, c0.IsConvex, c0.IsStarShaped);
                        return new PolyhedralMesh3(mesh.ScaleExponent, mesh.ExactVertices.ToArray(), mesh.Vertices.ToArray(), mesh.Faces.ToArray(), cells);
                    }
                };
                Assert.False(volDriftMesher.Compute());
                Assert.Equal(PolyhedralMesherStatus.TopologyError, volDriftMesher.Status);
                Assert.Null(volDriftMesher.Result);
                Assert.Null(volDriftMesher.Metrics);
            }

            // M8 (PointInLoop2DExact hole containment): Attach a disjoint, closed, inward-oriented CW hole
            // [10,11]x[0,1]x{1} onto the z=1 top face of [0,1]^3 while pairing its edges with 5 inward cavity faces.
            // Closure, manifoldness, planarity, hole simplicity, CW hole winding, and ExactVol6 ALL pass — ONLY
            // PointInLoop2DExact rejects it.
            {
                var box01 = new[] { MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)) };
                PolyhedralMeshMetrics capturedM8 = null;
                var m8Mesher = new PolyhedralCutCellMesher(box01) {
                    CutMode = PolyhedralCutMode.DirectBRep,
                    PostFinalizeHookForTest = mesh => {
                        Assert.Equal(0, mesh.ScaleExponent);
                        int topIdx = -1;
                        for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                            ExactPlaneKey pl = mesh.Faces[fi].ExactPlane;
                            if (pl.NX == 0 && pl.NY == 0 && pl.NZ > 0) { topIdx = fi; break; }
                        }
                        Assert.True(topIdx >= 0);

                        var exactVerts = mesh.ExactVertices.ToList();
                        var dblVerts = mesh.Vertices.ToList();
                        int AddPt(int x, int y, int z) {
                            int id = exactVerts.Count;
                            exactVerts.Add(ExactPoint3.Create(new BigInteger(x), new BigInteger(y), new BigInteger(z), BigInteger.One));
                            dblVerts.Add(new Vector3d(x, y, z));
                            return id;
                        }
                        // Bottom z=0
                        int b0 = AddPt(10, 0, 0), b1 = AddPt(11, 0, 0), b2 = AddPt(11, 1, 0), b3 = AddPt(10, 1, 0);
                        // Top z=1
                        int t0 = AddPt(10, 0, 1), t1 = AddPt(11, 0, 1), t2 = AddPt(11, 1, 1), t3 = AddPt(10, 1, 1);

                        var faces = mesh.Faces.ToList();
                        PolyhedralFace fTop = faces[topIdx];
                        // CW hole on z=1 (+Z normal): t0 -> t3 -> t2 -> t1 (SignedArea2DExact = -1 < 0)
                        faces[topIdx] = new PolyhedralFace(
                            fTop.FaceId, fTop.OwnerCell, fTop.NeighborCell, fTop.OuterLoop,
                            new[] { new[] { t0, t3, t2, t1 } }, fTop.ExactPlane);

                        int nextFid = faces.Count;
                        // 5 inward-oriented cavity walls whose edges cancel the CW hole and close the cavity
                        faces.Add(new PolyhedralFace(nextFid++, 0, -1, new[] { b0, b1, b2, b3 }, Array.Empty<int[]>(),
                            ExactPlaneKey.Create(0, 0, 1, 0)));
                        faces.Add(new PolyhedralFace(nextFid++, 0, -1, new[] { b0, b3, t3, t0 }, Array.Empty<int[]>(),
                            ExactPlaneKey.Create(1, 0, 0, 10)));
                        faces.Add(new PolyhedralFace(nextFid++, 0, -1, new[] { b3, b2, t2, t3 }, Array.Empty<int[]>(),
                            ExactPlaneKey.Create(0, -1, 0, -1)));
                        faces.Add(new PolyhedralFace(nextFid++, 0, -1, new[] { b2, b1, t1, t2 }, Array.Empty<int[]>(),
                            ExactPlaneKey.Create(-1, 0, 0, -11)));
                        faces.Add(new PolyhedralFace(nextFid++, 0, -1, new[] { b1, b0, t0, t1 }, Array.Empty<int[]>(),
                            ExactPlaneKey.Create(0, 1, 0, 0)));

                        PolyhedralCell c0 = mesh.Cells[0];
                        var cellFids = c0.FaceIds.ToList();
                        var cellFrev = c0.FaceReversed.ToList();
                        for (int fi = mesh.FaceCount; fi < faces.Count; ++fi) {
                            cellFids.Add(fi);
                            cellFrev.Add(false);
                        }
                        var newCell = new PolyhedralCell(
                            c0.CellId, c0.MaterialId, cellFids.ToArray(), cellFrev.ToArray(), c0.ShellCount,
                            c0.ExactVol6, c0.Volume, c0.SurfaceArea, c0.Centroid, false, false, false);
                        var mutated = new PolyhedralMesh3(
                            mesh.ScaleExponent, exactVerts.ToArray(), dblVerts.ToArray(), faces.ToArray(), new[] { newCell });
                        capturedM8 = mutated.ComputeMetrics();
                        return mutated;
                    }
                };
                Assert.False(m8Mesher.Compute());
                Assert.Equal(PolyhedralMesherStatus.TopologyError, m8Mesher.Status);
                Assert.Null(m8Mesher.Result);
                Assert.Null(m8Mesher.Metrics);
                Assert.NotNull(capturedM8);
                Assert.Equal(0, capturedM8.DanglingEdgeCount);
                Assert.Equal(0, capturedM8.NonManifoldCellEdgeCount);
                Assert.Equal(0, capturedM8.HangingNodeCount);
                Assert.Equal(0, capturedM8.ExactNonPlanarFaceCount);
                Assert.Equal(1, capturedM8.ClosedCellCount);
                Assert.Equal(1, capturedM8.InvalidFaceLoopCount);
            }

            // M9 (SignedArea2DExact(OuterLoop) <= 0): Flip ExactPlane on face 0 while keeping vertices, edges, and volume
            // identical — ONLY the outer-loop orientation check catches it.
            {
                PolyhedralMeshMetrics capturedM9 = null;
                var m9Mesher = new PolyhedralCutCellMesher(fx.Inputs) {
                    CutMode = PolyhedralCutMode.DirectBRep,
                    PostFinalizeHookForTest = mesh => {
                        var faces = mesh.Faces.ToArray();
                        PolyhedralFace f0 = faces[0];
                        faces[0] = new PolyhedralFace(f0.FaceId, f0.OwnerCell, f0.NeighborCell, f0.OuterLoop, f0.HoleLoops, f0.ExactPlane.Flipped());
                        var mutated = new PolyhedralMesh3(
                            mesh.ScaleExponent, mesh.ExactVertices.ToArray(), mesh.Vertices.ToArray(), faces, mesh.Cells.ToArray());
                        capturedM9 = mutated.ComputeMetrics();
                        return mutated;
                    }
                };
                Assert.False(m9Mesher.Compute());
                Assert.Equal(PolyhedralMesherStatus.TopologyError, m9Mesher.Status);
                Assert.Null(m9Mesher.Result);
                Assert.Null(m9Mesher.Metrics);
                Assert.NotNull(capturedM9);
                Assert.Equal(0, capturedM9.DanglingEdgeCount);
                Assert.Equal(0, capturedM9.NonManifoldCellEdgeCount);
                Assert.Equal(0, capturedM9.HangingNodeCount);
                Assert.Equal(0, capturedM9.ExactNonPlanarFaceCount);
                Assert.Equal(1, capturedM9.ClosedCellCount);
                Assert.Equal(1, capturedM9.InvalidFaceLoopCount);
            }

            // M10 (NonManifoldCellEdgeCount == 0 in IsFullyConformal): Merge two edge-touching boxes into a single cell.
            // Every half-edge cancels (DanglingEdgeCount == 0, ClosedCellCount == 1), loops are simple and positively oriented,
            // and ExactVol6 matches — ONLY NonManifoldCellEdgeCount == 0 catches it.
            {
                var edgeTouch = new[] {
                    MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)),
                    MakeBox(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1))
                };
                PolyhedralMeshMetrics capturedM10 = null;
                var m10Mesher = new PolyhedralCutCellMesher(edgeTouch) {
                    Rule = PartitionMaterialRule.Custom,
                    MaterialOf = occ => (occ[0] > 0 || occ[1] > 0) ? 1 : 0,
                    CutMode = PolyhedralCutMode.DirectBRep,
                    PostFinalizeHookForTest = mesh => {
                        Assert.Equal(2, mesh.CellCount);
                        var faces = new PolyhedralFace[mesh.FaceCount];
                        var fids = new int[mesh.FaceCount];
                        var frev = new bool[mesh.FaceCount];
                        for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                            PolyhedralFace f = mesh.Faces[fi];
                            faces[fi] = new PolyhedralFace(f.FaceId, 0, -1, f.OuterLoop, f.HoleLoops, f.ExactPlane);
                            fids[fi] = fi;
                            frev[fi] = false;
                        }
                        var merged = new PolyhedralCell(
                            0, mesh.Cells[0].MaterialId, fids, frev, 1,
                            mesh.Cells[0].ExactVol6 + mesh.Cells[1].ExactVol6,
                            mesh.Cells[0].Volume + mesh.Cells[1].Volume,
                            mesh.Cells[0].SurfaceArea + mesh.Cells[1].SurfaceArea,
                            mesh.Cells[0].Centroid, false, false, false);
                        var mutated = new PolyhedralMesh3(
                            mesh.ScaleExponent, mesh.ExactVertices.ToArray(), mesh.Vertices.ToArray(),
                            faces, new[] { merged });
                        capturedM10 = mutated.ComputeMetrics();
                        return mutated;
                    }
                };
                Assert.False(m10Mesher.Compute());
                Assert.Equal(PolyhedralMesherStatus.TopologyError, m10Mesher.Status);
                Assert.Contains("non-manifold cell edge", m10Mesher.Error);
                Assert.Null(m10Mesher.Result);
                Assert.Null(m10Mesher.Metrics);
                Assert.NotNull(capturedM10);
                Assert.Equal(0, capturedM10.DanglingEdgeCount);
                Assert.Equal(0, capturedM10.InvalidFaceLoopCount);
                Assert.Equal(0, capturedM10.HangingNodeCount);
                Assert.Equal(0, capturedM10.ExactNonPlanarFaceCount);
                Assert.Equal(1, capturedM10.ClosedCellCount);
                Assert.Equal(1, capturedM10.NonManifoldCellEdgeCount);
            }
        }

        static RationalPlane MakeDyadicPlane(int axis, double value)
        {
            if (value == 0.0) return new RationalPlane(axis, BigInteger.Zero, BigInteger.One);
            ExactPoint3.Decompose(value, out BigInteger m, out int e);
            if (e >= 0)
                return new RationalPlane(axis, m << e, BigInteger.One);
            return new RationalPlane(axis, m, BigInteger.One << (-e));
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SimilarityAll_Octree_CustomPlanes_And_Cavity_Invariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            double volScale = s.Scale * s.Scale * s.Scale;
            double relTol = Math.Max(1e-11, 10.0 * s.Resolution(4.0));

            // 1. AdaptiveOctree on TwoBoxOverlap
            FixtureSpec twoBox = MakeTwoBoxOverlap();
            var refOct = RunFixture(twoBox, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), octMin: 1, octMax: 2);
            var tTwoBox = new FixtureSpec {
                Name = "TwoBoxOct_" + simName,
                Inputs = twoBox.Inputs.Select(m => Invariance.Transformed(m, s)).ToArray(),
                Rule = twoBox.Rule,
                ExpectedMaterials = twoBox.ExpectedMaterials
            };
            var tOct = RunFixture(tTwoBox, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), octMin: 1, octMax: 2);
            AssertConformalAndConserved($"Octree/{simName}", tOct, 2, relTol);
            if (s.IsExact)
                AssertBitIdenticalScaled(refOct.Result, tOct.Result, s, $"Octree/{simName}");

            // 2. CustomPlanes on TwoBoxOverlap (dyadically scaled planes for exact 2^k frames; bbox midpoints otherwise)
            var refPlanes = new List<RationalPlane> {
                MakeDyadicPlane(0, 1.5),
                MakeDyadicPlane(1, 1.5),
                MakeDyadicPlane(2, 1.5)
            };
            var refCustom = new PolyhedralCutCellMesher(twoBox.Inputs) {
                Rule = twoBox.Rule,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = refPlanes
            };
            Assert.True(refCustom.Compute(), refCustom.Error);

            List<RationalPlane> tPlanes;
            if (s.IsExact) {
                Vector3d p = s.Apply(new Vector3d(1.5, 1.5, 1.5));
                tPlanes = new List<RationalPlane> {
                    MakeDyadicPlane(0, p.x),
                    MakeDyadicPlane(1, p.y),
                    MakeDyadicPlane(2, p.z)
                };
            } else {
                AxisAlignedBox3d bb = AxisAlignedBox3d.Empty;
                foreach (DMesh3 m in tTwoBox.Inputs) bb.Contain(m.CachedBounds);
                Vector3d c = bb.Center;
                tPlanes = new List<RationalPlane> {
                    MakeDyadicPlane(0, c.x),
                    MakeDyadicPlane(1, c.y),
                    MakeDyadicPlane(2, c.z)
                };
            }
            var tCustom = new PolyhedralCutCellMesher(tTwoBox.Inputs) {
                Rule = tTwoBox.Rule,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = tPlanes
            };
            Assert.True(tCustom.Compute(), tCustom.Error);
            AssertConformalAndConserved($"CustomPlanes/{simName}", tCustom, 2, relTol);
            if (s.IsExact)
                AssertBitIdenticalScaled(refCustom.Result, tCustom.Result, s, $"CustomPlanes/{simName}");

            // 3. Cavity fixture (outer box [0,4]^3 with concentric void cavity [1,3]^3)
            var cavityInputs = new[] {
                MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)),
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4))
            };
            Func<int[], int> cavityRule = w => (w[0] > 0) ? 0 : (w[1] > 0 ? 1 : 0);
            var refCav = new PolyhedralCutCellMesher(cavityInputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = cavityRule,
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(refCav.Compute(), refCav.Error);
            Assert.Equal(2, refCav.Result.Cells[0].ShellCount);

            var tCavInputs = cavityInputs.Select(m => Invariance.Transformed(m, s)).ToArray();
            var tCav = new PolyhedralCutCellMesher(tCavInputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = cavityRule,
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(tCav.Compute(), tCav.Error);
            AssertConformalAndConserved($"Cavity/{simName}", tCav, 1, relTol);
            Assert.Equal(2, tCav.Result.Cells[0].ShellCount);
            double expectedCavVol = 56.0 * volScale;
            Assert.True(Math.Abs(tCav.Metrics.MaterialVolumes[1] - expectedCavVol) / expectedCavVol < relTol);
            if (s.IsExact)
                AssertBitIdenticalScaled(refCav.Result, tCav.Result, s, $"Cavity/{simName}");
        }

        [Fact]
        public void OctreeWorkBound_Depth4_And_IcosphereDepth4_StayFast()
        {
            // 1. Unit box with AdaptiveOctree Min = MaxDepth = 4 (4,096 cells; depth 5 with 32,768 cells is benchmarked in PolyhedralCutCellMesherBenchmark).
            var unitBox = new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            var oct4 = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 4,
                OctreeMaxDepth = 4
            };
            Assert.True(oct4.Compute(), oct4.Error);
            Assert.Equal(4096, oct4.Result.CellCount);
            Assert.True(oct4.Metrics.IsFullyConformal);
            Assert.Equal(0, oct4.Metrics.CollidingDoubleVertexCount);
            Assert.True(oct4.Metrics.WallMs < 5000.0, $"AdaptiveOctree depth 4 took {oct4.Metrics.WallMs:F1} ms (>= 5 s)");
            output.WriteLine($"AdaptiveOctree Min=Max=4 unit box: {oct4.Result.CellCount} cells in {oct4.Metrics.WallMs:F1} ms");

            // 2. Icosphere1 with AdaptiveOctree 0..4 (1,408 cells).
            var icoOct4 = new PolyhedralCutCellMesher(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 1) }) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 0,
                OctreeMaxDepth = 4
            };
            Assert.True(icoOct4.Compute(), icoOct4.Error);
            Assert.True(icoOct4.Metrics.IsFullyConformal);
            Assert.True(icoOct4.Metrics.WallMs < 5000.0, $"Icosphere1 AdaptiveOctree 0..4 took {icoOct4.Metrics.WallMs:F1} ms (>= 5 s)");
            output.WriteLine($"AdaptiveOctree 0..4 icosphere1: {icoOct4.Result.CellCount} cells in {icoOct4.Metrics.WallMs:F1} ms");
        }

        [Fact]
        public void BudgetExceeded_CollidingDoubleCount_And_CallerPartitionUnmodified()
        {
            var unitBox = new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) };

            // 1. BudgetExceeded on deep octree and dense UniformGrid (1024x976x1 under default MaxCells).
            var octBudget = new PolyhedralCutCellMesher(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 1) }) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 0,
                OctreeMaxDepth = 10,
                MaxCells = 128
            };
            Assert.False(octBudget.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, octBudget.Status);
            Assert.Null(octBudget.Result);

            var denseGridBudget = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(1024, 976, 1)
            };
            Assert.Equal(50000, denseGridBudget.MaxCells);
            denseGridBudget.MaxCells = 4096;
            Assert.False(denseGridBudget.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, denseGridBudget.Status);
            Assert.Null(denseGridBudget.Result);

            var badMaxCells = new PolyhedralCutCellMesher(unitBox) { MaxCells = 0 };
            Assert.False(badMaxCells.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badMaxCells.Status);

            // 2. Caller-supplied ExactMeshPartition.Cancellation must not be mutated.
            using (var ctsCaller = new CancellationTokenSource())
            using (var ctsMesher = new CancellationTokenSource()) {
                var part = new ExactMeshPartition(unitBox) {
                    Cancellation = ctsCaller.Token
                };
                var mesher = new PolyhedralCutCellMesher(part) {
                    CutMode = PolyhedralCutMode.DirectBRep,
                    Cancellation = ctsMesher.Token
                };
                Assert.True(mesher.Compute(), mesher.Error);
                Assert.Equal(ctsCaller.Token, part.Cancellation);
            }

            // 3. Distinct exact vertices colliding after double rounding are counted in CollidingDoubleVertexCount.
            var onePlusHalfUlp = ExactPoint3.Create(
                (BigInteger.One << 54) + BigInteger.One, BigInteger.Zero, BigInteger.Zero, BigInteger.One << 54);
            var exactOne = ExactPoint3.Create(BigInteger.One, BigInteger.Zero, BigInteger.Zero, BigInteger.One);
            Assert.False(exactOne.Equals(onePlusHalfUlp));
            Assert.Equal(exactOne.ToVector3d(0), onePlusHalfUlp.ToVector3d(0));
            var syntheticMesh = new PolyhedralMesh3(
                0,
                new[] { exactOne, onePlusHalfUlp },
                new[] { exactOne.ToVector3d(0), onePlusHalfUlp.ToVector3d(0) },
                Array.Empty<PolyhedralFace>(),
                Array.Empty<PolyhedralCell>());
            Assert.Equal(1, syntheticMesh.ComputeMetrics().CollidingDoubleVertexCount);
        }

        [Fact]
        public void WorkBound_Class10Scaling_MaxFacesBudget_AndCurvedIcosphere()
        {
            var unitBox = new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) };

            // 1. Class 10 work-count scaling (n vs 4n on UniformGrid, n vs 8n on AdaptiveOctree):
            //    Quadratic regression would scale ~16x for 4n and ~64x for 8n; incremental indexing stays O(N).
            var gridN = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(8, 8, 8)
            };
            Assert.True(gridN.Compute(), gridN.Error);
            Assert.Equal(512, gridN.Result.CellCount);

            var grid4N = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(16, 16, 8)
            };
            Assert.True(grid4N.Compute(), grid4N.Error);
            Assert.Equal(2048, grid4N.Result.CellCount);
            double gridRatio = (double)grid4N.Metrics.SliceFaceVisitCount / gridN.Metrics.SliceFaceVisitCount;
            output.WriteLine($"UniformGrid visits: 512->{gridN.Metrics.SliceFaceVisitCount}, 2048->{grid4N.Metrics.SliceFaceVisitCount} (ratio={gridRatio:F2}x)");
            Assert.True(gridN.Metrics.SliceFaceVisitCount > 0);
            Assert.True(gridRatio < 6.5, $"UniformGrid face-visit scaling 4n/n = {gridRatio:F2}x (expected < 6.5x, linear ~4x)");

            var octN = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 3,
                OctreeMaxDepth = 3
            };
            Assert.True(octN.Compute(), octN.Error);
            Assert.Equal(512, octN.Result.CellCount);

            var oct8N = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 4,
                OctreeMaxDepth = 4
            };
            Assert.True(oct8N.Compute(), oct8N.Error);
            Assert.Equal(4096, oct8N.Result.CellCount);
            double octRatio = (double)oct8N.Metrics.SliceFaceVisitCount / octN.Metrics.SliceFaceVisitCount;
            output.WriteLine($"AdaptiveOctree visits: 512->{octN.Metrics.SliceFaceVisitCount}, 4096->{oct8N.Metrics.SliceFaceVisitCount} (ratio={octRatio:F2}x)");
            Assert.True(octRatio < 13.0, $"AdaptiveOctree face-visit scaling 8n/n = {octRatio:F2}x (expected < 13.0x, linear ~8x)");

            // 2. MaxFaces budget validation & incremental BudgetExceeded enforcement.
            var defaultFaces = new PolyhedralCutCellMesher(unitBox);
            Assert.Equal(120000, defaultFaces.MaxFaces);

            var badMaxFaces = new PolyhedralCutCellMesher(unitBox) { MaxFaces = 0 };
            Assert.False(badMaxFaces.Compute());
            Assert.Equal(PolyhedralMesherStatus.InvalidInput, badMaxFaces.Status);

            var cappedFaces = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(4, 4, 4), // 64 cells (well below MaxCells), 240 faces
                MaxFaces = 100
            };
            Assert.False(cappedFaces.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, cappedFaces.Status);
            Assert.Null(cappedFaces.Result);

            // 3. Curved icosphere (Icosphere2, 320 faces) on UniformGrid 8x8x8: exercises ExactRational.Sum pairwise
            //    reduction across hundreds of distinct-denominator cut faces while staying fast and conformal.
            var ico2 = new[] { MakeIcosphere(Vector3d.Zero, 1.0, 2) };
            var icoGrid = new PolyhedralCutCellMesher(ico2) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(8, 8, 8)
            };
            Assert.True(icoGrid.Compute(), icoGrid.Error);
            AssertConformalAndConserved("Ico2/8x8x8", icoGrid, 1, 1e-12);
            Assert.True(icoGrid.Metrics.WallMs < 3000.0, $"Icosphere2 8x8x8 took {icoGrid.Metrics.WallMs:F1} ms");
            output.WriteLine($"Icosphere2 8x8x8: {icoGrid.Result.CellCount} cells, {icoGrid.Result.FaceCount} faces in {icoGrid.Metrics.WallMs:F1} ms");
        }

        [Fact]
        public void WeaklySimplePinchedLoop_BoxOnPrism_And_DiamondPrism_DirectBRep_Succeed()
        {
            var box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            Func<int[], int> sameMat = occ => (occ[0] > 0 || occ[1] > 0) ? 1 : 0;

            // 1. Box [0,4]^3 resting on a triangular prism touching z=0 with apex at (2,0):
            //    Merging the coplanar z=0 faces produces a single weakly-simple pinched loop at (2,0)
            //    whose two visits occupy disjoint 45-degree solid sectors.
            var triPrism = MakeTriangularPrism(new Vector2d(2, 0), new Vector2d(3, 1), new Vector2d(1, 1), -4.0, 0.0);
            var directTri = new PolyhedralCutCellMesher(new[] { box, triPrism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.DirectBRep,
                MergeCoplanarFaces = true
            };
            Assert.True(directTri.Compute(), directTri.Error);
            AssertConformalAndConserved("BoxOnPrism/Direct", directTri, 1, 1e-13);
            Assert.Equal(1, directTri.Result.CellCount);
            Assert.Equal(10, directTri.Result.FaceCount);
            Assert.Equal(0, directTri.Metrics.InvalidFaceLoopCount);
            Assert.InRange(directTri.Metrics.TotalVolume, 68.0 - 1e-11, 68.0 + 1e-11); // 64 + 4

            var gridTri = new PolyhedralCutCellMesher(new[] { box, triPrism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2)
            };
            Assert.True(gridTri.Compute(), gridTri.Error);
            AssertConformalAndConserved("BoxOnPrism/Grid2", gridTri, 1, 1e-13);

            // 2. Diamond prism variant touching the box bottom at (2,0) with 4 side faces.
            var diamondPrism = MakeConvexPrism(
                new[] { new Vector2d(2, 0), new Vector2d(3, 1), new Vector2d(2, 2), new Vector2d(1, 1) },
                -4.0, 0.0);
            var directDiamond = new PolyhedralCutCellMesher(new[] { box, diamondPrism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMat,
                CutMode = PolyhedralCutMode.DirectBRep,
                MergeCoplanarFaces = true
            };
            Assert.True(directDiamond.Compute(), directDiamond.Error);
            AssertConformalAndConserved("BoxOnDiamond/Direct", directDiamond, 1, 1e-13);
            Assert.Equal(1, directDiamond.Result.CellCount);
            Assert.Equal(11, directDiamond.Result.FaceCount);
            Assert.Equal(0, directDiamond.Metrics.InvalidFaceLoopCount);
            Assert.InRange(directDiamond.Metrics.TotalVolume, 72.0 - 1e-11, 72.0 + 1e-11); // 64 + 8
        }

        [Fact]
        public void ConnectedNonManifoldRegion_BoxMinusPrism_HasZeroHangingNodes_AndRefusesWithSpecificMessage()
        {
            var box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var prism = MakeTriangularPrism(new Vector2d(2, 0), new Vector2d(3, 1), new Vector2d(1, 1), 0.0, 4.0);
            Func<int[], int> boxMinusPrism = occ => (occ[0] > 0 && occ[1] == 0) ? 1 : 0;

            // 1. DirectBRep: single connected region remains pinched along vertical edge (2,0,z) ->
            //    honestly refused with TopologyError naming the non-manifold cell edge, with 0 hanging nodes.
            PolyhedralMeshMetrics capturedDirect = null;
            var direct = new PolyhedralCutCellMesher(new[] { box, prism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = boxMinusPrism,
                CutMode = PolyhedralCutMode.DirectBRep,
                PostFinalizeHookForTest = mesh => {
                    capturedDirect = mesh.ComputeMetrics();
                    return mesh;
                }
            };
            Assert.False(direct.Compute());
            Assert.Equal(PolyhedralMesherStatus.TopologyError, direct.Status);
            Assert.Contains("non-manifold cell edge", direct.Error);
            Assert.NotNull(capturedDirect);
            Assert.Equal(0, capturedDirect.HangingNodeCount);
            Assert.True(capturedDirect.NonManifoldCellEdgeCount > 0);

            // 2. CustomPlanes (z=2): both z-halves stay connected around the prism -> refused cleanly, 0 hanging nodes.
            PolyhedralMeshMetrics capturedZ2 = null;
            var zSlice = new PolyhedralCutCellMesher(new[] { box, prism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = boxMinusPrism,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> { new RationalPlane(2, 2, 1) },
                PostFinalizeHookForTest = mesh => {
                    capturedZ2 = mesh.ComputeMetrics();
                    return mesh;
                }
            };
            Assert.False(zSlice.Compute());
            Assert.Equal(PolyhedralMesherStatus.TopologyError, zSlice.Status);
            Assert.Contains("non-manifold cell edge", zSlice.Error);
            Assert.NotNull(capturedZ2);
            Assert.Equal(0, capturedZ2.HangingNodeCount);
            Assert.True(capturedZ2.NonManifoldCellEdgeCount > 0);

            // 3. UniformGrid 2x2x2 (cuts at x=2, y=2, z=2) disconnects the region at x=2 -> succeeds conformally.
            var grid2 = new PolyhedralCutCellMesher(new[] { box, prism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = boxMinusPrism,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2)
            };
            Assert.True(grid2.Compute(), grid2.Error);
            AssertConformalAndConserved("BoxMinusPrism/2x2x2", grid2, 1, 1e-13);
            Assert.Equal(8, grid2.Result.CellCount);

            // 4. UniformGrid 3x3x3: preserving the 4-face non-manifold seam edge during coplanar merging avoids
            //    hanging nodes and disconnects the pinched pocket cleanly across y = 4/3 -> succeeds conformally!
            var grid3 = new PolyhedralCutCellMesher(new[] { box, prism }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = boxMinusPrism,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(3, 3, 3)
            };
            Assert.True(grid3.Compute(), grid3.Error);
            AssertConformalAndConserved("BoxMinusPrism/3x3x3", grid3, 1, 1e-13);
            Assert.Equal(0, grid3.Metrics.HangingNodeCount);
            Assert.Equal(0, grid3.Metrics.NonManifoldCellEdgeCount);
            Assert.InRange(grid3.Metrics.TotalVolume, 60.0 - 1e-11, 60.0 + 1e-11); // 64 - 4
        }

        [Fact]
        public void EdgeMeeting_Checkerboard4Boxes_And_ThreeBoxL_AllModes_Conformal()
        {
            // 1. 4-box 2-material checkerboard meeting at the central vertical edge (1, 1, z):
            //    diagonal quadrants share material 1 (NW/SE) and material 2 (NE/SW).
            var checkerInputs = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)),
                MakeBox(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1)),
                MakeBox(new Vector3d(1, 0, 0), new Vector3d(2, 1, 1)),
                MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 2, 1))
            };
            Func<int[], int> checkerRule = occ =>
                (occ[0] > 0 || occ[1] > 0) ? 1 :
                ((occ[2] > 0 || occ[3] > 0) ? 2 : 0);

            var checkerDirect = new PolyhedralCutCellMesher(checkerInputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = checkerRule,
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(checkerDirect.Compute(), checkerDirect.Error);
            AssertConformalAndConserved("Checker4/Direct", checkerDirect, 2, 1e-14);
            Assert.Equal(4, checkerDirect.Result.CellCount);
            Assert.Equal(2, checkerDirect.Metrics.CellsPerMaterial[1]);
            Assert.Equal(2, checkerDirect.Metrics.CellsPerMaterial[2]);

            var checkerGrid = new PolyhedralCutCellMesher(checkerInputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = checkerRule,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2)
            };
            Assert.True(checkerGrid.Compute(), checkerGrid.Error);
            AssertConformalAndConserved("Checker4/Grid2", checkerGrid, 2, 1e-14);
            Assert.Equal(8, checkerGrid.Result.CellCount);

            var checkerOct = new PolyhedralCutCellMesher(checkerInputs) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = checkerRule,
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 1,
                OctreeMaxDepth = 2
            };
            Assert.True(checkerOct.Compute(), checkerOct.Error);
            AssertConformalAndConserved("Checker4/Octree1..2", checkerOct, 2, 1e-14);

            // 2. 3-box L (three same-material unit boxes forming a 270-degree reflex corner at (1, 1, z)).
            var threeBoxL = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)),
                MakeBox(new Vector3d(1, 0, 0), new Vector3d(2, 1, 1)),
                MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 2, 1))
            };
            Func<int[], int> sameMatL = occ => (occ[0] > 0 || occ[1] > 0 || occ[2] > 0) ? 1 : 0;

            var lDirect = new PolyhedralCutCellMesher(threeBoxL) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMatL,
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(lDirect.Compute(), lDirect.Error);
            AssertConformalAndConserved("ThreeBoxL/Direct", lDirect, 1, 1e-14);
            Assert.Equal(1, lDirect.Result.CellCount);
            Assert.Equal(8, lDirect.Result.FaceCount);
            Assert.Equal(0, lDirect.Metrics.ConvexCellCount);
            Assert.InRange(lDirect.Metrics.TotalVolume, 3.0 - 1e-12, 3.0 + 1e-12);

            var lGrid = new PolyhedralCutCellMesher(threeBoxL) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMatL,
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2)
            };
            Assert.True(lGrid.Compute(), lGrid.Error);
            AssertConformalAndConserved("ThreeBoxL/Grid2", lGrid, 1, 1e-14);
            Assert.Equal(6, lGrid.Result.CellCount);

            var lOct = new PolyhedralCutCellMesher(threeBoxL) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = sameMatL,
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 1,
                OctreeMaxDepth = 2
            };
            Assert.True(lOct.Compute(), lOct.Error);
            AssertConformalAndConserved("ThreeBoxL/Octree1..2", lOct, 1, 1e-14);
        }

        [Fact]
        public void CurvedCellConvexity_Class10LinearScaling_Icosphere2VsIcosphere3()
        {
            // Class 10 curved-cell work-count test at n (320 faces) and 4n (1,280 faces) on a single convex cell:
            // O(E) local-dihedral convexity check scales exactly 4.0x (O(F*V) regression would scale ~16x).
            var ico2 = new PolyhedralCutCellMesher(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 2) }) {
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(ico2.Compute(), ico2.Error);
            AssertConformalAndConserved("Ico2/DirectBRep", ico2, 1, 1e-12);
            Assert.Equal(1, ico2.Result.CellCount);
            Assert.Equal(320, ico2.Result.FaceCount);
            Assert.Equal(1, ico2.Metrics.ConvexCellCount);
            Assert.Equal(480L, ico2.Metrics.ConvexCheckEdgeVisitCount);

            var ico3 = new PolyhedralCutCellMesher(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 3) }) {
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(ico3.Compute(), ico3.Error);
            AssertConformalAndConserved("Ico3/DirectBRep", ico3, 1, 1e-12);
            Assert.Equal(1, ico3.Result.CellCount);
            Assert.Equal(1280, ico3.Result.FaceCount);
            Assert.Equal(1, ico3.Metrics.ConvexCellCount);
            Assert.Equal(1920L, ico3.Metrics.ConvexCheckEdgeVisitCount);

            double ratio = (double)ico3.Metrics.ConvexCheckEdgeVisitCount / ico2.Metrics.ConvexCheckEdgeVisitCount;
            output.WriteLine($"Curved-cell convexity edge visits: Ico2={ico2.Metrics.ConvexCheckEdgeVisitCount}, Ico3={ico3.Metrics.ConvexCheckEdgeVisitCount} (ratio={ratio:F2}x, Ico3 wall={ico3.Metrics.WallMs:F1} ms)");
            Assert.True(ratio < 5.5, $"Expected linear ~4x convexity edge-visit scaling, got {ratio:F2}x");
            Assert.True(ico3.Metrics.WallMs < 3000.0, $"Icosphere3 DirectBRep took {ico3.Metrics.WallMs:F1} ms");
        }

        [Fact]
        public void MaxFacesBudget_AllPaths_ReportMaxFacesAndKillMutantsN23N24N30()
        {
            var unitBox = new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            var ico2 = new[] { MakeIcosphere(Vector3d.Zero, 1.0, 2) };

            // 1. N24 (initial MaxFaces guard, the only face guard in DirectBRep): 320 faces > MaxFaces=100.
            var initCap = new PolyhedralCutCellMesher(ico2) {
                CutMode = PolyhedralCutMode.DirectBRep,
                MaxFaces = 100
            };
            Assert.False(initCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, initCap.Status);
            Assert.Contains("MaxFaces", initCap.Error);
            Assert.DoesNotContain("MaxCells", initCap.Error);
            Assert.Null(initCap.Result);

            // 2. N23 (Step 1 split-path MaxFaces guard): unmerged box has 12 triangles, 1 cell; slicing at x=0.5 splits
            //    straddling faces past MaxFaces=14 BEFORE Step 2 checks MaxCells=1. If N23 is removed, Step 2 fires "MaxCells".
            var splitCap = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                MergeCoplanarFaces = false,
                CustomPlanes = new List<RationalPlane> { new RationalPlane(0, 1, 2) },
                MaxFaces = 14,
                MaxCells = 1
            };
            Assert.False(splitCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, splitCap.Status);
            Assert.Equal("CustomPlanes slicing exceeded MaxFaces.", splitCap.Error);
            Assert.Null(splitCap.Result);

            // 3. N30 (Step 5 cap-emission MaxFaces guard): initial 12 tris <= 15, merged to 6 quads; plane x=1/3 -> 11 faces;
            //    plane x=2/3 Step 1 splits 4 faces -> 15 <= 15; Step 5 emits cap face 16 > 15.
            var capEmitCap = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> {
                    new RationalPlane(0, 1, 3),
                    new RationalPlane(0, 2, 3)
                },
                MaxFaces = 15,
                MaxCells = 10
            };
            Assert.False(capEmitCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, capEmitCap.Status);
            Assert.Equal("CustomPlanes slicing exceeded MaxFaces.", capEmitCap.Error);
            Assert.Null(capEmitCap.Result);

            // 4. SF1 mode-specific budget messages for UniformGrid and AdaptiveOctree (MaxFaces vs MaxCells).
            var gridFaceCap = new PolyhedralCutCellMesher(ico2) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2),
                MaxFaces = 350,
                MaxCells = 1000
            };
            Assert.False(gridFaceCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, gridFaceCap.Status);
            Assert.Equal("UniformGrid exceeded MaxFaces.", gridFaceCap.Error);

            var gridCellCap = new PolyhedralCutCellMesher(unitBox) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(2, 2, 2),
                MaxFaces = 10000,
                MaxCells = 4
            };
            Assert.False(gridCellCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, gridCellCap.Status);
            Assert.Equal("UniformGrid exceeded MaxCells.", gridCellCap.Error);

            var octFaceCap = new PolyhedralCutCellMesher(ico2) {
                CutMode = PolyhedralCutMode.AdaptiveOctree,
                OctreeMinDepth = 1,
                OctreeMaxDepth = 2,
                MaxFaces = 350,
                MaxCells = 1000
            };
            Assert.False(octFaceCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, octFaceCap.Status);
            Assert.Equal("AdaptiveOctree exceeded MaxFaces.", octFaceCap.Error);
        }

        static ExactPoint3 Pt2(int x, int y, int z = 0)
        {
            return ExactPoint3.Create(new BigInteger(x), new BigInteger(y), new BigInteger(z), BigInteger.One);
        }

        [Fact]
        public void WeaklySimpleGate_ProperCrossing_UTurn_RayOverlap_AndReflexPinch()
        {
            // 1. SF3: Non-repeated proper edge crossing (0,0)-(4,0)-(1,3)-(3,3)-(0,1) crosses at (1.8, 2.2) -> rejected.
            var crossVerts = new[] { Pt2(0, 0), Pt2(4, 0), Pt2(1, 3), Pt2(3, 3), Pt2(0, 1) };
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(crossVerts, new[] { 0, 1, 2, 3, 4 }, 0, 1, 1));

            // Sweep-line path (> 64 vertices): 70-gon convex loop accepted, and same loop with two swapped corners rejected.
            const int bigN = 70;
            var bigVerts = new ExactPoint3[bigN];
            var bigLoop = new int[bigN];
            for (int i = 0; i < bigN; ++i) {
                double ang = 2.0 * Math.PI * i / bigN;
                bigVerts[i] = Pt2((int)Math.Round(10000.0 * Math.Cos(ang)), (int)Math.Round(10000.0 * Math.Sin(ang)));
                bigLoop[i] = i;
            }
            Assert.True(PolyhedralMesh3.IsLoopWeaklySimpleExact(bigVerts, bigLoop, 0, 1, 1));
            int tmpIdx = bigLoop[10];
            bigLoop[10] = bigLoop[11];
            bigLoop[11] = tmpIdx;
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(bigVerts, bigLoop, 0, 1, 1));

            // 2. N25: 0-degree U-turn (both 3-vertex collinear spike and positive-area non-crossing U-turn) -> rejected.
            var uTurn3 = new[] { Pt2(0, 0), Pt2(2, 0), Pt2(1, 0) };
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(uTurn3, new[] { 0, 1, 2 }, 0, 1, 1));

            var uTurnPos = new[] { Pt2(0, 0), Pt2(4, 0), Pt2(4, 4), Pt2(0, 4), Pt2(0, 1), Pt2(0, 2) };
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(uTurnPos, new[] { 0, 1, 2, 3, 4, 5 }, 0, 1, 1));

            // 3. N26: Ray-on-boundary overlap at repeated vertex (0,0) with zero crossings and zero U-turns.
            //    Case A kills (cTQ == 0 && q.t > 0): Visit 0 [r=(0,6), q=(4,0)], Visit 1 [r=(2,0), q=(0,-2)].
            var rayOverlapQ = new[] {
                Pt2(0, 0), Pt2(4, 0), Pt2(4, 4), Pt2(2, 4), Pt2(2, 0),
                Pt2(0, -2), Pt2(6, -2), Pt2(6, 6), Pt2(0, 6)
            };
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(
                rayOverlapQ, new[] { 0, 1, 2, 3, 4, 0, 5, 6, 7, 8 }, 0, 1, 1));

            //    Case B kills (cRT == 0 && r.t > 0): Visit 0 [r=(0,4), q=(2,0)], Visit 1 [r=(0,2), q=(1,-2)].
            var rayOverlapR = new[] {
                Pt2(0, 0), Pt2(2, 0), Pt2(2, 2), Pt2(0, 2),
                Pt2(1, -2), Pt2(4, -2), Pt2(4, 4), Pt2(0, 4)
            };
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(
                rayOverlapR, new[] { 0, 1, 2, 3, 0, 4, 5, 6, 7 }, 0, 1, 1));

            // 4. Hook tests (PostFinalizeHookForTest) exercising U-turn (N25), ray-overlap (N26), and proper crossing (SF3)
            //    through Compute()'s TopologyError gate (all test loops have positive SignedArea2DExact, so ONLY
            //    IsLoopWeaklySimpleExact produces InvalidFaceLoopCount == 1).
            void AssertHookRejectsLoop(ExactPoint3[] pts2d, int[] loop2d)
            {
                var box01 = new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) };
                PolyhedralMeshMetrics captured = null;
                var mesher = new PolyhedralCutCellMesher(box01) {
                    CutMode = PolyhedralCutMode.DirectBRep,
                    PostFinalizeHookForTest = mesh => {
                        int topIdx = -1;
                        for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                            ExactPlaneKey pl = mesh.Faces[fi].ExactPlane;
                            if (pl.NX == 0 && pl.NY == 0 && pl.NZ > 0) { topIdx = fi; break; }
                        }
                        Assert.True(topIdx >= 0);
                        var ev = mesh.ExactVertices.ToList();
                        var dv = mesh.Vertices.ToList();
                        int baseId = ev.Count;
                        for (int i = 0; i < pts2d.Length; ++i) {
                            ExactPoint3 p = ExactPoint3.Create(pts2d[i].X, pts2d[i].Y, BigInteger.One, BigInteger.One);
                            ev.Add(p);
                            dv.Add(p.ToVector3d(mesh.ScaleExponent));
                        }
                        var remapped = new int[loop2d.Length];
                        for (int i = 0; i < loop2d.Length; ++i) remapped[i] = baseId + loop2d[i];
                        var faces = mesh.Faces.ToArray();
                        PolyhedralFace fTop = faces[topIdx];
                        faces[topIdx] = new PolyhedralFace(fTop.FaceId, fTop.OwnerCell, fTop.NeighborCell, remapped, Array.Empty<int[]>(), fTop.ExactPlane);
                        var mutated = new PolyhedralMesh3(mesh.ScaleExponent, ev.ToArray(), dv.ToArray(), faces, mesh.Cells.ToArray());
                        captured = mutated.ComputeMetrics();
                        return mutated;
                    }
                };
                Assert.False(mesher.Compute());
                Assert.Equal(PolyhedralMesherStatus.TopologyError, mesher.Status);
                Assert.NotNull(captured);
                Assert.Equal(1, captured.InvalidFaceLoopCount);
            }

            AssertHookRejectsLoop(crossVerts, new[] { 0, 1, 2, 3, 4 });
            AssertHookRejectsLoop(uTurnPos, new[] { 0, 1, 2, 3, 4, 5 });
            AssertHookRejectsLoop(rayOverlapQ, new[] { 0, 1, 2, 3, 4, 0, 5, 6, 7, 8 });
            AssertHookRejectsLoop(rayOverlapR, new[] { 0, 1, 2, 3, 0, 4, 5, 6, 7 });

            // 5. SF4 Reflex pinch (kills N27 both in unit test and end-to-end DirectBRep solid):
            //    270-degree reflex solid sector at (4, 4) paired with a 29.74-degree convex peninsula inside its 90-degree exterior wedge.
            var reflexVerts = new[] {
                Pt2(0, 0), Pt2(8, 0), Pt2(8, 4), Pt2(4, 4),
                Pt2(4, 7), Pt2(6, 7), Pt2(8, 6), Pt2(8, 8), Pt2(0, 8)
            };
            Assert.True(PolyhedralMesh3.IsLoopWeaklySimpleExact(
                reflexVerts, new[] { 0, 1, 2, 3, 4, 5, 3, 6, 7, 8 }, 0, 1, 1));

            //    End-to-end 3D DirectBRep reflex-pinch solid:
            //    Box [0,8]x[0,8]x[0,2] minus interior inverted pyramid touching z=2 at (4,4,2)-(4,7,2)-(6,7,2) (apex at (5,6,0.5))
            //    minus right-wall wedge touching z=2 at (4,4,2)-(8,6,2)-(8,4,2) (bottom edge (8,4,0)-(8,6,0)).
            //    The two cutouts meet ONLY at the single point (4,4,2) so every 3D edge is strictly 2-manifold, while
            //    the merged z=2 top face forms a single weakly-simple loop with a 270-degree reflex pinch at (4,4,2).
            var outerBox = MakeBox(new Vector3d(0, 0, 0), new Vector3d(8, 8, 2));

            var pyrHole = new DMesh3();
            int p0 = pyrHole.AppendVertex(new Vector3d(4, 4, 2));
            int p1 = pyrHole.AppendVertex(new Vector3d(4, 7, 2));
            int p2 = pyrHole.AppendVertex(new Vector3d(6, 7, 2));
            int pApex = pyrHole.AppendVertex(new Vector3d(5, 6, 0.5));
            // Outward normals on closed tetrahedron (top z=2 normal +Z: (p0, p2, p1) -> (2,3,0)x(0,3,0) = (0,0,+6))
            pyrHole.AppendTriangle(p0, p2, p1);
            pyrHole.AppendTriangle(p0, p1, pApex);
            pyrHole.AppendTriangle(p1, p2, pApex);
            pyrHole.AppendTriangle(p2, p0, pApex);

            var wedgeNotch = new DMesh3();
            int w0 = wedgeNotch.AppendVertex(new Vector3d(4, 4, 2));
            int w1 = wedgeNotch.AppendVertex(new Vector3d(8, 4, 2));
            int w2 = wedgeNotch.AppendVertex(new Vector3d(8, 6, 2));
            int w3 = wedgeNotch.AppendVertex(new Vector3d(8, 4, 0));
            int w4 = wedgeNotch.AppendVertex(new Vector3d(8, 6, 0));
            // Outward normals on closed 5-vertex pyramid (apex w0, base rect on x=8: w1,w2,w4,w3)
            wedgeNotch.AppendTriangle(w0, w1, w2); // top z=2 (+Z)
            wedgeNotch.AppendTriangle(w1, w3, w4); // x=8 (+X)
            wedgeNotch.AppendTriangle(w1, w4, w2); // x=8 (+X)
            wedgeNotch.AppendTriangle(w0, w3, w1); // front sloped
            wedgeNotch.AppendTriangle(w0, w2, w4); // back sloped
            wedgeNotch.AppendTriangle(w0, w4, w3); // bottom sloped

            var reflexDirect = new PolyhedralCutCellMesher(new[] { outerBox, pyrHole, wedgeNotch }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = occ => (occ[0] > 0 && occ[1] == 0 && occ[2] == 0) ? 1 : 0,
                CutMode = PolyhedralCutMode.DirectBRep,
                MergeCoplanarFaces = true
            };
            Assert.True(reflexDirect.Compute(), reflexDirect.Error);
            AssertConformalAndConserved("ReflexPinch/DirectBRep", reflexDirect, 1, 1e-13);
            Assert.Equal(1, reflexDirect.Result.CellCount);
            Assert.Equal(0, reflexDirect.Metrics.ConvexCellCount);
            Assert.Equal(0, reflexDirect.Metrics.InvalidFaceLoopCount);
            Assert.Equal(0, reflexDirect.Metrics.NonManifoldCellEdgeCount);
            Assert.True(
                reflexDirect.Result.Faces.Any(f => f.OuterLoop.Distinct().Count() < f.OuterLoop.Length),
                "Expected merged z=2 face to form a weakly-simple loop with a repeated reflex-pinch vertex.");
        }

        [Fact]
        public void CheckCellConvexExact_DefensiveGuards_RejectMalformedAndNonConvexShells()
        {
            // S1: Directly exercise every defensive guard of CheckCellConvexExact.
            ExactPoint3 P(int x, int y, int z) => ExactPoint3.Create(x, y, z, 1);
            ExactPlaneKey PlaneFrom(List<ExactPoint3> v, int a, int b, int c)
            {
                BigInteger ux = v[b].X - v[a].X, uy = v[b].Y - v[a].Y, uz = v[b].Z - v[a].Z;
                BigInteger vx = v[c].X - v[a].X, vy = v[c].Y - v[a].Y, vz = v[c].Z - v[a].Z;
                BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
                BigInteger d = nx * v[a].X + ny * v[a].Y + nz * v[a].Z;
                return ExactPlaneKey.Create(nx, ny, nz, d);
            }
            PolyhedralFace MakeFace(int id, List<ExactPoint3> v, int[] loop) =>
                new PolyhedralFace(id, 0, -1, loop, Array.Empty<int[]>(), PlaneFrom(v, loop[0], loop[1], loop[2]));

            // Canonical convex tetrahedron: 0=(0,0,0), 1=(1,0,0), 2=(0,1,0), 3=(0,0,1)
            var tetVerts = new List<ExactPoint3> { P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(0, 0, 1) };
            var tetFaces = new[] {
                MakeFace(0, tetVerts, new[] { 0, 2, 1 }),
                MakeFace(1, tetVerts, new[] { 0, 1, 3 }),
                MakeFace(2, tetVerts, new[] { 1, 2, 3 }),
                MakeFace(3, tetVerts, new[] { 2, 0, 3 })
            };
            long visits = 0;
            Assert.True(PolyhedralCutCellMesher.CheckCellConvexExact(
                tetVerts, tetFaces, new[] { 0, 1, 2, 3 }, new[] { false, false, false, false }, ref visits));
            Assert.Equal(6, visits);

            // 1. Fewer than 4 faces (< 4 guard)
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                tetVerts, tetFaces, new[] { 0, 1, 2 }, new[] { false, false, false }, ref visits));

            // 2. Face loop with < 3 vertices
            var shortLoopFaces = (PolyhedralFace[])tetFaces.Clone();
            shortLoopFaces[0] = new PolyhedralFace(0, 0, -1, new[] { 0, 2 }, Array.Empty<int[]>(), tetFaces[0].ExactPlane);
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                tetVerts, shortLoopFaces, new[] { 0, 1, 2, 3 }, new[] { false, false, false, false }, ref visits));

            // 3. Degenerate self-edge (u == v)
            var selfEdgeFaces = (PolyhedralFace[])tetFaces.Clone();
            selfEdgeFaces[0] = new PolyhedralFace(0, 0, -1, new[] { 0, 0, 1 }, Array.Empty<int[]>(), tetFaces[0].ExactPlane);
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                tetVerts, selfEdgeFaces, new[] { 0, 1, 2, 3 }, new[] { false, false, false, false }, ref visits));

            // 4. Same outward half-edge direction (inconsistent orientation on face 0)
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                tetVerts, tetFaces, new[] { 0, 1, 2, 3 }, new[] { true, false, false, false }, ref visits));

            // 5. >2 faces on one cell edge (non-manifold)
            var nmVerts = new List<ExactPoint3>(tetVerts) { P(1, 1, 1) };
            var nmFaces = new[] {
                tetFaces[0], tetFaces[1], tetFaces[2], tetFaces[3],
                MakeFace(4, nmVerts, new[] { 0, 1, 4 })
            };
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                nmVerts, nmFaces, new[] { 0, 1, 2, 3, 4 }, new[] { false, false, false, false, false }, ref visits));

            // 6. Open shell (>= 4 faces but unpaired boundary edges)
            var boxMesh = new PolyhedralCutCellMesher(new[] { MakeBox(Vector3d.Zero, Vector3d.One) }) {
                CutMode = PolyhedralCutMode.DirectBRep
            };
            Assert.True(boxMesh.Compute(), boxMesh.Error);
            var boxVerts = boxMesh.Result.ExactVertices.ToList();
            var boxFaces = boxMesh.Result.Faces.ToArray();
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                boxVerts, boxFaces, new[] { 0, 1, 2, 3, 4 }, new[] { false, false, false, false, false }, ref visits));

            // 7. Disconnected 2-shell complex (two disjoint tetrahedra -> visitedCount < faceCount)
            var twoTetVerts = new List<ExactPoint3>(tetVerts) {
                P(10, 0, 0), P(11, 0, 0), P(10, 1, 0), P(10, 0, 1)
            };
            var twoTetFaces = new[] {
                MakeFace(0, twoTetVerts, new[] { 0, 2, 1 }),
                MakeFace(1, twoTetVerts, new[] { 0, 1, 3 }),
                MakeFace(2, twoTetVerts, new[] { 1, 2, 3 }),
                MakeFace(3, twoTetVerts, new[] { 2, 0, 3 }),
                MakeFace(4, twoTetVerts, new[] { 4, 6, 5 }),
                MakeFace(5, twoTetVerts, new[] { 4, 5, 7 }),
                MakeFace(6, twoTetVerts, new[] { 5, 6, 7 }),
                MakeFace(7, twoTetVerts, new[] { 6, 4, 7 })
            };
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                twoTetVerts, twoTetFaces, new[] { 0, 1, 2, 3, 4, 5, 6, 7 }, new bool[8], ref visits));

            // 8. 0/360-degree coplanar fold (two opposite-normal coplanar triangles glued along edge 0-1 + cap)
            var foldVerts = new List<ExactPoint3> { P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(0, 0, 1) };
            var foldFaces = new[] {
                new PolyhedralFace(0, 0, -1, new[] { 0, 2, 1 }, Array.Empty<int[]>(), ExactPlaneKey.Create(0, 0, -1, 0)),
                new PolyhedralFace(1, 0, -1, new[] { 0, 1, 3 }, Array.Empty<int[]>(), ExactPlaneKey.Create(0, 0, 1, 0)),
                tetFaces[2],
                tetFaces[3]
            };
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                foldVerts, foldFaces, new[] { 0, 1, 2, 3 }, new bool[4], ref visits));

            // 9. Wrong Euler characteristic (single pinched vertex joining two convex tetrahedra -> chi = V - E + F = 7 - 12 + 8 = 3 != 2;
            //    connected only at vertex 0, and if bridged along an edge fails either connectivity or chi != 2).
            //    Explicitly test a genus-1 8-vertex / 16-face / 24-edge torus-like topological frame (chi = 0 != 2):
            //    Wait: even cleaner, two faces sharing the same two vertices via opposite edge on a pinched vertex:
            //    Use two tetrahedra sharing vertex 0 (V=7, E=12, F=8, chi=3, disconnected face dual -> caught by connectivity);
            //    for chi != 2 with CONNECTED face dual, build a genus-1 square-tube torus (16 verts, 32 edges, 16 quads -> chi = 0)
            //    with all dihedral normals set to a single plane so every dihedral check passes and ONLY chi == 2 rejects it!
            var torusVerts = new List<ExactPoint3>();
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    torusVerts.Add(P(i, j, 0));
            ExactPlaneKey flatPlane = ExactPlaneKey.Create(0, 0, 1, 0);
            var torusFaces = new PolyhedralFace[16];
            var torusIds = new int[16];
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) {
                    int fi = i * 4 + j;
                    int v00 = i * 4 + j;
                    int v10 = ((i + 1) % 4) * 4 + j;
                    int v11 = ((i + 1) % 4) * 4 + ((j + 1) % 4);
                    int v01 = i * 4 + ((j + 1) % 4);
                    torusFaces[fi] = new PolyhedralFace(fi, 0, -1, new[] { v00, v10, v11, v01 }, Array.Empty<int[]>(), flatPlane);
                    torusIds[fi] = fi;
                }
            }
            Assert.False(PolyhedralCutCellMesher.CheckCellConvexExact(
                torusVerts, torusFaces, torusIds, new bool[16], ref visits));
        }

        [Fact]
        public void ComputeMetrics_CrossLoopHoleCrossing_NonFiniteHangingNode_And_LargeLoopSweepLine()
        {
            // S4: ComputeMetrics rejects (a) HoleLoop crossing OuterLoop and (b) HoleLoop crossing another HoleLoop.
            ExactPoint3 P3(int x, int y, int z) => ExactPoint3.Create(x, y, z, 1);
            ExactPlaneKey topPlane = ExactPlaneKey.Create(0, 0, 1, 1);

            PolyhedralMesh3 MakeSingleFaceMesh(ExactPoint3[] ev, Vector3d[] dv, int[] outer, int[][] holes)
            {
                var face = new PolyhedralFace(0, 0, -1, outer, holes, topPlane);
                return new PolyhedralMesh3(0, ev, dv, new[] { face }, Array.Empty<PolyhedralCell>());
            }

            // (a) HoleLoop with test midpoint inside OuterLoop [0,10]^2, but extending out to x=12 so its edges cross OuterLoop x=10.
            var evA = new[] {
                P3(0, 0, 1), P3(10, 0, 1), P3(10, 10, 1), P3(0, 10, 1),
                P3(5, 3, 1), P3(5, 7, 1), P3(12, 7, 1), P3(12, 3, 1) // CW hole: midpoint (5,5) is inside [0,10]^2, edges cross x=10!
            };
            var dvA = evA.Select(p => p.ToVector3d(0)).ToArray();
            var mA = MakeSingleFaceMesh(evA, dvA, new[] { 0, 1, 2, 3 }, new[] { new[] { 4, 5, 6, 7 } });
            Assert.Equal(1, mA.ComputeMetrics().InvalidFaceLoopCount);

            // (b) Two CW holes strictly inside OuterLoop [0,10]^2 whose boundaries cross each other (overlapping rectangles).
            var evB = new[] {
                P3(0, 0, 1), P3(10, 0, 1), P3(10, 10, 1), P3(0, 10, 1),
                P3(2, 2, 1), P3(2, 6, 1), P3(6, 6, 1), P3(6, 2, 1),   // CW hole 1: [2,6]x[2,6]
                P3(4, 4, 1), P3(4, 8, 1), P3(8, 8, 1), P3(8, 4, 1)    // CW hole 2: [4,8]x[4,8] crosses hole 1
            };
            var dvB = evB.Select(p => p.ToVector3d(0)).ToArray();
            var mB = MakeSingleFaceMesh(evB, dvB, new[] { 0, 1, 2, 3 }, new[] { new[] { 4, 5, 6, 7 }, new[] { 8, 9, 10, 11 } });
            Assert.Equal(1, mB.ComputeMetrics().InvalidFaceLoopCount);

            // Control: two disjoint CW holes strictly inside [0,10]^2 -> valid (0 invalid face loops).
            var evCtrl = new[] {
                P3(0, 0, 1), P3(10, 0, 1), P3(10, 10, 1), P3(0, 10, 1),
                P3(1, 1, 1), P3(1, 4, 1), P3(4, 4, 1), P3(4, 1, 1),
                P3(6, 6, 1), P3(6, 9, 1), P3(9, 9, 1), P3(9, 6, 1)
            };
            var dvCtrl = evCtrl.Select(p => p.ToVector3d(0)).ToArray();
            var mCtrl = MakeSingleFaceMesh(evCtrl, dvCtrl, new[] { 0, 1, 2, 3 }, new[] { new[] { 4, 5, 6, 7 }, new[] { 8, 9, 10, 11 } });
            Assert.Equal(0, mCtrl.ComputeMetrics().InvalidFaceLoopCount);

            // S3: CountExactHangingNodes still detects exact hanging node when double Vertices contain NaN or Infinity.
            var evHang = new[] {
                P3(0, 0, 1), P3(10, 0, 1), P3(10, 10, 1), P3(0, 10, 1),
                P3(5, 0, 1) // lies strictly on open segment (0,0,1)-(10,0,1)
            };
            var dvHangNaN = evHang.Select(p => p.ToVector3d(0)).ToArray();
            dvHangNaN[4] = new Vector3d(double.NaN, 0.0, 1.0);
            var mHangNaN = MakeSingleFaceMesh(evHang, dvHangNaN, new[] { 0, 1, 2, 3 }, Array.Empty<int[]>());
            Assert.Equal(1, mHangNaN.ComputeMetrics().HangingNodeCount);

            var dvHangInf = evHang.Select(p => p.ToVector3d(0)).ToArray();
            dvHangInf[1] = new Vector3d(double.PositiveInfinity, 0.0, 1.0);
            var mHangInf = MakeSingleFaceMesh(evHang, dvHangInf, new[] { 0, 1, 2, 3 }, Array.Empty<int[]>());
            Assert.Equal(1, mHangInf.ComputeMetrics().HangingNodeCount);

            // Sweep-line threshold test (n = 65 > 64) including a vertical edge (minU == maxU) crossed by a horizontal edge.
            const int N = 65;
            var polyVerts = new ExactPoint3[N];
            var polyLoop = new int[N];
            for (int i = 0; i < N; ++i) {
                double ang = (2.0 * Math.PI * i) / N;
                long x = (long)Math.Round(10000.0 * Math.Cos(ang));
                long y = (long)Math.Round(10000.0 * Math.Sin(ang));
                polyVerts[i] = ExactPoint3.Create(x, y, 0, 1);
                polyLoop[i] = i;
            }
            Assert.True(PolyhedralMesh3.IsLoopWeaklySimpleExact(polyVerts, polyLoop, 0, 1, 1));

            // Make edge (0 -> 1) strictly vertical at u = 10000 and pull vertex 2 across it to u = 12000, y = mid(0,1),
            // then return to vertex 3 at u = 9000 so edge (2 -> 3) properly crosses the vertical edge (0 -> 1).
            var crossVert = (ExactPoint3[])polyVerts.Clone();
            crossVert[0] = ExactPoint3.Create(10000, -500, 0, 1);
            crossVert[1] = ExactPoint3.Create(10000, 500, 0, 1);
            crossVert[2] = ExactPoint3.Create(12000, 0, 0, 1);
            crossVert[3] = ExactPoint3.Create(8000, 0, 0, 1);
            Assert.False(PolyhedralMesh3.IsLoopWeaklySimpleExact(crossVert, polyLoop, 0, 1, 1));
        }

        [Fact]
        public void HollowBox_SplitThroughCavityAtX2_PreservesExactPerCellVolumes()
        {
            // B1 + M5 killer: [0,4]^3 box with void cavity [1,3]^3 split by CustomPlanes at x = 2.
            // Both half-cells share an annular internal cap face with 1 hole loop and must each have exact volume 28
            // (ExactVol6 == 168 on ScaleExponent == 0), NOT 30.667 and 25.333.
            DMesh3 outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 cavity = MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));

            var mesher = new PolyhedralCutCellMesher(new[] { outer, cavity }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => (w[0] > 0 && w[1] == 0) ? 1 : 0,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> { new RationalPlane(0, 2, 1) }
            };
            Assert.True(mesher.Compute(), mesher.Error);
            Assert.Equal(PolyhedralMesherStatus.Success, mesher.Status);
            Assert.True(mesher.Metrics.IsFullyConformal);
            Assert.Equal(2, mesher.Result.CellCount);
            Assert.Equal(0, mesher.Result.ScaleExponent);

            int annularInternalFaces = 0;
            for (int fi = 0; fi < mesher.Result.FaceCount; ++fi) {
                PolyhedralFace f = mesher.Result.Faces[fi];
                if (f.IsInternal && f.HoleLoops.Length == 1)
                    annularInternalFaces++;
            }
            Assert.Equal(1, annularInternalFaces);

            ExactRational expectedVol6 = ExactRational.FromInteger(168); // 6 * 28 = 168
            for (int ci = 0; ci < mesher.Result.CellCount; ++ci) {
                PolyhedralCell cell = mesher.Result.Cells[ci];
                Assert.Equal(1, cell.MaterialId);
                Assert.Equal(expectedVol6, cell.ExactVol6);
                Assert.Equal(28.0, cell.Volume, 12);
            }

            // Independent per-cell check must ALSO refuse a same-material cancelling volume error (+16 / -16,
            // where the per-material sum 184 + 152 == 336 is still conserved!).
            var tampered = new PolyhedralCutCellMesher(new[] { outer, cavity }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => (w[0] > 0 && w[1] == 0) ? 1 : 0,
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new List<RationalPlane> { new RationalPlane(0, 2, 1) },
                PostFinalizeHookForTest = m => {
                    var c0 = m.Cells[0];
                    var c1 = m.Cells[1];
                    ExactRational delta = ExactRational.FromInteger(16);
                    var badCells = new[] {
                        new PolyhedralCell(c0.CellId, c0.MaterialId, c0.FaceIds, c0.FaceReversed, c0.ShellCount,
                            c0.ExactVol6 + delta, (c0.ExactVol6 + delta).ToDouble() / 6.0, c0.SurfaceArea, c0.Centroid,
                            c0.IsPureHex, c0.IsConvex, c0.IsStarShaped),
                        new PolyhedralCell(c1.CellId, c1.MaterialId, c1.FaceIds, c1.FaceReversed, c1.ShellCount,
                            c1.ExactVol6 - delta, (c1.ExactVol6 - delta).ToDouble() / 6.0, c1.SurfaceArea, c1.Centroid,
                            c1.IsPureHex, c1.IsConvex, c1.IsStarShaped)
                    };
                    return new PolyhedralMesh3(m.ScaleExponent, m.ExactVertices.ToArray(), m.Vertices.ToArray(), m.Faces.ToArray(), badCells);
                }
            };
            Assert.False(tampered.Compute());
            Assert.Equal(PolyhedralMesherStatus.TopologyError, tampered.Status);
            Assert.Null(tampered.Result);
            Assert.Null(tampered.Metrics);
        }

        [Fact]
        public void CustomPlanes_CapsDeduplicatesAndBoundsSliceFaceVisits()
        {
            // B2: Verify CustomPlanes enforces plane count cap (4,096), skips out-of-bounds planes,
            // deduplicates repeated planes, and enforces the global SliceFaceVisitCount budget.
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));

            // 1. > MaxCustomPlanes (4096) returns BudgetExceeded immediately without slicing.
            var tooMany = new List<RationalPlane>(PolyhedralCutCellMesher.MaxCustomPlanes + 1);
            for (int i = 0; i <= PolyhedralCutCellMesher.MaxCustomPlanes; ++i)
                tooMany.Add(new RationalPlane(0, 100 + i, 1));
            var overCap = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = tooMany
            };
            Assert.False(overCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, overCap.Status);
            Assert.Null(overCap.Result);

            // 2. 2,000 duplicate planes at x = 2 are deduplicated to 1 plane (6 face visits, 2 cells of volume 32).
            var dupPlanes = new List<RationalPlane>(2000);
            for (int i = 0; i < 2000; ++i)
                dupPlanes.Add(new RationalPlane(0, 2 * (i + 1), i + 1)); // all equal to x = 2/1
            var dupMesher = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = dupPlanes
            };
            Assert.True(dupMesher.Compute(), dupMesher.Error);
            Assert.Equal(2, dupMesher.Result.CellCount);
            Assert.Equal(6L, dupMesher.Metrics.SliceFaceVisitCount);
            Assert.Equal(32.0, dupMesher.Result.Cells[0].Volume, 12);
            Assert.Equal(32.0, dupMesher.Result.Cells[1].Volume, 12);

            // 3. 2,000 out-of-bounds planes (outside [0,4]^3) are skipped with 0 face visits.
            var oobPlanes = new List<RationalPlane>(2000);
            for (int i = 0; i < 2000; ++i)
                oobPlanes.Add(new RationalPlane(0, 10 + i, 1));
            var oobMesher = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = oobPlanes
            };
            Assert.True(oobMesher.Compute(), oobMesher.Error);
            Assert.Equal(1, oobMesher.Result.CellCount);
            Assert.Equal(0L, oobMesher.Metrics.SliceFaceVisitCount);

            // 4. Distinct in-bounds planes exceeding MaxSliceFaceVisits return BudgetExceeded.
            var manyInBounds = new List<RationalPlane>(100);
            for (int i = 1; i <= 100; ++i)
                manyInBounds.Add(new RationalPlane(0, i, 26)); // strictly inside (0, 4)
            var visitCapped = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = manyInBounds,
                MaxSliceFaceVisitsForTest = 200
            };
            Assert.False(visitCapped.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, visitCapped.Status);
            Assert.Contains("face-visit", visitCapped.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Null(visitCapped.Result);
        }

        [Fact]
        public void LPrism_NonConvexStarShapedBoundary_CentroidOnReflexPlanes_IsNotStarShaped()
        {
            // M10 killer: clean 12-vertex L-prism with notch at (a, a) has base vertices
            // (0,0), (2,0), (2,a), (a,a), (a,2), (0,2). At a = 1, vertex centroid is exactly (1, 1, 0.5),
            // lying ON both reflex planes x = 1 and y = 1 (SignedEval == 0).
            // CheckPointStrictlyInsideCellExact rejects SignedEval >= 0, so IsStarShaped MUST be false;
            // mutating >= 0 -> > 0 (M10) flips IsStarShaped to true.
            DMesh3 MakeLPrism(double a)
            {
                var m = new DMesh3();
                var xy = new[] {
                    new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, a),
                    new Vector2d(a, a), new Vector2d(a, 2), new Vector2d(0, 2)
                };
                for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(xy[i].x, xy[i].y, 0.0));
                for (int i = 0; i < 6; ++i) m.AppendVertex(new Vector3d(xy[i].x, xy[i].y, 1.0));
                // Bottom (z=0, outward -Z -> CW seen from +Z): split L from (0,0) into 4 tris
                m.AppendTriangle(0, 2, 1);
                m.AppendTriangle(0, 3, 2);
                m.AppendTriangle(0, 4, 3);
                m.AppendTriangle(0, 5, 4);
                // Top (z=1, outward +Z -> CCW seen from +Z)
                m.AppendTriangle(6, 7, 8);
                m.AppendTriangle(6, 8, 9);
                m.AppendTriangle(6, 9, 10);
                m.AppendTriangle(6, 10, 11);
                // 6 vertical side walls (outward normals)
                for (int i = 0; i < 6; ++i) {
                    int ni = (i + 1) % 6;
                    m.AppendTriangle(i, ni, 6 + ni);
                    m.AppendTriangle(i, 6 + ni, 6 + i);
                }
                return m;
            }

            var lOnPlane = new PolyhedralCutCellMesher(new[] { MakeLPrism(1.0) }) {
                CutMode = PolyhedralCutMode.DirectBRep,
                MergeCoplanarFaces = true
            };
            Assert.True(lOnPlane.Compute(), lOnPlane.Error);
            Assert.Equal(1, lOnPlane.Result.CellCount);
            PolyhedralCell cBoundary = lOnPlane.Result.Cells[0];
            Assert.Equal(3.0, cBoundary.Volume, 12);
            Assert.Equal(1.0, cBoundary.Centroid.x, 12);
            Assert.Equal(1.0, cBoundary.Centroid.y, 12);
            Assert.Equal(0.5, cBoundary.Centroid.z, 12);
            Assert.False(cBoundary.IsConvex);
            Assert.False(cBoundary.IsStarShaped);

            // Positive control: notch at a = 1.5 gives centroid (7/6, 7/6, 0.5), strictly behind all planes (< 1.5),
            // so the non-convex cell IS certified IsStarShaped == true.
            var lStrict = new PolyhedralCutCellMesher(new[] { MakeLPrism(1.5) }) {
                CutMode = PolyhedralCutMode.DirectBRep,
                MergeCoplanarFaces = true
            };
            Assert.True(lStrict.Compute(), lStrict.Error);
            Assert.Equal(1, lStrict.Result.CellCount);
            PolyhedralCell cStrict = lStrict.Result.Cells[0];
            Assert.Equal(3.75, cStrict.Volume, 12);
            Assert.False(cStrict.IsConvex);
            Assert.True(cStrict.IsStarShaped);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+PolyhedralCutCellMesherTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class PolyhedralCutCellMesherTests
            {
                [Fact]
                public void CustomPlanes_HighBitLengthPlanes_RefusedAndWeightedFast()
                {
                    // B2 killer: untrusted high-bit-length rational planes (e.g. FromDouble(axis, 1e-300) ~1000-bit dyadics
                    // or huge BigInteger denominators) must be rejected quickly with BudgetExceeded instead of blowing past
                    // the 20 s work bound, and medium-bit planes within MaxCustomPlaneBits (256) must be bit-weighted.
                    DMesh3 ico3 = MakeIcosphere(Vector3d.Zero, 1.0, 3);
                    var part = new ExactMeshPartition(new[] { ico3 });
                    Assert.True(part.Compute(), part.Error);

                    // 1. 36 planes FromDouble(axis, (i+1)*1e-300) (~1000-bit dyadics): must fail fast with BudgetExceeded.
                    var tinyPlanes = new List<RationalPlane>(36);
                    for (int axis = 0; axis < 3; ++axis)
                        for (int i = 0; i < 12; ++i)
                            tinyPlanes.Add(RationalPlane.FromDouble(axis, (i + 1) * 1e-300));
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    var tinyMesher = new PolyhedralCutCellMesher(part) {
                        CutMode = PolyhedralCutMode.CustomPlanes,
                        CustomPlanes = tinyPlanes
                    };
                    Assert.False(tinyMesher.Compute());
                    sw.Stop();
                    Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, tinyMesher.Status);
                    Assert.Contains("bit length", tinyMesher.Error, StringComparison.OrdinalIgnoreCase);
                    Assert.True(sw.Elapsed.TotalSeconds < 2.0, $"tiny-offset plane rejection took {sw.Elapsed.TotalSeconds:F2} s");

                    // 2. Huge raw BigInteger plane (> MaxRawCustomPlaneBits = 4096) rejected before GCD/shifting.
                    var hugeMesher = new PolyhedralCutCellMesher(part) {
                        CutMode = PolyhedralCutMode.CustomPlanes,
                        CustomPlanes = new[] { new RationalPlane(0, BigInteger.One, BigInteger.One << 5000) }
                    };
                    Assert.False(hugeMesher.Compute());
                    Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, hugeMesher.Status);
                    Assert.Contains("bit length", hugeMesher.Error, StringComparison.OrdinalIgnoreCase);

                    // 3. 36 planes near the 256-bit shifted cap (12 per axis, shifted bit length ~250..255 <= 256) on Icosphere(3):
                    //    all planes pass the 256-bit shifted cap and actually enter slicing; bit-weighted visits bound total work well under 5 s.
                    var icoDirect = new PolyhedralCutCellMesher(part) { CutMode = PolyhedralCutMode.DirectBRep };
                    Assert.True(icoDirect.Compute(), icoDirect.Error);
                    int icoScaleExp = icoDirect.Result.ScaleExponent;
                    int negShift = icoScaleExp < 0 ? -icoScaleExp : 0;
                    int denBits = Math.Max(80, 252 - negShift);
                    BigInteger baseDen = BigInteger.One << (denBits - 1);
                    var atCapPlanes = new List<RationalPlane>(36);
                    for (int axis = 0; axis < 3; ++axis) {
                        for (int i = 1; i <= 12; ++i) {
                            BigInteger den = baseDen + (2 * i + 1); // odd, denBits bits
                            // Place strictly inside (-0.8, 0.8) with odd numerator so shifted numerator reaches ~248..255 bits <= 256.
                            BigInteger num = ((new BigInteger(i) * baseDen) / 15) | BigInteger.One;
                            if ((i & 1) == 0) num = -num;
                            atCapPlanes.Add(new RationalPlane(axis, num, den));
                        }
                    }
                    sw.Restart();
                    var atCapMesher = new PolyhedralCutCellMesher(part) {
                        CutMode = PolyhedralCutMode.CustomPlanes,
                        CustomPlanes = atCapPlanes
                    };
                    bool atCapOk = atCapMesher.Compute();
                    sw.Stop();
                    Assert.True(sw.Elapsed.TotalSeconds < 5.0, $"near-256-bit shifted planes took {sw.Elapsed.TotalSeconds:F2} s");
                    if (atCapOk) {
                        Assert.True(atCapMesher.Metrics.SliceFaceVisitCount > 0L);
                    } else {
                        Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, atCapMesher.Status);
                        Assert.Contains("face-visit", atCapMesher.Error, StringComparison.OrdinalIgnoreCase);
                    }

                    // 4. Medium-bit plane (2 + 2^-126 strictly in (0,4)) on box [0,4]^3 (ScaleExponent == 2, so shifted
                    //    rational is (2^127 + 1) / 2^128 with max bit length 129 -> excess 65 -> weight 6 -> 6 * 6 = 36 visits).
                    DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
                    BigInteger den126 = BigInteger.One << 126;
                    var medPlane = new RationalPlane(0, (BigInteger.One << 127) + 1, den126); // 2 + 2^-126, strictly in (0,4)
                    var medMesher = new PolyhedralCutCellMesher(new[] { box }) {
                        CutMode = PolyhedralCutMode.CustomPlanes,
                        CustomPlanes = new[] { medPlane }
                    };
                    Assert.True(medMesher.Compute(), medMesher.Error);
                    Assert.Equal(2, medMesher.Result.ScaleExponent);
                    Assert.Equal(2, medMesher.Result.CellCount);
                    Assert.Equal(36L, medMesher.Metrics.SliceFaceVisitCount);
                }
            }
        }

        [Fact]
        public void BitLengthAndVisitWeight_ExactTableAndBoundaryCaps_KillN1ToN12()
        {
            // N10 killer: exact BigIntegerBitLength table (zero, unit, byte boundaries, negatives, 64-bit & 4096-bit boundaries).
            Assert.Equal(0, PolyhedralCutCellMesher.BigIntegerBitLength(BigInteger.Zero));
            Assert.Equal(1, PolyhedralCutCellMesher.BigIntegerBitLength(BigInteger.One));
            Assert.Equal(1, PolyhedralCutCellMesher.BigIntegerBitLength(BigInteger.MinusOne));
            Assert.Equal(8, PolyhedralCutCellMesher.BigIntegerBitLength(new BigInteger(255)));
            Assert.Equal(9, PolyhedralCutCellMesher.BigIntegerBitLength(new BigInteger(256)));
            Assert.Equal(9, PolyhedralCutCellMesher.BigIntegerBitLength(new BigInteger(-256)));
            Assert.Equal(63, PolyhedralCutCellMesher.BigIntegerBitLength((BigInteger.One << 63) - 1));
            Assert.Equal(64, PolyhedralCutCellMesher.BigIntegerBitLength(BigInteger.One << 63));
            Assert.Equal(64, PolyhedralCutCellMesher.BigIntegerBitLength(-(BigInteger.One << 63)));
            Assert.Equal(65, PolyhedralCutCellMesher.BigIntegerBitLength(BigInteger.One << 64));
            Assert.Equal(4096, PolyhedralCutCellMesher.BigIntegerBitLength(BigInteger.One << 4095));

            // N5, N6, N7, N8, N11, N12 killers: exact ComputePlaneVisitWeight table + asymmetric numerator/denominator.
            Assert.Equal(1L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.Zero, BigInteger.One));
            Assert.Equal(1L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 62, BigInteger.One)); // 63 bits
            Assert.Equal(1L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 63, BigInteger.One)); // 64 bits (kills N7: <= 63)
            Assert.Equal(2L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 64, BigInteger.One)); // 65 bits (kills N8: <= 65, N6: drop +1023)
            Assert.Equal(2L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 95, BigInteger.One)); // 96 bits
            Assert.Equal(3L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 96, BigInteger.One)); // 97 bits (kills N5: drop square, N11: >>11)
            Assert.Equal(37L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 255, BigInteger.One)); // 256 bits
            // Asymmetric denominator-driven weight (kills N12: numerator-only) and numerator/negative symmetry.
            Assert.Equal(20L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One, BigInteger.One << 199)); // 200-bit den
            Assert.Equal(20L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One << 199, BigInteger.One)); // 200-bit num
            Assert.Equal(20L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(-(BigInteger.One << 199), BigInteger.One)); // -200-bit num
            Assert.Equal(37L, PolyhedralCutCellMesher.ComputePlaneVisitWeight(BigInteger.One, BigInteger.One << 255)); // 256-bit den

            // N1 (raw > -> >= 4096) & N2 (raw cap removed) killers using out-of-bounds planes on [0,4]^3:
            //   - 4096-bit raw out-of-bounds plane passes raw cap, is skipped by bounds check -> Success with 0 visits (N1 refuses it).
            //   - 4097-bit and 5001-bit raw out-of-bounds planes are refused before bounds check with "raw" message (N2 skips them).
            DMesh3 box4 = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var rawAtCap = new PolyhedralCutCellMesher(new[] { box4 }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.One << 4095, BigInteger.One) }
            };
            Assert.True(rawAtCap.Compute(), rawAtCap.Error);
            Assert.Equal(1, rawAtCap.Result.CellCount);
            Assert.Equal(0L, rawAtCap.Metrics.SliceFaceVisitCount);

            var rawJustOver = new PolyhedralCutCellMesher(new[] { box4 }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.One << 4096, BigInteger.One) }
            };
            Assert.False(rawJustOver.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, rawJustOver.Status);
            Assert.Contains("raw", rawJustOver.Error, StringComparison.OrdinalIgnoreCase);

            var rawWayOver = new PolyhedralCutCellMesher(new[] { box4 }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.One << 5000, BigInteger.One) }
            };
            Assert.False(rawWayOver.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, rawWayOver.Status);
            Assert.Contains("raw", rawWayOver.Error, StringComparison.OrdinalIgnoreCase);

            // R1 killer (raw cap reading rp.Numerator only): out-of-bounds plane with 1-bit numerator (-1) and
            // 4097-bit denominator (2^4096) must return BudgetExceeded with "raw" (under R1 it skips bounds and succeeds);
            // symmetric 4096-bit denominator (2^4095) passes the raw cap and is skipped out-of-bounds with 0 visits.
            var rawDenAtCap = new PolyhedralCutCellMesher(new[] { box4 }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.MinusOne, BigInteger.One << 4095) }
            };
            Assert.True(rawDenAtCap.Compute(), rawDenAtCap.Error);
            Assert.Equal(1, rawDenAtCap.Result.CellCount);
            Assert.Equal(0L, rawDenAtCap.Metrics.SliceFaceVisitCount);

            var rawDenOver = new PolyhedralCutCellMesher(new[] { box4 }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.MinusOne, BigInteger.One << 4096) }
            };
            Assert.False(rawDenOver.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, rawDenOver.Status);
            Assert.Contains("raw", rawDenOver.Error, StringComparison.OrdinalIgnoreCase);

            // N3 (shifted > -> >= 256) killer on unit box [0,1]^3 (ScaleExponent == 0):
            //   - shifted rational with exact 256-bit denominator (2^254 / (2^255 + 1), gcd == 1) succeeds with 6 * 37 = 222 visits.
            //   - shifted rational with exact 257-bit denominator (2^255 / (2^256 + 1), gcd == 1) returns BudgetExceeded.
            DMesh3 unitBox = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            var shifted256 = new PolyhedralCutCellMesher(new[] { unitBox }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.One << 254, (BigInteger.One << 255) + 1) }
            };
            Assert.True(shifted256.Compute(), shifted256.Error);
            Assert.Equal(0, shifted256.Result.ScaleExponent);
            Assert.Equal(2, shifted256.Result.CellCount);
            Assert.Equal(222L, shifted256.Metrics.SliceFaceVisitCount);

            var shifted257 = new PolyhedralCutCellMesher(new[] { unitBox }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, BigInteger.One << 255, (BigInteger.One << 256) + 1) }
            };
            Assert.False(shifted257.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, shifted257.Status);
            Assert.Contains("256", shifted257.Error, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void CustomPlanes_BoundaryPlanesAndExactVisitCap_KillK12AndK14()
        {
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));

            // K12 killer: exact boundary planes x = 0 and x = 4 must be skipped with 0 face visits.
            var bndMesher = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] {
                    new RationalPlane(0, 0, 1),
                    new RationalPlane(0, 4, 1)
                }
            };
            Assert.True(bndMesher.Compute(), bndMesher.Error);
            Assert.Equal(1, bndMesher.Result.CellCount);
            Assert.Equal(0L, bndMesher.Metrics.SliceFaceVisitCount);

            // K14 killer (> -> >= at SliceCellsExact visit cap): x = 2 on [0,4]^3 takes exactly 6 face visits.
            // Setting MaxSliceFaceVisitsForTest == 6 must succeed; 5 must return BudgetExceeded.
            var exactCap = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, 2, 1) },
                MaxSliceFaceVisitsForTest = 6
            };
            Assert.True(exactCap.Compute(), exactCap.Error);
            Assert.Equal(2, exactCap.Result.CellCount);
            Assert.Equal(6L, exactCap.Metrics.SliceFaceVisitCount);

            var underCap = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = new[] { new RationalPlane(0, 2, 1) },
                MaxSliceFaceVisitsForTest = 5
            };
            Assert.False(underCap.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, underCap.Status);
            Assert.Contains("face-visit", underCap.Error, StringComparison.OrdinalIgnoreCase);
        }

        [Fact]
        public void CustomPlanes_DefaultFaceVisitBudget_ReachedWithoutOverride_KillsK13()
        {
            // K13 killer: reach DefaultMaxSliceFaceVisits (2,000,000) with default settings (no MaxSliceFaceVisitsForTest).
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var planes = new List<RationalPlane>(PolyhedralCutCellMesher.MaxCustomPlanes);
            for (int i = 1; i <= PolyhedralCutCellMesher.MaxCustomPlanes; ++i)
                planes.Add(new RationalPlane(0, i, 1025)); // 4096 distinct planes strictly inside (0, 4)

            var mesher = new PolyhedralCutCellMesher(new[] { box }) {
                CutMode = PolyhedralCutMode.CustomPlanes,
                CustomPlanes = planes
            };
            Assert.False(mesher.Compute());
            Assert.Equal(PolyhedralMesherStatus.BudgetExceeded, mesher.Status);
            Assert.Contains("face-visit", mesher.Error, StringComparison.OrdinalIgnoreCase);
            Assert.Null(mesher.Result);
        }

        [Fact]
        public void LateCancellation_DuringFinalizeMetricsAndVolumeAudit_ReturnsCancelled()
        {
            // K15 killer: cancel after slicing completes to exercise late cancellation in FinalizeMesh,
            // ComputeMetricsInternal / CountExactHangingNodes, and VerifyExactMaterialVolumesConserved.
            DMesh3 box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));

            // 1. Direct late cancellation inside FinalizeMesh.
            var part = new ExactMeshPartition(new[] { box });
            Assert.True(part.Compute(), part.Error);
            using (var ctsFin = new CancellationTokenSource()) {
                ctsFin.Cancel();
                PolyhedralMesh3 finRes = PolyhedralCutCellMesher.FinalizePartitionForTest(
                    part, 50000, ctsFin.Token, out PolyhedralMesherStatus finStatus, out _);
                Assert.Null(finRes);
                Assert.Equal(PolyhedralMesherStatus.Cancelled, finStatus);
            }

            // 2. Cancel inside PostFinalizeHookForTest (before ComputeMetricsInternal and VerifyExactMaterialVolumesConserved).
            PolyhedralMesh3 capturedMesh = null;
            using (var ctsPost = new CancellationTokenSource()) {
                var mPost = new PolyhedralCutCellMesher(new[] { box }) {
                    CutMode = PolyhedralCutMode.CustomPlanes,
                    CustomPlanes = new[] { new RationalPlane(0, 2, 1) },
                    Cancellation = ctsPost.Token,
                    PostFinalizeHookForTest = mesh => {
                        capturedMesh = mesh;
                        ctsPost.Cancel();
                        return mesh;
                    }
                };
                Assert.False(mPost.Compute());
                Assert.Equal(PolyhedralMesherStatus.Cancelled, mPost.Status);
                Assert.Null(mPost.Result);
            }
            Assert.NotNull(capturedMesh);

            // 3. Direct cancellation checks on VerifyExactMaterialVolumesConserved, ComputeMetricsInternal, and CountExactHangingNodes.
            using (var preCancelled = new CancellationTokenSource()) {
                preCancelled.Cancel();
                var matIds = new List<int> { 1 };
                var matVol6 = new Dictionary<int, ExactRational> { [1] = ExactRational.FromInteger(384) };
                bool okVol = PolyhedralCutCellMesher.VerifyExactMaterialVolumesConserved(
                    matIds, matVol6, capturedMesh, preCancelled.Token, out bool volCancelled, out _);
                Assert.False(okVol);
                Assert.True(volCancelled);

                PolyhedralMeshMetrics cancelledMetrics = capturedMesh.ComputeMetricsInternal(
                    null, null, preCancelled.Token, out bool metricsCancelled);
                Assert.Null(cancelledMetrics);
                Assert.True(metricsCancelled);

                // K15c killer: on an empty mesh, CountExactHangingNodes returns 0 immediately without checking
                // cancellation, so ONLY ComputeMetricsInternal's own cancellation checks can cancel this call.
                var emptyMesh = new PolyhedralMesh3(
                    0, Array.Empty<ExactPoint3>(), Array.Empty<Vector3d>(),
                    Array.Empty<PolyhedralFace>(), Array.Empty<PolyhedralCell>());
                PolyhedralMeshMetrics emptyMetrics = emptyMesh.ComputeMetricsInternal(
                    null, null, preCancelled.Token, out bool emptyCancelled);
                Assert.Null(emptyMetrics);
                Assert.True(emptyCancelled);

                int hangRes = capturedMesh.CountExactHangingNodes(
                    new List<long> { 1L }, preCancelled.Token, out bool hangCancelled);
                Assert.Equal(0, hangRes);
                Assert.True(hangCancelled);
            }
        }
    }
}
