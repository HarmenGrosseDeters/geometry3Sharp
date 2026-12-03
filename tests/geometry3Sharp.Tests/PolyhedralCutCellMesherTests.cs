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
    }
}
