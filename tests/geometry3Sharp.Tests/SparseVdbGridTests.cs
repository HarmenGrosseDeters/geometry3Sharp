#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit, invariance, determinism, and mutation tests for <c>spatial/Vdb/</c> (WP 5D, Tier L).
    /// Explicitly kills hand mutants M1-M10 documented in docs/internal/design/SPARSE_VDB_GRID.md.
    /// </summary>
    public class SparseVdbGridTests
    {
        // ---------- Helpers ----------

        private static DMesh3 MakeBox(Vector3d center, Vector3d halfExtents)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(center, halfExtents)
            }.Generate().MakeDMesh();
        }

        private static DMesh3 MakeSphere(Vector3d center, double radius, int edgeVertices = 8)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube {
                Radius = radius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        private static DMesh3 MakeHollowBox(double outerHalf, double innerHalf)
        {
            DMesh3 outer = MakeBox(Vector3d.Zero, outerHalf * Vector3d.One);
            DMesh3 inner = MakeBox(Vector3d.Zero, innerHalf * Vector3d.One);
            inner.ReverseOrientation();
            new MeshEditor(outer).AppendMesh(inner);
            return outer;
        }

        private static DMesh3 MakeLShapePrism(double height = 1.0)
        {
            // L-shaped polygon extruded along Z (strictly dyadic coordinates).
            var poly = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(1.0, 0.0),
                new Vector2d(1.0, 0.5),
                new Vector2d(0.5, 0.5),
                new Vector2d(0.5, 1.0),
                new Vector2d(0.0, 1.0)
            });
            var m = new DMesh3();
            int n = poly.VertexCount;
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 0.0));
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, height));
            // Bottom cap (CCW from -Z => normal -Z)
            int[] bot = { 0, 2, 1, 0, 3, 2, 0, 4, 3, 0, 5, 4 };
            for (int i = 0; i < bot.Length; i += 3)
                m.AppendTriangle(bot[i], bot[i + 1], bot[i + 2]);
            // Top cap (normal +Z)
            int[] top = { 6, 7, 8, 6, 8, 9, 6, 9, 10, 6, 10, 11 };
            for (int i = 0; i < top.Length; i += 3)
                m.AppendTriangle(top[i], top[i + 1], top[i + 2]);
            // Side quads
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        private static double BruteForceSignedDistance(DMesh3 mesh, DMeshAABBTree3 tree, Vector3d p)
        {
            double minD2 = double.PositiveInfinity;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in mesh.TriangleIndices()) {
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                var tri = new Triangle3d(a, b, c);
                double d2 = DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out _, out _);
                if (d2 < minD2)
                    minD2 = d2;
            }
            double d = Math.Sqrt(minD2);
            if (d == 0.0) return 0.0;
            double w = tree.WindingNumber(p);
            return w >= 0.5 ? -d : d;
        }

        private static void AssertGridsBitIdentical<T>(SparseVoxelGrid<T> expected, SparseVoxelGrid<T> actual)
        {
            Assert.Equal(expected.Origin, actual.Origin);
            Assert.Equal(expected.VoxelSize, actual.VoxelSize);
            Assert.Equal(expected.LeafCount, actual.LeafCount);
            Assert.Equal(expected.InternalNodeCount, actual.InternalNodeCount);
            Assert.Equal(expected.RootEntryCount, actual.RootEntryCount);
            Assert.Equal(expected.ActiveVoxelCount, actual.ActiveVoxelCount);

            List<VdbLeafNode<T>> le = expected.GetSortedLeaves();
            List<VdbLeafNode<T>> la = actual.GetSortedLeaves();
            Assert.Equal(le.Count, la.Count);
            for (int i = 0; i < le.Count; ++i) {
                Assert.Equal(le[i].LeafKey, la[i].LeafKey);
                Assert.Equal(le[i].ActiveVoxelCount, la[i].ActiveVoxelCount);
                for (int w = 0; w < VdbCoords.LeafBitWords; ++w)
                    Assert.Equal(le[i].ActiveMask[w], la[i].ActiveMask[w]);
                for (int s = 0; s < VdbCoords.LeafSize; ++s) {
                    if (typeof(T) == typeof(double)) {
                        long be = BitConverter.DoubleToInt64Bits((double)(object)le[i].Values[s]!);
                        long ba = BitConverter.DoubleToInt64Bits((double)(object)la[i].Values[s]!);
                        Assert.Equal(be, ba);
                    } else if (typeof(T) == typeof(float)) {
                        float fe = (float)(object)le[i].Values[s]!;
                        float fa = (float)(object)la[i].Values[s]!;
                        Assert.Equal(BitConverter.DoubleToInt64Bits(fe), BitConverter.DoubleToInt64Bits(fa));
                    } else {
                        Assert.Equal(le[i].Values[s], la[i].Values[s]);
                    }
                }
            }
        }

        // ---------- M1: Signed Euclidean Coordinate Decomposition ----------

        [Fact]
        public void NegativeCoordinates_RoundTripAndCrossBoundary()
        {
            // Kills M1 (truncating division / modulo instead of Euclidean floor/shift).
            int[] coords = { -1, -8, -9, -128, -129, 0, 1, 7, 8, 127, 128, int.MinValue, int.MaxValue };
            foreach (int c in coords) {
                VdbCoords.Decompose(c, c, c, out VdbBlockKey rootKey, out int iSlot, out int lSlot);
                int ix = iSlot & VdbCoords.InternalMask;
                int lx = lSlot & VdbCoords.LeafMask;
                Assert.InRange(ix, 0, 15);
                Assert.InRange(lx, 0, 7);
                long reconstructed = ((long)rootKey.X * VdbCoords.RootDim) + (ix * VdbCoords.LeafDim) + lx;
                Assert.Equal((long)c, reconstructed);
            }

            Assert.Equal(-1, VdbCoords.ToRootKey(-1, 0, 0).X);
            Assert.Equal(-1, VdbCoords.ToRootKey(-128, 0, 0).X);
            Assert.Equal(-2, VdbCoords.ToRootKey(-129, 0, 0).X);
            Assert.Equal(-1, VdbCoords.ToLeafKey(-1, 0, 0).X);
            Assert.Equal(-1, VdbCoords.ToLeafKey(-8, 0, 0).X);
            Assert.Equal(-2, VdbCoords.ToLeafKey(-9, 0, 0).X);

            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 0.5, 10.0);
            int[] writeCoords = { -129, -128, -9, -8, -1, 0, 7, 8, 127, 128 };
            for (int i = 0; i < writeCoords.Length; ++i) {
                int v = writeCoords[i];
                grid.SetValueOn(v, -v, v - 1, i + 1.25);
            }
            for (int i = 0; i < writeCoords.Length; ++i) {
                int v = writeCoords[i];
                Assert.True(grid.IsValueOn(v, -v, v - 1));
                Assert.Equal(i + 1.25, grid.GetValue(v, -v, v - 1));
                Assert.False(grid.IsValueOn(v + 1, -v, v - 1));
                Assert.Equal(10.0, grid.GetValue(v + 1, -v, v - 1));
            }
            Assert.Equal(new Vector3i(-1, -2, 0), grid.WorldToIndexFloor(new Vector3d(-0.01, -0.75, 0.49)));
            Assert.Throws<ArgumentOutOfRangeException>(() => grid.WorldToIndexFloor(new Vector3d(1e20, 0, 0)));
            Assert.Throws<ArgumentException>(() => grid.WorldToIndexFloor(new Vector3d(double.NaN, 0, 0)));
        }

        // ---------- M2: Tile Split & Active Flag Preservation ----------

        [Fact]
        public void TileSplit_PreservesSurroundingTileValuesAndActiveFlags()
        {
            // Kills M2 (missing pre-fill or overlapping ChildMask/ValueMask when splitting root or internal tiles).
            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 5.0);
            grid.SetTile(-1, 0, 0, -3.0, isActive: true);
            Assert.Equal(0, grid.LeafCount);
            Assert.Equal(0, grid.InternalNodeCount);
            Assert.Equal(VdbCoords.RootVoxelCount, grid.ActiveVoxelCount);

            // Split root tile -> internal -> leaf by writing one inactive voxel.
            grid.SetValueOff(-5, 3, 2, 7.0);
            Assert.Equal(1, grid.InternalNodeCount);
            Assert.Equal(1, grid.LeafCount);
            Assert.Equal(VdbCoords.RootVoxelCount - 1, grid.ActiveVoxelCount);
            Assert.Equal(7.0, grid.GetValue(-5, 3, 2));
            Assert.False(grid.IsValueOn(-5, 3, 2));

            // Every sibling voxel in leaf (-1, 0, 0) must keep -3.0 and active=true.
            for (int z = 0; z < 8; ++z) {
                for (int y = 0; y < 8; ++y) {
                    for (int x = -8; x < 0; ++x) {
                        if (x == -5 && y == 3 && z == 2) continue;
                        Assert.Equal(-3.0, grid.GetValue(x, y, z));
                        Assert.True(grid.IsValueOn(x, y, z));
                    }
                }
            }

            // Sibling internal tile must remain active at -3.0.
            Assert.Equal(-3.0, grid.GetValue(-16, 10, 10));
            Assert.True(grid.IsValueOn(-16, 10, 10));

            // Assert ChildMask & ValueMask disjoint invariant directly.
            VdbRootEntry<double>? entry = grid.TryGetRootEntry(new VdbBlockKey(-1, 0, 0));
            Assert.NotNull(entry?.Child);
            for (int w = 0; w < VdbCoords.InternalBitWords; ++w)
                Assert.Equal(0UL, entry!.Child!.ChildMask[w] & entry.Child.ValueMask[w]);

            // SetLeafTile replaces the leaf and restores uniform active tile count.
            grid.SetLeafTile(-1, 0, 0, -3.0, isActive: true);
            Assert.Equal(0, grid.LeafCount);
            Assert.Equal(VdbCoords.RootVoxelCount, grid.ActiveVoxelCount);
        }

        [Fact]
        public void Prune_And_Clone_PreserveExactTopologyAndIndependence()
        {
            var grid = new SparseVoxelGrid<double>(new Vector3d(1, 2, 3), 0.25, 4.0, halfWidthVoxels: 2);
            grid.SetValueOn(0, 0, 0, 4.0);
            grid.SetValueOff(0, 0, 0, 4.0);
            grid.Prune();
            Assert.Equal(0, grid.LeafCount);
            Assert.Equal(0, grid.InternalNodeCount);
            Assert.Equal(0, grid.RootEntryCount);
            Assert.Equal(0, grid.EstimatedMemoryBytes);

            grid.SetValueOn(1, 2, 3, -1.5);
            SparseVoxelGrid<double> clone = grid.Clone();
            clone.SetValueOn(1, 2, 3, 2.5);
            Assert.Equal(-1.5, grid.GetValue(1, 2, 3));
            Assert.Equal(2.5, clone.GetValue(1, 2, 3));
            Assert.Equal(1, grid.ActiveVoxelCount);

            // Uniform non-background leaf collapses into an internal tile, then a root tile.
            var tileGrid = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 5.0);
            tileGrid.SetTile(0, 0, 0, -5.0, isActive: false);
            tileGrid.SetValueOn(0, 0, 0, -5.0);
            tileGrid.SetValueOff(0, 0, 0, -5.0);
            tileGrid.Prune();
            Assert.Equal(0, tileGrid.LeafCount);
            Assert.Equal(0, tileGrid.InternalNodeCount);
            Assert.Equal(1, tileGrid.RootEntryCount);
            Assert.Equal(-5.0, tileGrid.GetValue(10, 10, 10));
        }

        // ---------- M3: Accessor Cache Invalidation & Trilinear Sampling ----------

        [Fact]
        public void Accessor_InvalidatesCacheAfterPruneClearAndSetTile()
        {
            // Kills M3 (missing TopologyVersion check in SparseGridAccessor).
            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 0.5, 3.0);
            SparseGridAccessor<double> acc = grid.CreateAccessor();

            // Background miss followed by SetValueOn on same root block.
            Assert.Equal(3.0, acc.GetValue(1, 1, 1));
            acc.SetValueOn(1, 1, 1, -0.5);
            Assert.Equal(-0.5, acc.GetValue(1, 1, 1));
            Assert.True(acc.IsValueOn(1, 1, 1));
            Assert.True(acc.CacheHits > 0);

            grid.SetLeafTile(0, 0, 0, -2.0, isActive: false);
            Assert.Equal(-2.0, acc.GetValue(1, 1, 1));
            Assert.False(acc.IsValueOn(1, 1, 1));

            grid.SetTile(0, 0, 0, -3.0, isActive: true);
            Assert.Equal(-3.0, acc.GetValue(1, 1, 1));
            Assert.True(acc.IsValueOn(1, 1, 1));

            grid.SetValueOff(1, 1, 1, 3.0);
            grid.Prune();
            Assert.Equal(3.0, acc.GetValue(1, 1, 1));
            Assert.False(acc.IsValueOn(1, 1, 1));

            grid.SetValueOn(2, 2, 2, 1.25);
            Assert.Equal(1.25, acc.GetValue(2, 2, 2));
            grid.Clear();
            Assert.Equal(3.0, acc.GetValue(2, 2, 2));
            Assert.False(acc.IsValueOn(2, 2, 2));
        }

        [Fact]
        public void Accessor_SampleTrilinear_MatchesLinearField()
        {
            var gD = new SparseVoxelGrid<double>(new Vector3d(10, 20, 30), 0.5, 0.0);
            var gF = new SparseVoxelGrid<float>(new Vector3d(10, 20, 30), 0.5, 0.0f);
            for (int z = -2; z <= 2; ++z) {
                for (int y = -2; y <= 2; ++y) {
                    for (int x = -2; x <= 2; ++x) {
                        double val = 2.0 * x - 3.0 * y + 0.5 * z;
                        gD.SetValueOn(x, y, z, val);
                        gF.SetValueOn(x, y, z, (float)val);
                    }
                }
            }
            SparseGridAccessor<double> aD = gD.CreateAccessor();
            SparseGridAccessor<float> aF = gF.CreateAccessor();

            var idx = new Vector3d(-1.25, 0.75, 0.5);
            double expected = 2.0 * idx.x - 3.0 * idx.y + 0.5 * idx.z;
            Assert.Equal(expected, aD.SampleTrilinear(idx), 12);
            Assert.Equal(expected, aF.SampleTrilinear(idx), 5);
            Assert.Equal(expected, aD.SampleTrilinearWorld(gD.IndexToWorld(idx)), 12);
            Assert.Equal(0.0, aD.SampleTrilinear(new Vector3d(1e20, 0, 0)));
            Assert.True(double.IsNaN(aD.SampleTrilinear(new Vector3d(double.NaN, 0, 0))));
        }

        // ---------- M4: MaxActiveLeaves Exact Boundary & Rollback ----------

        [Fact]
        public void MaxActiveLeaves_ExactBoundaryAndRollback()
        {
            // Kills M4 (> instead of >=, or mutating LeafCount/masks before capacity check).
            Assert.Equal(262_144, SparseVoxelGrid<float>.DefaultMaxActiveLeaves);

            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 5.0, maxActiveLeaves: 2);
            grid.SetValueOn(0, 0, 0, 1.0);
            grid.SetValueOn(8, 0, 0, 2.0);
            Assert.Equal(2, grid.LeafCount);

            Assert.Throws<InvalidOperationException>(() => grid.SetValueOn(16, 0, 0, 3.0));
            Assert.Equal(2, grid.LeafCount);
            Assert.Equal(5.0, grid.GetValue(16, 0, 0));
            Assert.Equal(1.0, grid.GetValue(0, 0, 0));
            Assert.Equal(2.0, grid.GetValue(8, 0, 0));

            Assert.Throws<InvalidOperationException>(() => grid.SetValueOff(200, 0, 0, -1.0));
            Assert.Equal(2, grid.LeafCount);
            Assert.Equal(0, grid.TryGetRootEntry(new VdbBlockKey(1, 0, 0))?.Child?.ChildCount ?? 0);

            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One);
            Assert.Throws<InvalidOperationException>(() =>
                SparseMeshSdfBuilder.BuildFloat(box, 0.2, halfWidthVoxels: 2, maxActiveLeaves: 2));
        }

        // ---------- M5 & M6: Mesh-to-SDF Exactness, Interior/Cavity Tiles & Thin Walls ----------

        [Fact]
        public void MeshSdf_ExactnessAgainstOracle_BoxSphereLShapeHollow()
        {
            // Kills M6 (and verifies <= 1e-12 double / <= 1e-6 float accuracy on 4 shapes).
            (string name, DMesh3 mesh, double voxelSize)[] cases = {
                ("box", MakeBox(Vector3d.Zero, new Vector3d(0.5, 0.4, 0.3)), 0.2),
                ("sphere", MakeSphere(new Vector3d(0.1, -0.2, 0.05), 0.5, edgeVertices: 6), 0.2),
                ("lshape", MakeLShapePrism(0.75), 0.25),
                ("hollow", MakeHollowBox(0.8, 0.35), 0.2)
            };

            foreach (var (name, mesh, h) in cases) {
                var tree = new DMeshAABBTree3(mesh, autoBuild: true);
                SparseVoxelGrid<double> gD = SparseMeshSdfBuilder.BuildDouble(mesh, h, halfWidthVoxels: 2);
                SparseVoxelGrid<float> gF = SparseMeshSdfBuilder.BuildFloat(mesh, h, halfWidthVoxels: 2);

                Assert.True(gD.ActiveLeafVoxelCount > 0, name);
                double maxErrD = 0.0, maxErrF = 0.0;
                foreach (var kv in gD.EnumerateActiveLeafVoxels()) {
                    Vector3d wp = gD.IndexToWorld(kv.Key);
                    double exact = BruteForceSignedDistance(mesh, tree, wp);
                    double errD = Math.Abs(kv.Value - exact);
                    if (errD > maxErrD) maxErrD = errD;
                    double errF = Math.Abs(gF.GetValue(kv.Key) - exact);
                    if (errF > maxErrF) maxErrF = errF;
                }
                Assert.True(maxErrD <= 1e-12, $"{name} double maxErr={maxErrD}");
                Assert.True(maxErrF <= 1e-6, $"{name} float maxErr={maxErrF}");
            }
        }

        [Fact]
        public void MeshSdf_DeepInteriorAndCavitySignFill()
        {
            // Kills M5 (omitting Phase 3 interior tile flood-fill leaves deep interior at +bandWidth).
            DMesh3 solidBox = MakeBox(Vector3d.Zero, new Vector3d(8.0, 8.0, 8.0));
            double h = 0.5;
            int halfWidth = 2;
            double band = h * halfWidth;
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(
                solidBox, h, halfWidth, origin: new Vector3d(-10.0, -10.0, -10.0));

            Vector3i centerIdx = sdf.WorldToIndexFloor(Vector3d.Zero);
            Assert.Null(sdf.TryGetLeaf(VdbCoords.ToLeafKey(centerIdx.x, centerIdx.y, centerIdx.z)));
            Assert.Equal(-band, sdf.GetValue(centerIdx));
            Assert.False(sdf.IsValueOn(centerIdx));
            Assert.Equal(band, sdf.GetValue(sdf.WorldToIndexFloor(new Vector3d(20.0, 0.0, 0.0))));

            // Hollow box: interior solid wall is negative, enclosed cavity center is positive (+band).
            DMesh3 hollow = MakeHollowBox(4.0, 2.5);
            SparseVoxelGrid<double> hSdf = SparseMeshSdfBuilder.BuildDouble(
                hollow, 0.25, halfWidthVoxels: 2, origin: new Vector3d(-6.0, -6.0, -6.0));
            Assert.Equal(0.5, hSdf.GetValue(hSdf.WorldToIndexFloor(Vector3d.Zero)));
            Assert.Equal(-0.5, hSdf.GetValue(hSdf.WorldToIndexFloor(new Vector3d(3.25, 0.0, 0.0))));
            Assert.Equal(0.5, hSdf.GetValue(hSdf.WorldToIndexFloor(new Vector3d(6.0, 0.0, 0.0))));
        }

        [Fact]
        public void MeshSdf_ThinWall_NoSignBleedAcrossSurface()
        {
            // Kills M6 (unsafe sign propagation across adjacent voxels separated by a thin solid wall).
            // With h=0.25 and plate spanning x=[0.15, 0.35], x=0.25 is inside (d=0.10) while x=0.0 and x=0.5 are outside (d=0.15):
            // d(p) + d(q) = 0.25 == h (not strictly > h), so propagation must NOT bleed across the faces.
            double h = 0.25;
            DMesh3 thinPlate = MakeBox(new Vector3d(0.25, 0.0, 0.0), new Vector3d(0.1, 1.0, 1.0));
            var tree = new DMeshAABBTree3(thinPlate, autoBuild: true);
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(
                thinPlate, h, halfWidthVoxels: 2, origin: new Vector3d(-1.0, -1.5, -1.5));

            foreach (var kv in sdf.EnumerateActiveLeafVoxels()) {
                Vector3d wp = sdf.IndexToWorld(kv.Key);
                double exact = BruteForceSignedDistance(thinPlate, tree, wp);
                Assert.True(Math.Abs(kv.Value - exact) <= 1e-12, $"mismatch at {kv.Key}: got {kv.Value}, exact {exact}");
            }
        }

        [Fact]
        public void MeshSdf_ParallelEqualsSerial_Reuse_InvalidInputs_AndCancellation()
        {
            DMesh3 sphere = MakeSphere(Vector3d.Zero, 1.0, edgeVertices: 6);
            SparseVoxelGrid<double> parD = SparseMeshSdfBuilder.BuildDouble(sphere, 0.2, 2, allowParallel: true);
            SparseVoxelGrid<double> serD = SparseMeshSdfBuilder.BuildDouble(sphere, 0.2, 2, allowParallel: false);
            AssertGridsBitIdentical(serD, parD);

            SparseVoxelGrid<float> parF = SparseMeshSdfBuilder.BuildFloat(sphere, 0.2, 2, allowParallel: true);
            SparseVoxelGrid<float> serF = SparseMeshSdfBuilder.BuildFloat(sphere, 0.2, 2, allowParallel: false);
            AssertGridsBitIdentical(serF, parF);

            // Reuse single builder instance on A then B.
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(0.8, 0.6, 0.7));
            var reusable = new SparseMeshSdfBuilder { VoxelSize = 0.2, HalfWidthVoxels = 2, AllowParallel = true };
            SparseVoxelGrid<double> rBox = reusable.BuildDouble(box);
            SparseVoxelGrid<double> rSphere = reusable.BuildDouble(sphere);
            AssertGridsBitIdentical(SparseMeshSdfBuilder.BuildDouble(box, 0.2, 2), rBox);
            AssertGridsBitIdentical(parD, rSphere);

            // Unused far outlier vertex must not blow up bounds (Class 2).
            DMesh3 withOutlier = new DMesh3(box);
            withOutlier.AppendVertex(new Vector3d(1e9, 1e9, 1e9));
            SparseVoxelGrid<double> outlierSdf = SparseMeshSdfBuilder.BuildDouble(withOutlier, 0.2, 2);
            AssertGridsBitIdentical(rBox, outlierSdf);

            // Invalid input validation.
            Assert.Throws<ArgumentNullException>(() => SparseMeshSdfBuilder.BuildFloat(null!, 0.1));
            Assert.Throws<ArgumentException>(() => SparseMeshSdfBuilder.BuildFloat(new DMesh3(), 0.1));
            var nanMesh = new DMesh3(box);
            nanMesh.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            Assert.Throws<ArgumentException>(() => SparseMeshSdfBuilder.BuildFloat(nanMesh, 0.2));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseMeshSdfBuilder.BuildFloat(box, 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseMeshSdfBuilder.BuildFloat(box, double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseMeshSdfBuilder.BuildFloat(box, 0.2, halfWidthVoxels: 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseMeshSdfBuilder.BuildFloat(box, 0.2, halfWidthVoxels: 2000));
            Assert.Throws<ArgumentException>(() => SparseMeshSdfBuilder.BuildFloat(box, 0.2, origin: new Vector3d(double.PositiveInfinity, 0, 0)));

            // Pre-cancelled token throws cleanly.
            var cts = new CancellationTokenSource();
            cts.Cancel();
            Assert.Throws<OperationCanceledException>(() =>
                SparseMeshSdfBuilder.BuildDouble(sphere, 0.2, 2, cancellationToken: cts.Token));
        }

        // ---------- M7 & M8: CSG, Smooth Blends, Offsets Beyond Band & Smoothing ----------

        [Fact]
        public void Csg_UnionDifferenceIntersection_CleanAndExpectedVolume()
        {
            var origin = new Vector3d(-2.5, -2.5, -2.5);
            double h = 0.125;
            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One); // volume 8.0
            DMesh3 sphere = MakeSphere(new Vector3d(0.75, 0.0, 0.0), 0.75, edgeVertices: 8);

            SparseVoxelGrid<double> gA = SparseMeshSdfBuilder.BuildDouble(box, h, 3, origin);
            SparseVoxelGrid<double> gB = SparseMeshSdfBuilder.BuildDouble(sphere, h, 3, origin);

            DMesh3 mA = SparseMarchingCubes.ExtractMesh(gA);
            DMesh3 mUnion = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Union(gA, gB));
            DMesh3 mDiff = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Difference(gA, gB));
            DMesh3 mInter = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Intersection(gA, gB));

            foreach (DMesh3 m in new[] { mUnion, mDiff, mInter }) {
                Assert.True(Invariance.AllFinite(m));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            }
            double vA = Invariance.Volume(mA);
            double vU = Invariance.Volume(mUnion);
            double vD = Invariance.Volume(mDiff);
            double vI = Invariance.Volume(mInter);
            Assert.True(vU > vA && vD < vA && vI > 0.2 && vI < vA);
            Assert.True(Math.Abs((vD + vI) - vA) < 0.25, $"vD={vD}, vI={vI}, vA={vA}");

            // Float overload works cleanly too.
            SparseVoxelGrid<float> fA = SparseMeshSdfBuilder.BuildFloat(box, h, 3, origin);
            SparseVoxelGrid<float> fB = SparseMeshSdfBuilder.BuildFloat(sphere, h, 3, origin);
            DMesh3 mfU = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Union(fA, fB));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mfU));

            // Grid compatibility checks.
            SparseVoxelGrid<double> badStep = SparseMeshSdfBuilder.BuildDouble(box, 0.25, 3, origin);
            SparseVoxelGrid<double> badOrig = SparseMeshSdfBuilder.BuildDouble(box, h, 3, new Vector3d(-2.0, -2.5, -2.5));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(gA, badStep));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Difference(gA, badOrig));
        }

        [Fact]
        public void Csg_SmoothUnion_PreservesBackgroundAndInteriorTiles()
        {
            // Kills M7 (unconditional smooth blend shifting saturated +band/-band tiles by -k/4).
            var origin = new Vector3d(-3.0, -3.0, -3.0);
            double h = 0.15;
            int halfWidth = 3;
            double band = h * halfWidth;
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(1.2, 1.2, 1.2));
            DMesh3 sphere = MakeSphere(new Vector3d(1.0, 0.0, 0.0), 0.7, edgeVertices: 8);

            SparseVoxelGrid<double> gA = SparseMeshSdfBuilder.BuildDouble(box, h, halfWidth, origin);
            SparseVoxelGrid<double> gB = SparseMeshSdfBuilder.BuildDouble(sphere, h, halfWidth, origin);

            double k = 0.25;
            SparseVoxelGrid<double> sUnion = SparseLevelSetOps.SmoothUnion(gA, gB, k);
            SparseVoxelGrid<double> sDiff = SparseLevelSetOps.SmoothDifference(gA, gB, k);
            SparseVoxelGrid<double> sInter = SparseLevelSetOps.SmoothIntersection(gA, gB, k);

            // Far exterior and deep interior (distance >= 0.90 > band 0.45) must stay strictly ±band.
            Vector3i farOut = sUnion.WorldToIndexFloor(new Vector3d(5.0, 5.0, 5.0));
            Vector3i deepIn = sUnion.WorldToIndexFloor(new Vector3d(-0.3, 0.0, 0.0));
            Vector3i deepInCutter = sDiff.WorldToIndexFloor(new Vector3d(1.0, 0.0, 0.0));

            Assert.Equal(band, sUnion.GetValue(farOut));
            Assert.Equal(-band, sUnion.GetValue(deepIn));
            Assert.Equal(band, sDiff.GetValue(farOut));
            Assert.Equal(-band, sDiff.GetValue(deepIn));
            Assert.Equal(band, sDiff.GetValue(deepInCutter));
            Assert.Equal(band, sInter.GetValue(farOut));

            DMesh3 mU = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Union(gA, gB));
            DMesh3 mSU = SparseMarchingCubes.ExtractMesh(sUnion);
            DMesh3 mSD = SparseMarchingCubes.ExtractMesh(sDiff);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mSU));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mSD));
            Assert.True(Invariance.Volume(mSU) > Invariance.Volume(mU));

            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothUnion(gA, gB, 0.0));
        }

        [Fact]
        public void LevelSetOps_LargeDilateAndErode_BeyondHalfWidth()
        {
            // Kills M8 (shifting values without FMM band expansion/reinitialization loses zero level set).
            var origin = new Vector3d(-2.5, -2.5, -2.5);
            double h = 0.1;
            int halfWidth = 3; // band = 0.3
            DMesh3 sphere = MakeSphere(Vector3d.Zero, 1.0, edgeVertices: 8);
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(sphere, h, halfWidth, origin);

            // Offset magnitude 0.5 = 5*h > 3*h half-width!
            SparseVoxelGrid<double> dilated = SparseLevelSetOps.Dilate(sdf, 0.5);
            SparseVoxelGrid<double> eroded = SparseLevelSetOps.Erode(sdf, 0.5);
            SparseVoxelGrid<double> opened = SparseLevelSetOps.Open(sdf, 0.2);
            SparseVoxelGrid<double> closed = SparseLevelSetOps.Close(sdf, 0.2);

            DMesh3 mDil = SparseMarchingCubes.ExtractMesh(dilated);
            DMesh3 mEro = SparseMarchingCubes.ExtractMesh(eroded);
            DMesh3 mOpen = SparseMarchingCubes.ExtractMesh(opened);
            DMesh3 mClose = SparseMarchingCubes.ExtractMesh(closed);

            foreach (DMesh3 m in new[] { mDil, mEro, mOpen, mClose }) {
                Assert.True(Invariance.AllFinite(m));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            }

            double expectedDilVol = (4.0 / 3.0) * Math.PI * 1.5 * 1.5 * 1.5;
            double expectedEroVol = (4.0 / 3.0) * Math.PI * 0.5 * 0.5 * 0.5;
            Assert.True(Math.Abs(Invariance.Volume(mDil) - expectedDilVol) / expectedDilVol < 0.08, $"dilVol={Invariance.Volume(mDil)} vs {expectedDilVol}");
            Assert.True(Math.Abs(Invariance.Volume(mEro) - expectedEroVol) / expectedEroVol < 0.20, $"eroVol={Invariance.Volume(mEro)} vs {expectedEroVol}");

            // Complete erosion collapses cleanly to an empty mesh.
            SparseVoxelGrid<double> vanished = SparseLevelSetOps.Erode(sdf, 1.5);
            Assert.Equal(0, SparseMarchingCubes.ExtractMesh(vanished).TriangleCount);

            // Smoothing preserves cleanliness and shrinks sphere under mean curvature flow.
            DMesh3 mOrig = SparseMarchingCubes.ExtractMesh(sdf);
            SparseVoxelGrid<double> gSmooth = SparseLevelSetOps.SmoothGaussian(sdf, iterations: 2, weight: 0.4);
            SparseVoxelGrid<double> mcSmooth = SparseLevelSetOps.SmoothMeanCurvature(sdf, iterations: 3, dt: 0.1);
            DMesh3 mGS = SparseMarchingCubes.ExtractMesh(gSmooth);
            DMesh3 mMCS = SparseMarchingCubes.ExtractMesh(mcSmooth);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mGS));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mMCS));
            Assert.True(Invariance.Volume(mMCS) < Invariance.Volume(mOrig));
        }

        [Fact]
        public void LevelSetOps_ParallelEqualsSerial_AndCancellation()
        {
            var origin = new Vector3d(-2.0, -2.0, -2.0);
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(0.8, 0.8, 0.8));
            DMesh3 sph = MakeSphere(new Vector3d(0.5, 0.0, 0.0), 0.7, edgeVertices: 6);
            SparseVoxelGrid<double> gA = SparseMeshSdfBuilder.BuildDouble(box, 0.15, 3, origin);
            SparseVoxelGrid<double> gB = SparseMeshSdfBuilder.BuildDouble(sph, 0.15, 3, origin);

            AssertGridsBitIdentical(
                SparseLevelSetOps.Union(gA, gB, allowParallel: false),
                SparseLevelSetOps.Union(gA, gB, allowParallel: true));
            AssertGridsBitIdentical(
                SparseLevelSetOps.SmoothUnion(gA, gB, 0.2, allowParallel: false),
                SparseLevelSetOps.SmoothUnion(gA, gB, 0.2, allowParallel: true));
            AssertGridsBitIdentical(
                SparseLevelSetOps.Dilate(gA, 0.45, allowParallel: false),
                SparseLevelSetOps.Dilate(gA, 0.45, allowParallel: true));
            AssertGridsBitIdentical(
                SparseLevelSetOps.SmoothGaussian(gA, 2, 0.4, allowParallel: false),
                SparseLevelSetOps.SmoothGaussian(gA, 2, 0.4, allowParallel: true));
            AssertGridsBitIdentical(
                SparseLevelSetOps.SmoothMeanCurvature(gA, 2, 0.1, allowParallel: false),
                SparseLevelSetOps.SmoothMeanCurvature(gA, 2, 0.1, allowParallel: true));

            var cts = new CancellationTokenSource();
            cts.Cancel();
            Assert.Throws<OperationCanceledException>(() => SparseLevelSetOps.Union(gA, gB, cancellationToken: cts.Token));
            Assert.Throws<OperationCanceledException>(() => SparseLevelSetOps.Dilate(gA, 0.5, cancellationToken: cts.Token));
        }

        // ---------- M9 & M10: Active-Leaf Marching Cubes Seams, Exact On-Node & Invariance ----------

        [Fact]
        public void MarchingCubes_CrossLeafSeam_WatertightAtActiveToTileBoundary()
        {
            // Kills M9 (omitting unallocated negative-side seam slices of active leaves leaves open holes).
            // Leaf (1,1,1) covers [8..15]^3 and is an unallocated constant interior -2.0 tile.
            // Only boundary voxels on the positive exterior side (x=16, y=16, z=16, etc.) are active leaves.
            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            grid.SetLeafTile(1, 1, 1, -2.0, isActive: false);

            // Set interior layer along negative sides of leaf (1,1,1) at x=7, y=7, z=7 inactive=-2.0
            // and write a single active positive ring strictly inside leaf (2,1,1), (1,2,1), (1,1,2) so
            // crossing cells (15, y, z), (x, 15, z), (x, y, 15) lie strictly inside the unallocated tile (1,1,1)!
            for (int z = 8; z <= 15; ++z) {
                for (int y = 8; y <= 15; ++y) {
                    grid.SetValueOn(16, y, z, 1.0); // crosses between (15,y,z)=-2 in tile (1,1,1) and (16,y,z)=+1 in leaf (2,1,1)
                }
            }
            for (int z = 8; z <= 15; ++z) {
                for (int x = 8; x <= 15; ++x) {
                    grid.SetValueOn(x, 16, z, 1.0); // leaf (1,2,1)
                }
            }
            for (int y = 8; y <= 15; ++y) {
                for (int x = 8; x <= 15; ++x) {
                    grid.SetValueOn(x, y, 16, 1.0); // leaf (1,1,2)
                }
            }
            // Close the box on the x=7, y=7, z=7 faces with active +1.0 voxels so the solid [8..15]^3 is bounded on all 6 faces.
            for (int z = 8; z <= 15; ++z)
                for (int y = 8; y <= 15; ++y)
                    grid.SetValueOn(7, y, z, 1.0);
            for (int z = 8; z <= 15; ++z)
                for (int x = 8; x <= 15; ++x)
                    grid.SetValueOn(x, 7, z, 1.0);
            for (int y = 8; y <= 15; ++y)
                for (int x = 8; x <= 15; ++x)
                    grid.SetValueOn(x, y, 7, 1.0);

            Assert.Null(grid.TryGetLeaf(new VdbBlockKey(1, 1, 1)));
            DMesh3 mesh = SparseMarchingCubes.ExtractMesh(grid, isoValue: 0.0, allowParallel: true);
            Assert.True(mesh.TriangleCount > 0);
            Assert.True(mesh.IsClosed(), "Mesh must be watertight across unallocated tile <-> active leaf seams.");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            Assert.True(Invariance.Volume(mesh) > 400.0);
        }

        [Fact]
        public void MarchingCubes_ExactOnNodeBox_CleanAndParallelEqualsSerial()
        {
            // Kills M10 (missing CornerClamp or non-canonical ordering / parallel mismatch).
            // Box faces lie strictly on grid planes (-1.0 and +1.0 with origin=-2.0 and voxelSize=0.25).
            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One);
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(
                box, 0.25, halfWidthVoxels: 2, origin: new Vector3d(-2.0, -2.0, -2.0));

            DMesh3 par = SparseMarchingCubes.ExtractMesh(sdf, allowParallel: true);
            DMesh3 ser = SparseMarchingCubes.ExtractMesh(sdf, allowParallel: false);
            Assert.Equal("", Invariance.Difference(par, ser));
            Assert.True(Invariance.AllFinite(par));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(par));
            // Exact-on-node faces sit at f=0 (outside under f < iso), so MC chamfers the 12 edges by ~h (vol ~7.324 at h=0.25).
            double vCoarse = Invariance.Volume(par);
            Assert.True(vCoarse > 7.2 && vCoarse < 7.45, $"expected chamfered box volume ~7.324, got {vCoarse}");
            SparseVoxelGrid<double> sdfFine = SparseMeshSdfBuilder.BuildDouble(
                box, 0.125, halfWidthVoxels: 2, origin: new Vector3d(-2.0, -2.0, -2.0));
            DMesh3 mFine = SparseMarchingCubes.ExtractMesh(sdfFine, allowParallel: true);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mFine));
            double vFine = Invariance.Volume(mFine);
            Assert.True(vFine > 7.75 && vFine < 8.0, $"expected converged box volume in (7.75, 8.0), got {vFine}");

            // Invalid MC options.
            Assert.Throws<ArgumentNullException>(() => SparseMarchingCubes.ExtractMesh((SparseVoxelGrid<double>)null!));
            Assert.Throws<ArgumentException>(() => SparseMarchingCubes.ExtractMesh(sdf, isoValue: double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseMarchingCubes.ExtractMesh(sdf, cornerClamp: -0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseMarchingCubes.ExtractMesh(sdf, cornerClamp: 0.5));
        }

        [Fact]
        public void MarchingCubes_SimilarityAll_InvarianceAndUtm()
        {
            DMesh3 baseSphere = MakeSphere(Vector3d.Zero, 1.0, edgeVertices: 8);
            double baseVoxel = 0.2;
            DMesh3 baseOut = RunPipeline(baseSphere, baseVoxel);
            double baseVol = Invariance.Volume(baseOut);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(baseOut));

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(baseSphere, sim);
                DMesh3 outMesh = RunPipeline(transformed, sim.ApplyLength(baseVoxel));
                Assert.True(Invariance.AllFinite(outMesh), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(outMesh));

                DMesh3 mappedBack = Invariance.MappedBack(outMesh, sim);
                if (sim.IsExact) {
                    // Power-of-two scaling (2^-10, 2^10) must match Identity bit-for-bit!
                    Assert.Equal("", Invariance.Difference(baseOut, mappedBack));
                } else {
                    double relVolErr = Math.Abs(Invariance.Volume(mappedBack) - baseVol) / baseVol;
                    Assert.True(relVolErr < 0.05, $"{sim.Name}: relVolErr={relVolErr}");
                }
            }
        }

        private static DMesh3 RunPipeline(DMesh3 mesh, double voxelSize)
        {
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(mesh, voxelSize, halfWidthVoxels: 2);
            return SparseMarchingCubes.ExtractMesh(sdf, allowParallel: true);
        }
    }
}
