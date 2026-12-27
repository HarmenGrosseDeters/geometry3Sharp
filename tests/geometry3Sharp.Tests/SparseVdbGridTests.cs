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

        private static double Pow2(int exp)
        {
            double r = 1.0;
            double factor = exp >= 0 ? 2.0 : 0.5;
            int n = exp >= 0 ? exp : -exp;
            for (int i = 0; i < n; ++i)
                r *= factor;
            return r;
        }

        private static SparseVoxelGrid<double> ScaleGrid(SparseVoxelGrid<double> src, double s)
        {
            var dst = new SparseVoxelGrid<double>(
                new Vector3d(src.Origin.x * s, src.Origin.y * s, src.Origin.z * s),
                src.VoxelSize * s,
                src.BackgroundValue * s,
                src.HalfWidthVoxels,
                src.MaxActiveLeaves);
            foreach (VdbBlockKey rk in src.GetSortedRootKeys()) {
                VdbRootEntry<double>? entry = src.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    dst.SetTile(rk.X, rk.Y, rk.Z, entry.TileValue * s, entry.IsTileActive);
                    continue;
                }
                VdbInternalNode<double> node = entry.Child;
                for (int slot = 0; slot < VdbCoords.InternalSize; ++slot) {
                    int ix = slot & VdbCoords.InternalMask;
                    int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int iz = slot >> (VdbCoords.InternalLog2 * 2);
                    int ox = node.OriginX + (ix << VdbCoords.LeafLog2);
                    int oy = node.OriginY + (iy << VdbCoords.LeafLog2);
                    int oz = node.OriginZ + (iz << VdbCoords.LeafLog2);
                    if (!node.HasChild(slot)) {
                        double tv = node.Values[slot] * s;
                        if (!VdbBitOps.BitEqual(tv, dst.BackgroundValue) || node.IsTileOn(slot))
                            dst.SetLeafTile(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2, tv, node.IsTileOn(slot));
                    } else {
                        VdbLeafNode<double> sLeaf = node.Children[slot]!;
                        var dLeaf = new VdbLeafNode<double>(sLeaf);
                        for (int ls = 0; ls < VdbCoords.LeafSize; ++ls)
                            dLeaf.Values[ls] = VdbBitOps.NormalizeZero(sLeaf.Values[ls] * s);
                        dst.InsertLeaf(dLeaf);
                    }
                }
            }
            return dst;
        }

        private static void AssertGridsScaledBitIdentical(SparseVoxelGrid<double> expected, SparseVoxelGrid<double> actual, double s)
        {
            Assert.Equal(expected.LeafCount, actual.LeafCount);
            Assert.Equal(expected.ActiveVoxelCount, actual.ActiveVoxelCount);
            Assert.Equal(BitConverter.DoubleToInt64Bits(expected.BackgroundValue * s), BitConverter.DoubleToInt64Bits(actual.BackgroundValue));
            List<VdbLeafNode<double>> le = expected.GetSortedLeaves();
            List<VdbLeafNode<double>> la = actual.GetSortedLeaves();
            for (int i = 0; i < le.Count; ++i) {
                Assert.Equal(le[i].LeafKey, la[i].LeafKey);
                for (int w = 0; w < VdbCoords.LeafBitWords; ++w)
                    Assert.Equal(le[i].ActiveMask[w], la[i].ActiveMask[w]);
                for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                    Assert.True(MathUtil.IsFinite(la[i].Values[slot]));
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(VdbBitOps.NormalizeZero(le[i].Values[slot] * s)),
                        BitConverter.DoubleToInt64Bits(la[i].Values[slot]));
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

            Assert.Throws<ArgumentOutOfRangeException>(() => VdbCoords.FloorShiftRight(0, -1));
            Assert.Throws<ArgumentOutOfRangeException>(() => VdbCoords.FloorShiftRight(0, 64));

            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 0.5, 10.0);
            Assert.Throws<ArgumentOutOfRangeException>(() => { grid.HalfWidthVoxels = -1; });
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

            var extraLeaf = new VdbLeafNode<double>(24, 0, 0, 5.0, false);
            extraLeaf.SetValueOnBySlot(0, 1.5);
            Assert.Throws<InvalidOperationException>(() => grid.InsertLeaf(extraLeaf));
            Assert.Equal(2, grid.LeafCount);

            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One);
            Assert.Throws<InvalidOperationException>(() =>
                SparseMeshSdfBuilder.BuildFloat(box, 0.2, halfWidthVoxels: 2, maxActiveLeaves: 2, allowParallel: false));
            Assert.Throws<InvalidOperationException>(() =>
                SparseMeshSdfBuilder.BuildDouble(box, 0.2, halfWidthVoxels: 2, maxActiveLeaves: 2, allowParallel: true));

            SparseVoxelGrid<double> sdfA = SparseMeshSdfBuilder.BuildDouble(box, 0.25, 2, new Vector3d(-2, -2, -2));
            SparseVoxelGrid<double> sdfB = SparseMeshSdfBuilder.BuildDouble(MakeBox(new Vector3d(0.5, 0, 0), Vector3d.One), 0.25, 2, new Vector3d(-2, -2, -2));
            Assert.Throws<InvalidOperationException>(() => SparseLevelSetOps.Union(sdfA, sdfB, maxActiveLeaves: 2));
            Assert.Throws<InvalidOperationException>(() => SparseLevelSetOps.Dilate(sdfA, 0.5, maxActiveLeaves: 2));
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
            // Kills M5 (omitting Phase 3 interior 8^3 or 128^3 root-block tile flood fill).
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

            // Large box [120, 264]^3 encloses an entire unallocated interior 128^3 root block at (1, 1, 1) ([128..255]^3).
            DMesh3 bigBox = MakeBox(new Vector3d(192.0, 192.0, 192.0), new Vector3d(72.0, 72.0, 72.0));
            SparseVoxelGrid<double> bigSdf = SparseMeshSdfBuilder.BuildDouble(
                bigBox, 1.0, halfWidthVoxels: 2, origin: Vector3d.Zero);
            VdbRootEntry<double>? innerRoot = bigSdf.TryGetRootEntry(new VdbBlockKey(1, 1, 1));
            Assert.NotNull(innerRoot);
            Assert.Null(innerRoot!.Child);
            Assert.Equal(-2.0, bigSdf.GetValue(192, 192, 192));
            Assert.Equal(-2.0, bigSdf.GetValue(130, 130, 130));
            Assert.Equal(2.0, bigSdf.GetValue(300, 300, 300));

            // B4: MaxTileFillRootBlocks throws explicitly instead of silently skipping root-block signing.
            DMesh3 straddleBox = MakeBox(new Vector3d(128.0, 128.0, 128.0), new Vector3d(8.0, 8.0, 8.0));
            var exactBuilder = new SparseMeshSdfBuilder {
                VoxelSize = 1.0, HalfWidthVoxels = 2, Origin = Vector3d.Zero, MaxTileFillRootBlocks = 8
            };
            SparseVoxelGrid<double> okStraddle = exactBuilder.BuildDouble(straddleBox);
            Assert.Equal(-2.0, okStraddle.GetValue(128, 128, 128));
            exactBuilder.MaxTileFillRootBlocks = 7;
            Assert.Throws<InvalidOperationException>(() => exactBuilder.BuildDouble(straddleBox));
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

            // Verify BuildFloat normalizes -0.0f after casting from double.
            long negZeroBits = BitConverter.DoubleToInt64Bits(-0.0);
            foreach (var kv in serF.EnumerateActiveLeafVoxels())
                Assert.NotEqual(negZeroBits, BitConverter.DoubleToInt64Bits(kv.Value));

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

            // Mid-run cancellation after first progress callback.
            var midCts = new CancellationTokenSource();
            int callbacks = 0;
            var cancelBuilder = new SparseMeshSdfBuilder {
                VoxelSize = 0.2,
                HalfWidthVoxels = 2,
                AllowParallel = false,
                CancellationToken = midCts.Token,
                OnProgressForTest = () => {
                    if (++callbacks == 2)
                        midCts.Cancel();
                }
            };
            Assert.Throws<OperationCanceledException>(() => cancelBuilder.BuildDouble(sphere));
            Assert.True(callbacks >= 2);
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

            // Multi-root-block CSG exercising pendingRootTiles.
            var rtA = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            var rtB = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            rtA.SetTile(0, 0, 0, -2.0, false);
            rtB.SetTile(2, 0, 0, -2.0, false);
            SparseVoxelGrid<double> rtU = SparseLevelSetOps.Union(rtA, rtB);
            SparseVoxelGrid<double> rtD = SparseLevelSetOps.Difference(rtA, rtB);
            SparseVoxelGrid<double> rtI = SparseLevelSetOps.Intersection(rtA, rtB);
            Assert.Equal(-2.0, rtU.GetValue(10, 10, 10));
            Assert.Equal(-2.0, rtU.GetValue(266, 10, 10));
            Assert.Equal(-2.0, rtD.GetValue(10, 10, 10));
            Assert.Equal(2.0, rtD.GetValue(266, 10, 10));
            Assert.Equal(0, rtI.RootEntryCount);

            // Grid compatibility & B2 checks (VoxelSize, Origin, HalfWidthVoxels, BackgroundValue, positive finite).
            SparseVoxelGrid<double> badStep = SparseMeshSdfBuilder.BuildDouble(box, 0.25, 3, origin);
            SparseVoxelGrid<double> badOrig = SparseMeshSdfBuilder.BuildDouble(box, h, 3, new Vector3d(-2.0, -2.5, -2.5));
            var badHw = new SparseVoxelGrid<double>(origin, h, gA.BackgroundValue, halfWidthVoxels: 4);
            var badBg = new SparseVoxelGrid<double>(origin, h, gA.BackgroundValue + 0.1, halfWidthVoxels: 3);
            var zeroBg = new SparseVoxelGrid<double>(origin, h, 0.0, halfWidthVoxels: 3);
            var negBg = new SparseVoxelGrid<double>(origin, h, -0.5, halfWidthVoxels: 3);
            var nanBg = new SparseVoxelGrid<double>(origin, h, double.NaN, halfWidthVoxels: 3);
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(gA, badStep));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Difference(gA, badOrig));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(gA, badHw));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Intersection(gA, badBg));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(zeroBg, zeroBg));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(negBg, negBg));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(nanBg, nanBg));
            var fZeroBg = new SparseVoxelGrid<float>(origin, h, 0.0f, halfWidthVoxels: 3);
            var fBadHw = new SparseVoxelGrid<float>(origin, h, fA.BackgroundValue, halfWidthVoxels: 4);
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Union(fZeroBg, fZeroBg));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.SmoothUnion(fA, fBadHw, 0.1));
        }

        [Fact]
        public void Csg_SmoothUnion_PreservesBackgroundAndInteriorTiles()
        {
            // Kills M7 (unconditional smooth blend shifting saturated +band/-band tiles on all three smooth CSG ops).
            var origin = new Vector3d(-3.0, -3.0, -3.0);
            double h = 0.15;
            int halfWidth = 3;
            double band = h * halfWidth;
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(1.2, 1.2, 1.2));
            DMesh3 sphere = MakeSphere(new Vector3d(1.0, 0.0, 0.0), 0.7, edgeVertices: 8);
            DMesh3 overlapSphere = MakeSphere(Vector3d.Zero, 1.0, edgeVertices: 6);

            SparseVoxelGrid<double> gA = SparseMeshSdfBuilder.BuildDouble(box, h, halfWidth, origin);
            SparseVoxelGrid<double> gB = SparseMeshSdfBuilder.BuildDouble(sphere, h, halfWidth, origin);
            SparseVoxelGrid<double> gOverlap = SparseMeshSdfBuilder.BuildDouble(overlapSphere, h, halfWidth, origin);

            double k = 0.25;
            SparseVoxelGrid<double> sUnion = SparseLevelSetOps.SmoothUnion(gA, gB, k);
            SparseVoxelGrid<double> sDiff = SparseLevelSetOps.SmoothDifference(gA, gB, k);
            SparseVoxelGrid<double> sInter = SparseLevelSetOps.SmoothIntersection(gA, gOverlap, k);

            // Far exterior and deep interior (distance >= 0.90 > band 0.45) must stay strictly ±band.
            Vector3i farOut = sUnion.WorldToIndexFloor(new Vector3d(5.0, 5.0, 5.0));
            Vector3i deepIn = sUnion.WorldToIndexFloor(new Vector3d(-0.3, 0.0, 0.0));
            Vector3i deepInBoth = sInter.WorldToIndexFloor(Vector3d.Zero);
            Vector3i deepInCutter = sDiff.WorldToIndexFloor(new Vector3d(1.0, 0.0, 0.0));

            Assert.Equal(band, sUnion.GetValue(farOut));
            Assert.Equal(-band, sUnion.GetValue(deepIn));
            Assert.Equal(band, sDiff.GetValue(farOut));
            Assert.Equal(-band, sDiff.GetValue(deepIn));
            Assert.Equal(band, sDiff.GetValue(deepInCutter));
            Assert.Equal(band, sInter.GetValue(farOut));
            Assert.Equal(-band, sInter.GetValue(deepInBoth));

            // Direct unclamped scalar assertions so outer Clamp can never mask deleting any saturation guard.
            Assert.Equal(band, SparseLevelSetOps.EvalSmoothRawForTest(band, band, band, k, SparseLevelSetOps.CsgKind.SmoothUnion));
            Assert.Equal(-band, SparseLevelSetOps.EvalSmoothRawForTest(-band, -band, band, k, SparseLevelSetOps.CsgKind.SmoothUnion));
            Assert.Equal(band, SparseLevelSetOps.EvalSmoothRawForTest(band, band, band, k, SparseLevelSetOps.CsgKind.SmoothIntersection));
            Assert.Equal(-band, SparseLevelSetOps.EvalSmoothRawForTest(-band, -band, band, k, SparseLevelSetOps.CsgKind.SmoothIntersection));
            Assert.Equal(-band, SparseLevelSetOps.EvalSmoothRawForTest(-band, band, band, k, SparseLevelSetOps.CsgKind.SmoothDifference));
            Assert.Equal(band, SparseLevelSetOps.EvalSmoothRawForTest(band, -band, band, k, SparseLevelSetOps.CsgKind.SmoothDifference));
            // Sanity check that non-saturated values within k actually blend.
            Assert.True(SparseLevelSetOps.EvalSmoothRawForTest(-band + 0.05, -band + 0.05, band, k, SparseLevelSetOps.CsgKind.SmoothUnion) < -band + 0.05);
            Assert.True(SparseLevelSetOps.EvalSmoothRawForTest(-band + 0.05, -band + 0.05, band, k, SparseLevelSetOps.CsgKind.SmoothIntersection) > -band + 0.05);

            DMesh3 mU = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Union(gA, gB));
            DMesh3 mSU = SparseMarchingCubes.ExtractMesh(sUnion);
            DMesh3 mSD = SparseMarchingCubes.ExtractMesh(sDiff);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mSU));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mSD));
            Assert.True(Invariance.Volume(mSU) > Invariance.Volume(mU));

            // N5: blendRadius must be finite and in (0, BackgroundValue].
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothUnion(gA, gB, 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothUnion(gA, gB, -0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothUnion(gA, gB, double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothUnion(gA, gB, band + 0.01));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothIntersection(gA, gB, band + 0.01));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothDifference(gA, gB, band + 0.01));
            SparseVoxelGrid<float> fA = SparseMeshSdfBuilder.BuildFloat(box, h, halfWidth, origin);
            SparseVoxelGrid<float> fB = SparseMeshSdfBuilder.BuildFloat(sphere, h, halfWidth, origin);
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothUnion(fA, fB, fA.BackgroundValue + 0.05));
        }

        [Fact]
        public void LevelSetOps_LargeDilateAndErode_BeyondHalfWidth()
        {
            // Kills M8 (shifting values without FMM band expansion/reinitialization loses zero level set).
            var origin = new Vector3d(-2.5, -2.5, -2.5);
            double h = 0.1;
            int halfWidth = 3; // band = 0.3
            double band = h * halfWidth;
            DMesh3 sphere = MakeSphere(Vector3d.Zero, 1.0, edgeVertices: 8);
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(sphere, h, halfWidth, origin);

            // Offset magnitude 0.5 = 5*h > 3*h half-width!
            SparseVoxelGrid<double> dilated = SparseLevelSetOps.Dilate(sdf, 0.5);
            SparseVoxelGrid<double> eroded = SparseLevelSetOps.Erode(sdf, 0.5);
            SparseVoxelGrid<double> opened = SparseLevelSetOps.Open(sdf, 0.2);
            SparseVoxelGrid<double> closed = SparseLevelSetOps.Close(sdf, 0.2);

            // B1: BackgroundValue and far unallocated root blocks must stay +band after Erode/Close/vanish.
            Assert.Equal(band, dilated.BackgroundValue);
            Assert.Equal(band, eroded.BackgroundValue);
            Assert.Equal(band, closed.BackgroundValue);
            Assert.Equal(band, eroded.GetValue(new Vector3i(500, 500, 500)));
            Assert.Equal(band, closed.GetValue(new Vector3i(500, 500, 500)));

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

            // Complete erosion collapses cleanly to an empty mesh with positive background.
            SparseVoxelGrid<double> vanished = SparseLevelSetOps.Erode(sdf, 1.5);
            Assert.Equal(band, vanished.BackgroundValue);
            Assert.Equal(band, vanished.GetValue(new Vector3i(500, 500, 500)));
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

            // N6: Reject non-positive background and invalid float smoothing params before widening.
            var zeroD = new SparseVoxelGrid<double>(origin, h, 0.0, halfWidth);
            var negD = new SparseVoxelGrid<double>(origin, h, -band, halfWidth);
            var zeroF = new SparseVoxelGrid<float>(origin, h, 0.0f, halfWidth);
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Offset(zeroD, 0.1));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Offset(negD, -0.1));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.SmoothGaussian(zeroD));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.SmoothMeanCurvature(zeroD));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.Offset(zeroF, 0.1));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.SmoothGaussian(zeroF));
            Assert.Throws<ArgumentException>(() => SparseLevelSetOps.SmoothMeanCurvature(zeroF));
            SparseVoxelGrid<float> fSdf = SparseMeshSdfBuilder.BuildFloat(sphere, h, halfWidth, origin);
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothMeanCurvature(fSdf, iterations: -1, dt: 0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothMeanCurvature(fSdf, iterations: 1, dt: 0.5));
            Assert.Throws<ArgumentOutOfRangeException>(() => SparseLevelSetOps.SmoothMeanCurvature(fSdf, iterations: 1, dt: double.NaN));
        }

        [Fact]
        public void LevelSetOps_ErodeAndClose_StraddlingRootBoundary_AndTileOnlyGrid()
        {
            // B1: Box [120, 136]^3 straddles all 8 128^3 root blocks around (128, 128, 128).
            DMesh3 box = MakeBox(new Vector3d(128.0, 128.0, 128.0), new Vector3d(8.0, 8.0, 8.0));
            SparseVoxelGrid<double> sdf = SparseMeshSdfBuilder.BuildDouble(box, 1.0, halfWidthVoxels: 2, origin: Vector3d.Zero);

            SparseVoxelGrid<double> eroded = SparseLevelSetOps.Erode(sdf, 2.5);
            SparseVoxelGrid<double> closed = SparseLevelSetOps.Close(sdf, 1.5);
            Assert.Equal(2.0, eroded.BackgroundValue);
            Assert.Equal(2.0, closed.BackgroundValue);
            Assert.Equal(2.0, eroded.GetValue(500, 500, 500));
            Assert.Equal(2.0, eroded.GetValue(-500, -500, -500));
            Assert.Equal(2.0, closed.GetValue(500, 500, 500));

            DMesh3 mEro = SparseMarchingCubes.ExtractMesh(eroded);
            DMesh3 mClose = SparseMarchingCubes.ExtractMesh(closed);
            Assert.True(mEro.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mEro));
            Assert.True(mClose.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mClose));
            double vEro = Invariance.Volume(mEro);
            Assert.True(vEro > 900.0 && vEro < 1600.0, $"eroded straddling box vol={vEro}");

            // N3: Tile-only cube built via SetLeafTile dilates and erodes cleanly.
            var tileGrid = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            tileGrid.SetLeafTile(0, 0, 0, -2.0, isActive: false);
            SparseVoxelGrid<double> dilTile = SparseLevelSetOps.Dilate(tileGrid, 2.5);
            SparseVoxelGrid<double> eroTile = SparseLevelSetOps.Erode(tileGrid, 1.5);
            Assert.Equal(2.0, eroTile.BackgroundValue);
            DMesh3 mDilTile = SparseMarchingCubes.ExtractMesh(dilTile);
            DMesh3 mEroTile = SparseMarchingCubes.ExtractMesh(eroTile);
            Assert.True(mDilTile.TriangleCount > 0 && mDilTile.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mDilTile));
            Assert.True(Invariance.Volume(mDilTile) > 512.0);
            Assert.True(mEroTile.TriangleCount > 0 && mEroTile.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mEroTile));
            double vEroTile = Invariance.Volume(mEroTile);
            Assert.True(vEroTile > 50.0 && vEroTile < 512.0, $"eroTile vol={vEroTile}");
        }

        [Fact]
        public void LevelSetOps_ExtremeScales_AndSimilarityAll()
        {
            // B3: Exact power-of-two scaling at 2^-515 and 2^+515 must stay finite and bit-identical.
            var origin = new Vector3d(-2.0, -2.0, -2.0);
            DMesh3 sphere = MakeSphere(Vector3d.Zero, 1.0, edgeVertices: 6);
            SparseVoxelGrid<double> baseSdf = SparseMeshSdfBuilder.BuildDouble(sphere, 0.25, 2, origin);
            SparseVoxelGrid<double> baseMc = SparseLevelSetOps.SmoothMeanCurvature(baseSdf, 2, 0.1, allowParallel: false);
            SparseVoxelGrid<double> baseG = SparseLevelSetOps.SmoothGaussian(baseSdf, 2, 0.4, allowParallel: false);
            SparseVoxelGrid<double> baseDil = SparseLevelSetOps.Dilate(baseSdf, 0.75, allowParallel: false);

            foreach (int exp in new[] { -515, 515 }) {
                double s = Pow2(exp);
                SparseVoxelGrid<double> scaled = ScaleGrid(baseSdf, s);
                AssertGridsScaledBitIdentical(baseMc, SparseLevelSetOps.SmoothMeanCurvature(scaled, 2, 0.1, allowParallel: false), s);
                AssertGridsScaledBitIdentical(baseG, SparseLevelSetOps.SmoothGaussian(scaled, 2, 0.4, allowParallel: false), s);
                AssertGridsScaledBitIdentical(baseDil, SparseLevelSetOps.Dilate(scaled, 0.75 * s, allowParallel: false), s);
            }

            // N8: Similarity.All() for SparseLevelSetOps (Union, Dilate, SmoothMeanCurvature).
            DMesh3 box = MakeBox(Vector3d.Zero, new Vector3d(0.7, 0.7, 0.7));
            DMesh3 shiftedSphere = MakeSphere(new Vector3d(0.5, 0.0, 0.0), 0.6, edgeVertices: 6);
            double baseVoxel = 0.25;
            Vector3d baseOrigin = new Vector3d(-2.0, -2.0, -2.0);

            SparseVoxelGrid<double> bA = SparseMeshSdfBuilder.BuildDouble(box, baseVoxel, 2, baseOrigin);
            SparseVoxelGrid<double> bB = SparseMeshSdfBuilder.BuildDouble(shiftedSphere, baseVoxel, 2, baseOrigin);
            DMesh3 baseU = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Union(bA, bB));
            DMesh3 baseD = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Dilate(bA, 0.4));
            DMesh3 baseC = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.SmoothMeanCurvature(bA, 2, 0.1));
            double vU = Invariance.Volume(baseU), vD = Invariance.Volume(baseD), vC = Invariance.Volume(baseC);

            foreach (Similarity sim in Similarity.All()) {
                double h = sim.ApplyLength(baseVoxel);
                Vector3d orig = sim.Apply(baseOrigin);
                SparseVoxelGrid<double> sA = SparseMeshSdfBuilder.BuildDouble(Invariance.Transformed(box, sim), h, 2, orig);
                SparseVoxelGrid<double> sB = SparseMeshSdfBuilder.BuildDouble(Invariance.Transformed(shiftedSphere, sim), h, 2, orig);
                DMesh3 mU = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Union(sA, sB));
                DMesh3 mD = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.Dilate(sA, sim.ApplyLength(0.4)));
                DMesh3 mC = SparseMarchingCubes.ExtractMesh(SparseLevelSetOps.SmoothMeanCurvature(sA, 2, 0.1));

                foreach (var (tag, m, baseVol, baseMesh) in new[] { ("U", mU, vU, baseU), ("D", mD, vD, baseD), ("C", mC, vC, baseC) }) {
                    Assert.True(Invariance.AllFinite(m), $"{sim.Name}:{tag}");
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                    DMesh3 back = Invariance.MappedBack(m, sim);
                    if (sim.IsExact) {
                        Assert.Equal("", Invariance.Difference(baseMesh, back));
                    } else {
                        double relErr = Math.Abs(Invariance.Volume(back) - baseVol) / baseVol;
                        Assert.True(relErr < 0.08, $"{sim.Name}:{tag} relErr={relErr}");
                    }
                }
            }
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

            // N8: Mid-run cancellation across CSG, Offset, SmoothGaussian, SmoothMeanCurvature, and SparseMarchingCubes.
            void AssertMidCancel(Action<CancellationToken> run)
            {
                var midCts = new CancellationTokenSource();
                int hits = 0;
                SparseLevelSetOps.OnProgressForTest = () => {
                    if (++hits == 2)
                        midCts.Cancel();
                };
                try {
                    Assert.Throws<OperationCanceledException>(() => run(midCts.Token));
                    Assert.True(hits >= 2);
                } finally {
                    SparseLevelSetOps.OnProgressForTest = null;
                }
            }
            AssertMidCancel(tok => SparseLevelSetOps.Union(gA, gB, allowParallel: false, cancellationToken: tok));
            AssertMidCancel(tok => SparseLevelSetOps.Offset(gA, 0.45, allowParallel: false, cancellationToken: tok));
            AssertMidCancel(tok => SparseLevelSetOps.SmoothGaussian(gA, 2, 0.4, allowParallel: false, cancellationToken: tok));
            AssertMidCancel(tok => SparseLevelSetOps.SmoothMeanCurvature(gA, 2, 0.1, allowParallel: false, cancellationToken: tok));

            var mcCts = new CancellationTokenSource();
            int mcBlocks = 0;
            var mc = new SparseMarchingCubes {
                AllowParallel = false,
                CancellationToken = mcCts.Token,
                OnBlockForTest = () => {
                    if (++mcBlocks == 1)
                        mcCts.Cancel();
                }
            };
            Assert.Throws<OperationCanceledException>(() => mc.Extract(gA));
            Assert.True(mcBlocks >= 1);
        }

        // ---------- M9 & M10: Active-Leaf Marching Cubes Seams, Exact On-Node & Invariance ----------

        [Fact]
        public void MarchingCubes_CrossLeafSeam_WatertightAtActiveToTileBoundary()
        {
            // Kills M9 (omitting unallocated negative-side face/edge/corner seam bits 0..6 of active leaves).
            // Single active voxel at (16, 16, 16) in leaf (2, 2, 2) against negative background -2.0:
            // closing its 8-triangle octahedron requires ALL 7 seam bits (3 faces, 3 edges, 1 corner).
            var singleVoxel = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, -2.0, halfWidthVoxels: 2);
            singleVoxel.SetValueOn(16, 16, 16, 1.0);
            Assert.Equal(1, singleVoxel.LeafCount);
            DMesh3 oct = SparseMarchingCubes.ExtractMesh(singleVoxel, isoValue: 0.0, allowParallel: true);
            Assert.Equal(8, oct.TriangleCount);
            Assert.True(oct.IsClosed(), "Single corner voxel must close across all 3 face, 3 edge, and 1 corner seams.");
            Assert.True(Invariance.Volume(oct) < 0.0);
            oct.ReverseOrientation();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(oct));

            // Leaf (1,1,1) covers [8..15]^3 and is an unallocated constant interior -2.0 tile.
            // Crossing cells (15, y, z), (x, 15, z), (x, y, 15) lie strictly inside the unallocated tile (1,1,1).
            var grid = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            grid.SetLeafTile(1, 1, 1, -2.0, isActive: false);
            for (int z = 8; z <= 15; ++z) {
                for (int y = 8; y <= 15; ++y) {
                    grid.SetValueOn(16, y, z, 1.0);
                    grid.SetValueOn(7, y, z, 1.0);
                }
            }
            for (int z = 8; z <= 15; ++z) {
                for (int x = 8; x <= 15; ++x) {
                    grid.SetValueOn(x, 16, z, 1.0);
                    grid.SetValueOn(x, 7, z, 1.0);
                }
            }
            for (int y = 8; y <= 15; ++y) {
                for (int x = 8; x <= 15; ++x) {
                    grid.SetValueOn(x, y, 16, 1.0);
                    grid.SetValueOn(x, y, 7, 1.0);
                }
            }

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
        public void MarchingCubes_CanonicalOrderAndEdgeSymmetry()
        {
            // Kills M10 (non-canonical leaf/dictionary traversal order or asymmetric edge interpolation).
            var coords = new[] {
                new Vector3i(0, 0, 0), new Vector3i(16, 0, 0), new Vector3i(0, 16, 0), new Vector3i(0, 0, 16),
                new Vector3i(-16, 0, 0), new Vector3i(0, -16, 0), new Vector3i(0, 0, -16), new Vector3i(16, 16, 16)
            };
            var gFwd = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            var gRev = new SparseVoxelGrid<double>(Vector3d.Zero, 1.0, 2.0, halfWidthVoxels: 2);
            for (int i = 0; i < coords.Length; ++i) {
                var lf = new VdbLeafNode<double>(coords[i].x, coords[i].y, coords[i].z, 2.0, false);
                lf.SetValueOnBySlot(VdbCoords.LeafSlotFromLocal(3, 3, 3), -0.5 - 0.1 * i);
                gFwd.InsertLeaf(lf);
            }
            for (int i = coords.Length - 1; i >= 0; --i) {
                var lr = new VdbLeafNode<double>(coords[i].x, coords[i].y, coords[i].z, 2.0, false);
                lr.SetValueOnBySlot(VdbCoords.LeafSlotFromLocal(3, 3, 3), -0.5 - 0.1 * i);
                gRev.InsertLeaf(lr);
            }
            DMesh3 mFwd = SparseMarchingCubes.ExtractMesh(gFwd, allowParallel: false);
            DMesh3 mRev = SparseMarchingCubes.ExtractMesh(gRev, allowParallel: false);
            Assert.True(mFwd.TriangleCount > 0);
            Assert.Equal("", Invariance.Difference(mFwd, mRev));

            // Direct edge interpolation symmetry (fa, fb) vs (fb, fa), including huge gap overflow (-1e308 to +1e308).
            var pA = new Vector3d(1.0, 2.0, 3.0);
            var pB = new Vector3d(2.0, 2.0, 3.0);
            Vector3d e1 = SparseMarchingCubes.InterpolateEdgeForTest(pA, -0.3, pB, 1.7, 0, 0.0, 2e-3);
            Vector3d e2 = SparseMarchingCubes.InterpolateEdgeForTest(pB, 1.7, pA, -0.3, 0, 0.0, 2e-3);
            Assert.Equal(BitConverter.DoubleToInt64Bits(e1.x), BitConverter.DoubleToInt64Bits(e2.x));
            Assert.True(e1.x > 1.0 && e1.x < 2.0);

            Vector3d o1 = SparseMarchingCubes.InterpolateEdgeForTest(pA, -1e308, pB, 1e308, 0, 0.0, 2e-3);
            Vector3d o2 = SparseMarchingCubes.InterpolateEdgeForTest(pB, 1e308, pA, -1e308, 0, 0.0, 2e-3);
            Assert.True(o1.IsFinite && o1.x > 1.0 && o1.x < 2.0);
            Assert.Equal(BitConverter.DoubleToInt64Bits(o1.x), BitConverter.DoubleToInt64Bits(o2.x));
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
