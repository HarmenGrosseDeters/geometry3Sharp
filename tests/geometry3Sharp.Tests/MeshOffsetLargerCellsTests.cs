using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.LargerCells (#3201): cells up to four times as large where the offset surface is nearly flat, with the certificate, the check and the repair of the grid of one size.
    /// </summary>
    [Collection("LargeCellContour switches")]
    public class MeshOffsetLargerCellsTests
    {
        const double Ad = 0.1, H = 0.025;

        // a block with a plate that is 2 |d| + cells cells thick, turned so that nothing lies along the grid: inwards a sheet of that many cells is left of the plate
        static DMesh3 BlockWithPlate(double cells, double size = 1)
        {
            DMesh3 a = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.35 * size * Vector3d.One, 0.35 * size * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(new Vector3d(0.8 * size, 0.36 * size, 0.35 * size), new Vector3d(0.35 * size, 0.25 * size, Ad + 0.5 * cells * H)) }.Generate().MakeDMesh();
            var u = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            MeshTransforms.Rotate(u.Result, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            return u.Result;
        }

        static MeshOffset Run(DMesh3 m, double d, bool larger, Action<MeshOffset> set = null)
        {
            var o = new MeshOffset(m, d) { FallbackToFinerCell = false, RelativeCellSize = 0.25, LargerCells = larger, LargerDespiteThinParts = true };
            set?.Invoke(o);
            Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
            return o;
        }

        static void AssertGood(MeshOffset o)
        {
            Assert.True(o.UsedLargerCells, o.LargerReason);
            Assert.True(o.BandCertified && o.SurfaceComplete && o.SelfIntersectionFree, $"{o.UncertifiedTriangles} uncertified, deviation {o.BandDeviation / o.UsedCellSize} cells, {o.MissingPoints} missing, bound {o.MissingBound / o.UsedCellSize}, crossing free {o.SelfIntersectionFree} {o.RefineRejectReason}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void OffByDefault()
        {
            var o = new MeshOffset(BlockWithPlate(3), Ad);
            Assert.False(o.LargerCells);
            Assert.True(o.Compute());
            Assert.False(o.UsedLargerCells);
        }

        [Theory]
        [InlineData(Ad)] [InlineData(-Ad)]
        public void FlatParts_GetFewerTriangles_AndTheSameCertificate(double d)
        {
            DMesh3 m = BlockWithPlate(4, 2);
            MeshOffset one = Run(m, d, false), larger = Run(m, d, true);
            AssertGood(larger);
            Assert.True(one.BandCertified);
            Assert.True(1.5 * larger.Result.TriangleCount < one.Result.TriangleCount, $"{larger.Result.TriangleCount} of {one.Result.TriangleCount}");
            Assert.True(larger.BandDeviation <= larger.BandTolerance || larger.BandDeviation <= 0.5 * H * (1 + 1e-9));
            double volume = MeshMeasurements.VolumeArea(one.Result, one.Result.TriangleIndices(), one.Result.GetVertex).x;
            Assert.Equal(volume, MeshMeasurements.VolumeArea(larger.Result, larger.Result.TriangleIndices(), larger.Result.GetVertex).x, 2);
        }

        // a sheet thinner than a cell: found missing, and brought back as on the grid of one size. Only the part around it is contoured again
        [Theory]
        [InlineData(0.4)] [InlineData(0.2)]
        public void AMissingSheet_IsRepaired(double cells)
        {
            DMesh3 m = BlockWithPlate(cells);
            Assert.False(Run(m, -Ad, true, o => o.RefineMissingSurface = false).SurfaceComplete);
            MeshOffset one = Run(m, -Ad, false, o => o.GradedRounds = false), larger = Run(m, -Ad, true);
            Assert.True(one.SurfaceComplete);
            AssertGood(larger);
            Assert.True(larger.MissingRefineFactor > 1);
            Assert.Equal(1, larger.LargerJoined);
            Assert.Equal(0, larger.LargerWholeAgain);
            Assert.True(larger.Result.TriangleCount < one.Result.TriangleCount);

            // the same with everything contoured again
            MeshOffset whole = Run(m, -Ad, true, o => o.LargerWholeForTests = true);
            AssertGood(whole);
            Assert.Equal(1, whole.LargerWholeAgain);
            Assert.Equal(whole.MissingRefineFactor, larger.MissingRefineFactor);
            Assert.Equal(whole.BandDeviation, larger.BandDeviation);
        }

        // the certificate of a mesh that was put together is that of the mesh as a whole, measured from the beginning
        [Fact]
        public void TheReusedDeviations_AreThoseOfTheWholeMesh()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset o = Run(m, -Ad, true);
            Assert.Equal(1, o.LargerJoined);
            int uncertified;
            double again = MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), o.Result, -Ad, o.BandDeviation * (1 + 1e-9), 12, true, out uncertified, null, 0, () => false);
            Assert.Equal(0, uncertified);
            Assert.True(again <= o.BandDeviation * (1 + 1e-9), $"{again} above {o.BandDeviation}");
        }

        [Theory]
        [InlineData(4, Ad)] [InlineData(0.4, -Ad)]
        public void EveryRun_GivesTheSame(double cells, double d)
        {
            DMesh3 m = BlockWithPlate(cells);
            MeshOffset o = Run(m, d, true), serial = Run(m, d, true, x => x.UseParallel = false);
            AssertGood(o);
            var first = new DMesh3(o.Result);
            Assert.Equal("", Invariance.Difference(first, serial.Result));
            Assert.Equal(o.BandDeviation, serial.BandDeviation);
            Assert.Equal(o.MissingBound, serial.MissingBound);
            Assert.True(o.Compute());      // (once more with the same instance)
            Assert.Equal("", Invariance.Difference(first, o.Result));
            Assert.True(o.UsedLargerCells);
            o.LargerCells = false;
            Assert.True(o.Compute());
            Assert.False(o.UsedLargerCells);
            Assert.Equal("", Invariance.Difference(Run(m, d, false).Result, o.Result));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void EveryFrame_IsCertifiedAsWithOneSize_AndPowersOfTwoGiveTheSameBits(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            foreach (var (cells, d) in new[] { (4.0, Ad), (0.4, -Ad) }) {
                DMesh3 m = BlockWithPlate(cells);
                MeshOffset o = Run(Invariance.Transformed(m, sim), sim.ApplyLength(d), true);
                MeshOffset one = Run(Invariance.Transformed(m, sim), sim.ApplyLength(d), false);
                // (far from the origin the repair may not fit to the grid with larger cells, or the way back costs the certificate, with cells of one size too)
                if (o.UsedLargerCells && one.BandCertified) AssertGood(o);
                else {
                    Assert.True(sim.Translation != Vector3d.Zero, o.LargerReason);
                    Assert.True(o.SurfaceComplete && o.SelfIntersectionFree && o.UncertifiedTriangles == 0 && o.BandDeviation <= 0.501 * o.UsedCellSize, $"{o.BandDeviation / o.UsedCellSize} cells");
                }
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(Run(m, d, true).Result, Invariance.MappedBack(o.Result, sim)));
            }
        }

        // where the offset leaves parts thinner than two cells the repair takes what the larger cells save: the grid of one size from the start, with the same result as without the option
        [Theory]
        [InlineData(0.4, true)] [InlineData(1.8, true)] [InlineData(2.2, false)] [InlineData(4, false)]
        public void ThinPartsAhead_GiveTheGridOfOneSize(double cells, bool thin)
        {
            DMesh3 m = BlockWithPlate(cells);
            var tree = new DMeshAABBTree3(m, true);
            Assert.Equal(thin, MeshOffset.LeavesThinParts(m, tree, -Ad, H, true));
            Assert.Equal(thin, MeshOffset.LeavesThinParts(m, tree, -Ad, H, false));
            Assert.False(MeshOffset.LeavesThinParts(m, tree, Ad, H, true));      // (outwards there is no gap)
            foreach (int e in new[] { -10, 10 }) {
                DMesh3 other = Invariance.Transformed(m, new Similarity("2^" + e, Math.Pow(2, e), Matrix3d.Identity, Vector3d.Zero));
                Assert.Equal(thin, MeshOffset.LeavesThinParts(other, new DMeshAABBTree3(other, true), -Ad * Math.Pow(2, e), H * Math.Pow(2, e), true));
            }
            MeshOffset o = Run(m, -Ad, true, x => x.LargerDespiteThinParts = false);
            Assert.Equal(thin == false, o.UsedLargerCells);
            Assert.True(o.BandCertified);
            if (thin) {
                Assert.Equal("thin parts", o.LargerReason);
                Assert.Equal("", Invariance.Difference(Run(m, -Ad, false).Result, o.Result));
            }
            // (also without the repair: an incomplete result would be made again on the grid of one size)
            Assert.Equal(thin == false, Run(m, -Ad, true, x => { x.LargerDespiteThinParts = false; x.RefineMissingSurface = false; }).UsedLargerCells);
        }

        // an offset inwards that leaves nothing of the solid: the grid of one size at once, and not after the larger cells have found nothing either
        [Theory]
        [InlineData(-0.5, false)] [InlineData(-4, false)] [InlineData(-0.5, true)]
        public void WhereNothingIsLeft_TheGridOfOneSizeIsTakenAtOnce(double cells, bool withBlock)
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, new Vector3d(1.5, 1.2, 2 * Ad + cells * H));
            if (withBlock) MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(2, 0, 0), new Vector3d(2.5, 0.5, 0.5)));      // (of this part something is left)
            Assert.Equal(!withBlock, MeshOffset.LeavesThinParts(m, new DMeshAABBTree3(m, true), -Ad, H, true));
            Assert.False(MeshOffset.LeavesThinParts(m, new DMeshAABBTree3(m, true), Ad, H, true));
            var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, RelativeCellSize = 0.25, LargerCells = true };
            Assert.Equal(withBlock, o.Compute());
            Assert.Equal(withBlock ? MeshOffset.Status.Success : MeshOffset.Status.Empty, o.ResultStatus);
            Assert.Equal(withBlock, o.UsedLargerCells);
            if (!withBlock) Assert.Equal("thin parts", o.LargerReason);
        }

        // two walls with a gap: outwards the gap leaves the thin part, and a wall that is thinner than twice the distance leaves nothing
        [Theory]
        [InlineData(0.5, true)] [InlineData(3, false)] [InlineData(-0.5, false)]
        public void AGap_CountsOutwardsOnly(double cells, bool thin)
        {
            double gap = 2 * Ad + cells * H;
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One);
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(1 + gap, 0, 0), new Vector3d(2 + gap, 1, 1)));
            var tree = new DMeshAABBTree3(m, true);
            Assert.Equal(thin, MeshOffset.LeavesThinParts(m, tree, Ad, H, true));
            Assert.False(MeshOffset.LeavesThinParts(m, tree, -Ad, H, true));
        }

        // faces that meet at 60 degrees come within every distance of each other, but what they leave there is short and thick: that is no wall
        [Fact]
        public void AWideWedge_IsNoThinPart()
        {
            var m = new DMesh3();
            foreach (double z in new[] { 0.0, 1 })
                foreach (Vector2d p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0.5, Math.Sqrt(0.75)) })
                    m.AppendVertex(new Vector3d(p.x, p.y, z));
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(3, 4, 5), new Index3i(0, 1, 4), new Index3i(0, 4, 3), new Index3i(1, 2, 5), new Index3i(1, 5, 4), new Index3i(2, 0, 3), new Index3i(2, 3, 5) })
                m.AppendTriangle(t);
            Assert.True(Invariance.Volume(m) > 0);
            Assert.False(MeshOffset.LeavesThinParts(m, new DMeshAABBTree3(m, true), -Ad, H, true));
        }

        // a wall that only one or two of the 20,000 points meet is too small to matter for the time
        [Theory]
        [InlineData(0.017, false)] [InlineData(0.05, true)]
        public void ATinyWall_DoesNotDecide(double size, bool thin)
        {
            DMesh3 m = DegenerateFamilies.Box(Vector3d.Zero, Vector3d.One);
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(3, 0, 0), new Vector3d(3 + 2 * Ad + H, size, size)));
            Assert.Equal(thin, MeshOffset.LeavesThinParts(m, new DMeshAABBTree3(m, true), -Ad, H, true));
        }

        // the repair on larger cells ends at its limit: the grid of one size runs as well, and what it completes is not lost
        [Fact]
        public void AnIncompleteResult_IsMadeAgainOnTheGridOfOneSize()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset one = Run(m, -Ad, false, x => x.MaxMissingRefineCells = 1), larger = Run(m, -Ad, true, x => x.MaxMissingRefineCells = 1);
            Assert.False(one.SurfaceComplete);
            Assert.False(larger.UsedLargerCells);
            Assert.Equal("incomplete", larger.LargerReason);
            Assert.Equal("", Invariance.Difference(one.Result, larger.Result));
            Assert.Equal((one.MissingPoints, one.MissingBound, one.MissingThinPoints), (larger.MissingPoints, larger.MissingBound, larger.MissingThinPoints));
        }

        // where nearly every cell has to be small the larger ones save nothing: the grid of one size, with the same result as without the option
        [Fact]
        public void TooFewLargerCells_GiveTheGridOfOneSize()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 0.3, EdgeVertices = 12 }.Generate().MakeDMesh();
            MeshOffset o = Run(m, Ad, true, x => x.MaxLargerShare = 0.1);
            Assert.False(o.UsedLargerCells);
            Assert.Equal("too few larger cells", o.LargerReason);
            Assert.Equal("", Invariance.Difference(Run(m, Ad, false).Result, o.Result));
        }

        // the points on the edges of the grid leave nearly no thin triangles
        // a triangle of large cells without a certificate, far from the missing sheet, or with nothing missing at all: the cells there become small as well, and the grid of one size is not needed
        [Theory]
        [InlineData(false, 0.4)] [InlineData(true, 0.4)] [InlineData(false, 4)] [InlineData(true, 4)]
        public void ATriangleWithoutACertificate_IsMadeAgainWithSmallCells(bool whole, double cells)
        {
            DMesh3 m = BlockWithPlate(cells);
            int moved = -1;
            MeshOffset o = Run(m, -Ad, true, x => {
                x.LargerWholeForTests = whole;
                x.LargerFirstForTests = first => {
                    // (a vertex on the side of the block away from the plate, along its normal by one cell)
                    var normals = new MeshNormals(first.Mesh);
                    normals.Compute();
                    Vector3d away = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25) * new Vector3d(-1, -0.1, -0.2);
                    moved = first.Mesh.VertexIndices().OrderByDescending(v => first.Mesh.GetVertex(v).Dot(away)).First();
                    first.Mesh.SetVertex(moved, first.Mesh.GetVertex(moved) + H * (Vector3d)normals[moved]);
                };
            });
            Assert.True(moved >= 0);
            AssertGood(o);
            // (at once, not by a later round of the repair, which may be rejected)
            Assert.Equal(0, o.LargerMadeSmall);
            Assert.Equal(1, o.LargerJoined + o.LargerWholeAgain);
        }

        // triangles that get no certificate on the grid of one size either (a tolerance too tight for the edges): the result with larger cells is as good, so it is kept, and not both are made.
        // It never has more of them, and none where the grid of one size has none
        [Theory]
        [InlineData(2)] [InlineData(4)] [InlineData(8)] [InlineData(9)] [InlineData(11)] [InlineData(22)]
        public void WhereTheOrdinaryGridHasNoCertificateEither_TheLargerCellsAreKept(int seed)
        {
            var random = new Random(seed);
            Func<double, double, double> between = (a, b) => a + (b - a) * random.NextDouble();
            // a block with a pyramid on it, or a pit of that shape in it
            int n = 3 + random.Next(9);
            double radius = between(0.05, 0.35), height = (seed % 2 == 0 ? 1 : -1) * between(0.05, 0.3), cx = between(-0.3, 0.3), cy = between(-0.3, 0.3), foot = 0.5 - 0.05 * Math.Sign(height);
            var pyramid = new DMesh3();
            for (int i = 0; i < n; ++i) pyramid.AppendVertex(new Vector3d(cx + radius * Math.Cos(2 * Math.PI * i / n), cy + radius * Math.Sin(2 * Math.PI * i / n), foot));
            int tip = pyramid.AppendVertex(new Vector3d(cx + between(-0.2, 0.2), cy, 0.5 + height)), middle = pyramid.AppendVertex(new Vector3d(cx, cy, foot));
            for (int i = 0; i < n; ++i) { pyramid.AppendTriangle(i, (i + 1) % n, tip); pyramid.AppendTriangle((i + 1) % n, i, middle); }
            if (height < 0) pyramid.ReverseOrientation();
            var block = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, new Vector3d(0.8, 0.7, 0.5)) }.Generate().MakeDMesh();
            var both = new ExactMeshBoolean(block, pyramid, height > 0 ? ExactMeshBoolean.Operations.Union : ExactMeshBoolean.Operations.Difference);
            Assert.True(both.Compute());
            DMesh3 m = both.Result;
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, between(0, 90)));
            Action<MeshOffset> tight = x => { x.BandTolerance = 0.35 * H; x.GradedRounds = false; };      // (the steps certify the grid of one size)
            MeshOffset one = Run(m, -Ad, false, tight), larger = Run(m, -Ad, true, tight);
            Assert.True(one.UncertifiedTriangles > 0);
            Assert.True(larger.UsedLargerCells, larger.LargerReason);
            Assert.InRange(larger.UncertifiedTriangles, 0, one.UncertifiedTriangles);
            Assert.InRange(larger.BandDeviation, 0, one.BandDeviation * (1 + 1e-12));
            Assert.True(larger.SurfaceComplete && larger.SelfIntersectionFree);
            Assert.True(1.2 * larger.Result.TriangleCount < one.Result.TriangleCount, $"{larger.Result.TriangleCount} of {one.Result.TriangleCount}");
            if (larger.UncertifiedTriangles == 0) return;
            // more levels of the proof are asked for: only the grid of one size has them
            Assert.Equal("uncertified", Run(m, -Ad, true, x => { tight(x); x.ExtraCertifyDepth = 1; }).LargerReason);
        }

        // the statement behind it: such a triangle has no larger cell near it
        [Fact]
        public void ATriangleNearALargerCell_MayGetACertificateOnTheOrdinaryGrid()
        {
            int near = 0;
            var held = new List<List<KeyValuePair<long, LargeCellContour.OctreeLeaf>>>();
            Run(BlockWithPlate(4), Ad, true, x => x.LargerFirstForTests = first => {
                var maker = new LargeCellContour();
                int bad = first.Uncertified;
                Assert.Equal(0, bad);
                Assert.False(MeshOffset.BadAsInTheOrdinaryGrid(maker, first, first.Grid.Origin, H));
                foreach (int t in first.Mesh.TriangleIndices().Where(t => t % 11 == 0)) {
                    first.Bad.Clear(); first.Bad.Add(t); first.Uncertified = 1;
                    double least = double.MaxValue;
                    Vector3d p = first.Mesh.GetTriCentroid(t);
                    for (int k = 1; k <= 2; ++k)
                        foreach (LargeCellContour.OctreeLeaf leaf in first.Grid.ByLevel[k].Values)
                            if (leaf.Kind != LargeCellContour.LeafKind.Empty) least = Math.Min(least, first.Grid.CellBox(k, leaf.I, leaf.J, leaf.L).Distance(p));
                    bool same = MeshOffset.BadAsInTheOrdinaryGrid(maker, first, first.Grid.Origin, H);
                    if (least <= 5 * H) { ++near; Assert.False(same); }
                    if (least > 9 * Math.Sqrt(3) * H) Assert.True(same);
                    first.Uncertified = 2;       // (one of them is not known)
                    Assert.False(MeshOffset.BadAsInTheOrdinaryGrid(maker, first, first.Grid.Origin, H));
                }
                // without any larger cell all of it is as on the ordinary grid, if the triangles are known
                foreach (int k in new[] { 1, 2 }) {
                    var level = first.Grid.ByLevel[k].ToList();
                    held.Add(level);
                    first.Grid.ByLevel[k].Clear();
                }
                first.Uncertified = 1;
                Assert.True(MeshOffset.BadAsInTheOrdinaryGrid(maker, first, first.Grid.Origin, H));
                first.Uncertified = 2;
                Assert.False(MeshOffset.BadAsInTheOrdinaryGrid(maker, first, first.Grid.Origin, H));
                foreach (int k in new[] { 1, 2 }) foreach (var leaf in held[k - 1]) first.Grid.ByLevel[k].Add(leaf.Key, leaf.Value);
                first.Bad.Clear(); first.Uncertified = 0;
            });
            Assert.True(near > 100, near + " near");
        }

        // a polygon between large cells that does not fit into the mesh: contoured once more with small cells there, and not given up
        [Theory]
        [InlineData(Ad)] [InlineData(-Ad)]
        public void APolygonThatDoesNotFit_IsMadeAgainWithSmallCells(double d)
        {
            DMesh3 m = BlockWithPlate(4);
            Vector3i at = new Vector3i(-1, -1, -1);
            MeshOffset without = Run(m, d, true), o = Run(m, d, true, x => {
                x.LargerMakerForTests = maker => maker.NoFitForTests = (i, j, l, level) => {
                    if (level == 0) return false;
                    if (at.x < 0) at = new Vector3i(i, j, l);
                    return at == new Vector3i(i, j, l);
                };
            });
            Assert.True(at.x >= 0);
            Assert.Equal(1, o.LargerMaker.ContouredAgain);
            Assert.Equal(0, without.LargerMaker.ContouredAgain);
            AssertGood(o);
            Assert.InRange(o.Result.TriangleCount, without.Result.TriangleCount + 1, 1.5 * without.Result.TriangleCount);

            // (one that never fits: the grid of one size)
            MeshOffset never = Run(m, d, true, x => x.LargerMakerForTests = maker => maker.NoFitForTests = (i, j, l, level) => i == at.x && j == at.y && l == at.z);
            Assert.False(never.UsedLargerCells);
            Assert.Equal("contour", never.LargerReason);
            Assert.Equal("", Invariance.Difference(Run(m, d, false).Result, never.Result));
        }

        [Fact]
        public void ThinTriangles_AreRare()
        {
            int thin = 0, all = 0, found = 0;
            foreach (int k in Enumerable.Range(0, 6)) {
                DMesh3 m = BlockWithPlate(3);
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(3, 1, 2).Normalized, 11 * k));
                MeshOffset o = Run(m, Ad, true);
                AssertGood(o);
                found += o.LargerMaker.ThinFound;
                foreach (int t in o.Result.TriangleIndices()) {
                    Index3i v = o.Result.GetTriangle(t);
                    ++all;
                    for (int j = 0; j < 3; ++j) {
                        Vector3d p = o.Result.GetVertex(v[j]);
                        if ((o.Result.GetVertex(v[(j + 1) % 3]) - p).Normalized.AngleD((o.Result.GetVertex(v[(j + 2) % 3]) - p).Normalized) < 1) { ++thin; break; }
                    }
                }
            }
            Assert.True(found > 5, found + " before");
            Assert.True(thin <= 0.0002 * all + 1, $"{thin} of {all}");
        }

        [Fact]
        public void Cancelled_AtAnyPlace_SaysSo()
        {
            DMesh3 m = BlockWithPlate(0.4);
            int asked = 0;
            Run(m, -Ad, true, o => { o.UseParallel = false; o.CancelF = () => { ++asked; return false; }; });
            for (int k = 1; k <= 6; ++k) {
                int left = (int)(asked * (long)k / 7);
                var o = new MeshOffset(m, -Ad) { FallbackToFinerCell = false, RelativeCellSize = 0.25, LargerCells = true, LargerDespiteThinParts = true, UseParallel = false };
                o.CancelF = () => --left < 0;
                o.Compute();
                Assert.True(o.ResultStatus == MeshOffset.Status.Cancelled || (o.Result != null && o.RefineRejectReason == "cancelled"), $"{k}: {o.ResultStatus} {o.RefineRejectReason}");
            }
        }

        // as on the grid of one size: a time limit that ends in the repair gives the result so far with its own marks, that of the last round that was kept or the one before the repair
        [Theory]
        [InlineData(0.4, false)] [InlineData(0.4, true)] [InlineData(4, true)]
        public void ACancelDuringTheRepair_GivesTheResultSoFar(double cells, bool badTriangle)
        {
            DMesh3 m = BlockWithPlate(cells);
            Action<MeshOffset> set = x => {
                x.UseParallel = false;
                if (badTriangle) x.LargerFirstForTests = first => {
                    int v = first.Mesh.VertexIndices().OrderByDescending(i => first.Mesh.GetVertex(i).Dot(Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25) * new Vector3d(-1, -0.1, -0.2))).First();
                    first.Mesh.SetVertex(v, first.Mesh.GetVertex(v) * (1 + H / first.Mesh.GetVertex(v).Length));
                };
            };
            int asked = 0;
            MeshOffset whole = Run(new DMesh3(m), -Ad, true, x => { set(x); x.CancelF = () => { if (x.PhaseMilliseconds.ContainsKey("missing")) ++asked; return false; }; });
            AssertGood(whole);
            Assert.True(asked > 20, asked + " calls");
            MeshOffset start = null;
            int before = 0, later = 0;
            for (int k = 0; k < 8; ++k) {
                int stop = 2 + (int)((asked - 2) * (long)k / 7), seen = 0;      // (the first is that of the check itself)
                MeshOffset o = Run(new DMesh3(m), -Ad, true, x => { set(x); x.CancelF = () => x.PhaseMilliseconds.ContainsKey("missing") && ++seen >= stop; });
                string at = $"call {stop} of {asked}";
                Assert.True(o.UsedLargerCells && o.SelfIntersectionFree && o.Result.IsClosed(), at + ": " + o.LargerReason);
                Assert.True(o.RefineRejectReason == "cancelled", at + ": " + o.RefineRejectReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, true) ?? "");
                if (o.MissingRefineFactor == 1) {
                    // (before the repair: the marks say what is wrong with it)
                    ++before;
                    if (start == null) start = o;
                    Assert.True(o.Result.IsSameMesh(start.Result, true), at);
                    Assert.Equal((start.BandDeviation, start.UncertifiedTriangles, start.MissingBound, start.MissingPoints, start.OffsetPointsChecked), (o.BandDeviation, o.UncertifiedTriangles, o.MissingBound, o.MissingPoints, o.OffsetPointsChecked));
                    if (cells < 1) Assert.False(o.SurfaceComplete);
                    Assert.Equal(badTriangle, o.UncertifiedTriangles > 0);
                    Assert.False(o.BandCertified);
                } else {
                    ++later;
                    Assert.False(o.Result.IsSameMesh(start.Result, true), at);
                    Assert.True(o.MissingBound < start.MissingBound && (o.Result.IsSameMesh(whole.Result, true) || !o.SurfaceComplete), at);
                }
            }
            Assert.True(before > 1 && later + (cells > 1 ? 1 : 0) > 0, $"{before} before, {later} later");
            if (badTriangle) return;
            // (that of the first contour)
            LargeCellContour.Stage first = null;
            int triangles = 0;
            double size = 0;
            Run(new DMesh3(m), -Ad, true, x => x.LargerFirstForTests = stage => { first = stage; triangles = stage.Mesh.TriangleCount; size = stage.Mesh.CachedBounds.DiagonalLength; });
            double scale = start.Result.CachedBounds.DiagonalLength / size;
            Assert.Equal(triangles, start.Result.TriangleCount);
            Assert.Equal(first.Deviation * scale, start.BandDeviation, 12);
            Assert.Equal(first.Cover.Bound * scale, start.MissingBound, 12);
        }

        // without the check for missing surface nothing is said about it, and the certificate is that of the grid of one size
        [Theory]
        [InlineData(4)] [InlineData(0.4)]
        public void WithoutTheCheckForMissingSurface_TheRestIsAsWithIt(double cells)
        {
            DMesh3 m = BlockWithPlate(cells);
            MeshOffset one = Run(m, -Ad, false, x => x.CheckMissingSurface = false), larger = Run(m, -Ad, true, x => x.CheckMissingSurface = false);
            Assert.True(larger.UsedLargerCells, larger.LargerReason);
            Assert.True(one.UncertifiedTriangles == 0 && larger.UncertifiedTriangles == 0 && larger.SelfIntersectionFree);
            Assert.Equal(one.SurfaceComplete, larger.SurfaceComplete);
            Assert.Equal(one.BandCertified, larger.BandCertified);
            Assert.Equal(0, larger.OffsetPointsChecked);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(larger.Result, true) ?? "");
        }

        // without the repair the larger cells can miss surface that the grid of one size has: then that one is used
        [Fact]
        public void WithoutTheRepair_MissingSurface_GivesTheGridOfOneSize()
        {
            Action<MeshOffset> set = x => x.RefineMissingSurface = false;
            MeshOffset one = Run(BlockWithPlate(4), -Ad, false, set), o = Run(BlockWithPlate(4), -Ad, true, x => { set(x); x.LargerFirstForTests = first => MoveFlat(first.Mesh, 1.5 * H); });
            Assert.Equal("incomplete", o.LargerReason);
            Assert.True(one.SurfaceComplete && o.SurfaceComplete && o.BandCertified && !o.UsedLargerCells);
            Assert.True(o.Result.IsSameMesh(one.Result, true));
        }

        // where nothing cures a triangle without a certificate, the grid of one size does it: it has none
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void WithoutTheRepair_ATriangleWithoutACertificate_GivesTheGridOfOneSize(bool check)
        {
            MeshOffset o = Run(BlockWithPlate(4), -Ad, true, x => {
                x.CheckMissingSurface = check; x.RefineMissingSurface = false;
                x.LargerFirstForTests = first => {
                    // (so little that no surface is missing by it)
                    Assert.True(MoveFlat(first.Mesh, 0.52 * H));
                };
            });
            Assert.False(o.UsedLargerCells);
            Assert.Equal("uncertified", o.LargerReason);
            Assert.Equal(0, o.UncertifiedTriangles);
        }

        // the side of the block away from the plate
        static readonly Vector3d Away = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25) * new Vector3d(-1, 0, 0);

        // moves the vertex farthest from the plate in a flat place, of those that are allowed, along the normal: a fault of that size
        static bool MoveFlat(DMesh3 mesh, double by, Func<int, bool> allowed = null)
        {
            int best = -1;
            double far = 0;
            foreach (int v in mesh.VertexIndices()) {
                double at = mesh.GetVertex(v).Dot(Away);
                if (best >= 0 && at <= far + 1e-9 || allowed != null && !allowed(v)) continue;
                Vector3d n = mesh.GetTriNormal(mesh.VtxTrianglesItr(v).First());
                if (mesh.VtxTrianglesItr(v).All(t => mesh.GetTriNormal(t).Dot(n) > 1 - 1e-9)) { best = v; far = at; }
            }
            if (best >= 0) mesh.SetVertex(best, mesh.GetVertex(best) + by * mesh.GetTriNormal(mesh.VtxTrianglesItr(best).First()));
            return best >= 0;
        }

        static Func<int, bool> AllNew(LargeCellContour.Stage stage, double[] known)
        {
            return v => known == null || stage.Mesh.VtxTrianglesItr(v).All(t => known[t] < 0);
        }

        // a fault in what became small for the repair is seen by the certificate, and by the check for missing surface of the places that changed
        [Theory]
        [InlineData(0.4, false, false, 1.5)] [InlineData(0.4, true, false, 1.5)] [InlineData(4, false, true, 1.5)] [InlineData(4, true, true, 1.5)]
        [InlineData(0.4, false, false, 0.52)] [InlineData(0.4, true, false, 0.52)] [InlineData(4, false, true, 0.52)] [InlineData(4, true, true, 0.52)]
        public void AFaultInTheNewSmallCells_IsSeen(double cells, bool whole, bool bad, double by)
        {
            int moved = 0;
            MeshOffset o = Run(BlockWithPlate(cells), -Ad, true, x => {
                x.LargerWholeForTests = whole;
                if (bad) x.LargerFirstForTests = first => MoveFlat(first.Mesh, 0.52 * H);
                x.LargerSmallerForTests = (stage, known, _) => { if (moved == 0 && MoveFlat(stage.Mesh, by * H, AllNew(stage, known))) ++moved; };
            });
            Assert.Equal(1, moved);
            if (by > 1) AssertGood(o);      // (else no surface is missing there, so nothing is repaired, and the result says that it is not certified)
            Assert.True(o.SurfaceComplete && o.BandCertified == (o.UncertifiedTriangles == 0));
            // (measured from the beginning: the fault is not in the result, or in its deviation)
            int uncertified;
            DMesh3 m = BlockWithPlate(cells);
            Assert.True(MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), o.Result, -Ad, o.BandDeviation * (1 + 1e-9), 12, true, out uncertified, null, 0, () => false) <= o.BandDeviation * (1 + 1e-9));
            Assert.Equal(0, uncertified);
            if (o.BandCertified) Assert.True(o.BandDeviation <= 0.5 * H * (1 + 1e-9));
        }

        // what is new in the contour with more small cells is checked again for missing surface, as far around as a triangle can be the nearest one of a place
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void WhatIsNewWithSmallCells_IsCheckedAgain(bool whole)
        {
            int points = 0, missed = 0;
            Run(BlockWithPlate(0.4), -Ad, true, x => {
                x.LargerWholeForTests = whole;
                x.UseParallel = false;
                var made = new List<Vector3d>();
                Func<Vector3d, bool> again = null;
                x.LargerSmallerForTests = (stage, known, looks) => {
                    if (again != null) return;
                    again = looks;
                    foreach (int t in stage.Mesh.TriangleIndices()) if (known[t] < 0) for (int k = 0; k < 3; ++k) made.Add(stage.Mesh.GetTriVertex(t, k));
                };
                x.LargerRoundForTests = (before, after, nearby) => {
                    if (points > 0) return;
                    foreach (Vector3d p in made)
                        for (int k = 0; k < 6; ++k) {
                            Vector3d y = p;
                            y[k >> 1] += ((k & 1) == 0 ? 1.5 : -1.5) * H * (1 - 1e-6);
                            ++points;
                            if (!again(y)) ++missed;
                        }
                };
            });
            Assert.True(points > 10000, points + " points");
            Assert.True(missed == 0, $"{missed} of {points}");
        }

        // RefineUncertified asks for finer cells at such triangles, which only the grid of one size has: it is asked at once
        [Fact]
        public void WithRefineUncertified_ATriangleWithoutACertificate_GivesTheGridOfOneSize()
        {
            bool moved = false;
            Action<MeshOffset> refine = x => x.RefineUncertified = true;
            MeshOffset one = Run(BlockWithPlate(0.4), -Ad, false, refine), o = Run(BlockWithPlate(0.4), -Ad, true, x => {
                refine(x);
                x.LargerFirstForTests = first => moved = MoveFlat(first.Mesh, 0.52 * H);
            });
            Assert.True(moved && !o.UsedLargerCells);
            Assert.Equal("uncertified", o.LargerReason);
            Assert.Equal(0, o.LargerJoined + o.LargerWholeAgain);
            Assert.True(o.Result.IsSameMesh(one.Result, true));
        }

        // where the attempt is dropped, nothing of it stays: every public result is that without the option
        [Theory]
        [InlineData(0.2, 100, 0, "Success")] [InlineData(4, 10, 0, "Success")] [InlineData(0.2, 0, 20000, "GridTooLarge")]
        public void ADroppedAttempt_LeavesNothingBehind(double cells, long work, int stored, string status)
        {
            Func<bool, MeshOffset> run = larger => {
                var x = new MeshOffset(BlockWithPlate(cells), -Ad) { FallbackToFinerCell = false, RelativeCellSize = 0.25, LargerCells = larger, LargerDespiteThinParts = true };
                if (work > 0) x.MaxMissingRefineCells = work;
                if (stored > 0) { x.MaxStoredNodes = stored; x.MaxGridNodes = 1000; }
                if (cells > 1) {      // (a fault that only the larger cells have, and no work for the repair)
                    x.LargerFirstForTests = first => MoveFlat(first.Mesh, 1.5 * H);
                    x.LargerSmallerForTests = (stage, known, _) => MoveFlat(stage.Mesh, 1.5 * H, AllNew(stage, known));
                }
                x.Compute();
                return x;
            };
            MeshOffset one = run(false), o = run(true);
            Assert.Equal("incomplete", o.LargerReason);
            Assert.Equal(status, o.ResultStatus.ToString());
            Func<MeshOffset, string> all = x => string.Join("; ", typeof(MeshOffset).GetProperties().Where(q => q.GetIndexParameters().Length == 0).Select(q => (q.Name, q.GetValue(x)))
                .Concat(typeof(MeshOffset).GetFields().Where(q => !q.IsStatic).Select(q => (q.Name, q.GetValue(x))))
                .Where(q => q.Item2 is string || (q.Item2 is ValueType && q.Name != nameof(MeshOffset.LargerCells))).Select(q => q.Name + " " + q.Item2));
            Assert.Contains("SelfIntersectionFree", all(one));
            Assert.Contains("RefineRejectReason", all(one));
            Assert.Equal(all(one), all(o));
            Assert.True(one.Result == null ? o.Result == null : one.Result.IsSameMesh(o.Result, true));
        }

        // a slab with a wedge on it, turned and far from the origin
        static DMesh3 FarSlabWithWedge(int seed, out double d, out double cell)
        {
            var random = new Random(seed);
            Func<double, double, double> between = (a, b) => a + (b - a) * random.NextDouble();
            cell = between(0.035, 0.07); d = (random.Next(2) == 0 ? 1 : -1) * cell * between(2, 6);
            double angle = Math.Pow(10, between(0.5, 1.9)) * Math.PI / 180, height = between(0.3, 1.2), b = Math.Min(2 * height * Math.Tan(angle / 2), 1.2);
            var wedge = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(-b / 2, -0.6, -0.1), new Vector3d(b / 2, -0.6, -0.1), new Vector3d(b / 2, 0.6, -0.1), new Vector3d(-b / 2, 0.6, -0.1), new Vector3d(0, -0.6, height), new Vector3d(0, 0.6, height) }) wedge.AppendVertex(p);
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 3, 2), new Index3i(0, 1, 4), new Index3i(1, 2, 5), new Index3i(1, 5, 4), new Index3i(2, 3, 5), new Index3i(3, 0, 4), new Index3i(3, 4, 5) }) wedge.AppendTriangle(t);
            var slab = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(new Vector3d(0, 0, -0.35), new Vector3d(1, 1, 0.35)) }.Generate().MakeDMesh();
            var both = new ExactMeshBoolean(slab, wedge, ExactMeshBoolean.Operations.Union);
            Assert.True(both.Compute());
            MeshTransforms.Rotate(both.Result, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(between(-1, 1), between(-1, 1), between(-1, 1)).Normalized, between(0, 360)));
            MeshTransforms.Translate(both.Result, new Vector3d(between(-1, 1), between(-1, 1), between(-1, 1)) * Math.Pow(10, between(5, 7)));
            return both.Result;
        }

        // far from the origin the way back can make a result cross itself: then the grid of one size is asked at the same place, not only the next one
        [Theory]
        [InlineData(146, 1)] [InlineData(37, 4)]
        public void AResultThatCrossesAfterTheWayBack_GivesTheGridOfOneSize(int seed, int attempts)
        {
            double d, cell;
            DMesh3 m = FarSlabWithWedge(seed, out d, out cell);
            Action<MeshOffset> set = x => { x.RelativeCellSize = 0; x.CellSize = cell; };
            MeshOffset one = Run(m, d, false, set), o = Run(m, d, true, set);
            Assert.Equal("way back", o.LargerReason);
            Assert.True(o.SelfIntersectionFree && !o.UsedLargerCells);
            Assert.Equal((attempts, attempts), (one.Attempts, o.Attempts));
            Assert.True(o.Result.IsSameMesh(one.Result, true));
        }

        // a point of a thin part that the first check found is counted against the result, also where the repair starts from another check
        [Fact]
        public void AThinPointOfTheFirstCheck_IsCounted()
        {
            LargeCellContour.Stage start = null;
            int added = 0;
            Action<MeshOffset> bad = x => x.LargerFirstForTests = first => { start = first; MoveFlat(first.Mesh, 0.52 * H); };
            Assert.Equal(0, Run(BlockWithPlate(4), -Ad, true, bad).MissingThinPoints);
            MeshOffset o = Run(BlockWithPlate(4), -Ad, true, x => {
                bad(x);
                x.LargerSmallerForTests = (stage, known, _) => { if (added++ == 0) start.Cover.Thin.Add(new MeshOffset.ThinPatch { At = start.Mesh.CachedBounds.Max + 3 * H * Vector3d.One, Radius = 0 }); };
            });
            Assert.True(added > 0 && o.UsedLargerCells);
            Assert.Equal(1, o.MissingThinPoints);
            Assert.True(o.MissingThinDistance > 3 * H);
        }

        // the check after a round looks at every place whose nearest triangles can be other ones: also where the border went beyond the replaced rings
        [Theory]
        [InlineData(2, 0.15)] [InlineData(1, 0.15)] [InlineData(3, 0.15)] [InlineData(5, 0.3)]
        public void TheCheckAfterARound_LooksWhereverTheMeshChanged(int seed, double share)
        {
            int rounds = 0, changed = 0, missed = 0, flipped = 0, shifted = 0;
            var random = new Random(seed);
            MeshOffset o = Run(BlockWithPlate(0.4), -Ad, true, x => {
                x.UseParallel = false;
                Func<Vector3d, bool> again = null;      // (where cells became small since the last round is checked as well)
                // (quads split along the other diagonal)
                x.LargerSmallerForTests = (stage, known, looks) => {
                    again = looks;
                    DMesh3 mesh = stage.Mesh;
                    // (and vertices moved a little within their plane: no triangle at them is one of the new contour)
                    foreach (int v in mesh.VertexIndices().Where(v => random.NextDouble() < share).ToList()) {
                        Vector3d n = mesh.GetTriNormal(mesh.VtxTrianglesItr(v).First()), p = mesh.GetVertex(v);
                        if (mesh.VtxTrianglesItr(v).Any(t => mesh.GetTriNormal(t).Dot(n) < 1 - 1e-9)) continue;
                        mesh.SetVertex(v, p + 0.05 * (mesh.GetVertex(mesh.VtxVerticesItr(v).First()) - p));
                        ++shifted;
                        if (known != null) foreach (int t in mesh.VtxTrianglesItr(v)) known[t] = -1;
                    }
                    foreach (int e in mesh.EdgeIndices().ToList()) {
                        Index2i t = mesh.GetEdgeT(e), v = mesh.GetEdgeV(e);
                        Index2i other = mesh.GetEdgeOpposingV(e);
                        if (random.NextDouble() > 0.5 || mesh.GetTriNormal(t.a).Dot(mesh.GetTriNormal(t.b)) < 1 - 1e-9) continue;
                        Vector3d a = mesh.GetVertex(v.a), b = mesh.GetVertex(v.b), c = mesh.GetVertex(other.a), d = mesh.GetVertex(other.b);
                        if ((0.5 * (a + b)).Distance(0.5 * (c + d)) > 0.2 * a.Distance(b)) continue;
                        DMesh3.EdgeFlipInfo info;
                        if (mesh.FlipEdge(e, out info) == MeshResult.Ok) { ++flipped; if (known != null) known[t.a] = known[t.b] = -1; }
                    }
                };
                x.LargerRoundForTests = (before, after, nearby) => {
                    ++rounds;
                    if (nearby == null) return;
                    Func<DMesh3, HashSet<(Vector3d, Vector3d, Vector3d)>> all = mesh => new HashSet<(Vector3d, Vector3d, Vector3d)>(mesh.TriangleIndices().Select(t => Key(mesh, t)));
                    HashSet<(Vector3d, Vector3d, Vector3d)> old = all(before), made = all(after);
                    double reach = 1.5 * H * (1 - 1e-6);      // (a cell and the tolerance)
                    // (the first round starts from this mesh, so there its own check has to do)
                    foreach (var t in old.Where(q => !made.Contains(q)).Concat(made.Where(q => !old.Contains(q)))) {
                        ++changed;
                        foreach (Vector3d p in new[] { t.Item1, t.Item2, t.Item3 })
                            for (int k = 0; k < 6; ++k) {
                                Vector3d y = p;
                                y[k >> 1] += (k & 1) == 0 ? reach : -reach;
                                if (!nearby(y) && (rounds == 1 || again == null || !again(y))) ++missed;
                            }
                    }
                    again = null;
                };
            });
            Assert.True(rounds > 0 && changed > 100, $"{rounds} rounds, {changed} changed");
            Assert.True(flipped > 100 && shifted > 100 && o.SeamMatched > 0, $"{flipped} flipped, {o.SeamMatched} at the border");
            Assert.True(missed == 0, $"{missed} of {6 * 3 * changed} places");
        }

        static (Vector3d, Vector3d, Vector3d) Key(DMesh3 mesh, int t)
        {
            var p = Enumerable.Range(0, 3).Select(k => mesh.GetTriVertex(t, k)).OrderBy(q => q.x).ThenBy(q => q.y).ThenBy(q => q.z).ToArray();
            return (p[0], p[1], p[2]);
        }

        // two meshes with the same vertices, but some quads around the border of the new part split along the other diagonal: the parts taken from the two fit together
        [Theory]
        [InlineData(2, 0.3)] [InlineData(4, 0.5)] [InlineData(3, 0.5)]
        public void QuadsSplitTheOtherWay_AtTheSeam_StillGiveAClosedMesh(int seed, double share)
        {
            const double h = 0.05;
            DMesh3 old = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1.5, 1.5, 0.5)), EdgeVertices = 61, NoSharedVertices = false }.Generate().MakeDMesh();
            var fresh = new DMesh3(old);
            var random = new Random(seed);
            foreach (int e in fresh.EdgeIndices().ToList()) {
                Index2i t = fresh.GetEdgeT(e), v = fresh.GetEdgeV(e);
                Vector3d along = fresh.GetVertex(v.a) - fresh.GetVertex(v.b);
                bool diagonal = Math.Abs(along.x) > 1e-9 && Math.Abs(along.y) > 1e-9 && Math.Abs(along.z) < 1e-9;
                DMesh3.EdgeFlipInfo info;
                if (diagonal && random.NextDouble() < share) Assert.Equal(MeshResult.Ok, fresh.FlipEdge(e, out info));
            }
            var middle = new Vector3d(0, 0, 0.5);
            Func<Vector3d, int, bool> within = (p, rings) => p.Distance(middle) <= rings * h;
            var drop = new bool[old.MaxVertexID];
            foreach (int v in old.VertexIndices()) drop[v] = within(old.GetVertex(v), MeshOffset.LocalReplace);
            int[] twin; bool[] keep, take;
            var o = new MeshOffset(old, 0.1);
            Assert.True(o.match_seam(old, fresh, drop, within, new Vector3d(-2, -2, -1), h, new List<Vector3i>(), out twin, out keep, out take));
            var joined = new DMesh3();
            foreach (int v in old.VertexIndices()) Assert.Equal(v, joined.AppendVertex(old.GetVertex(v)));
            foreach (int t in old.TriangleIndices()) if (keep[t]) Assert.True(joined.AppendTriangle(old.GetTriangle(t)) >= 0);
            foreach (int t in fresh.TriangleIndices()) {
                Index3i v = fresh.GetTriangle(t);
                if (take[t]) Assert.True(joined.AppendTriangle(twin[v.a], twin[v.b], twin[v.c]) >= 0);
            }
            Assert.True(joined.IsClosed());
            Assert.Equal(Invariance.Volume(old), Invariance.Volume(joined), 9);
            Assert.True(o.SeamMatched > 0);
        }

        [Fact]
        public void ACrossingAtTheSeam_IsFound()
        {
            const double h = 0.05;
            DMesh3 m = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, 0.1 * Vector3d.One) }.Generate().MakeDMesh();
            foreach (double x in new[] { 0.3, 0.1 }) {
                DMesh3 other = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(new Vector3d(x, 0.03, 0.02), 0.1 * Vector3d.One) }.Generate().MakeDMesh(), both = new DMesh3(m);
                MeshEditor.Append(both, other);
                var at = new Vector3d(0.35, 0, 0);
                Assert.Equal(x < 0.2, MeshOffset.crosses_at_seam(both, (p, rings) => p.Distance(at) <= rings * h, h));
            }
        }
    }
}
