using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.CheckMissingSurface and RefineMissingSurface (#2623): a part (or a gap) thinner than a cell that the grid steps over is reported, and contoured
    /// on finer cells. The known answer: a block with a plate of thickness 2 |d| + w: the inset keeps a sheet of thickness w in the middle of the plate.
    /// </summary>
    public class MeshOffsetMissingSurfaceTests
    {
        const double Ad = 0.25, H = Ad / 4, Z0 = 0.8;
        const double X0 = 2 + 2 * Ad, X1 = 4 - Ad, Y0 = 0.3 + Ad, Y1 = 1.8 - Ad;       // the sheet, away from the block

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => DegenerateFamilies.Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        // the block [0, 2]^3 with the plate x in [1, 4], y in [0.3, 1.8], z from Z0, thickness 2 |d| + wCells cells
        static DMesh3 BlockWithPlate(double wCells)
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2), Box(1, 0.3, Z0, 4, 1.8, Z0 + 2 * Ad + wCells * H), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return u.Result;
        }

        static MeshOffset Run(DMesh3 m, double d, bool check, bool refine, bool parallel = true, Action<MeshOffset> set = null)
        {
            var o = new MeshOffset(m, d) { FallbackToFinerCell = false, CheckMissingSurface = check, RefineMissingSurface = refine, UseParallel = parallel };
            set?.Invoke(o);
            Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing, o.ResultStatus.ToString());
            return o;
        }

        // the largest distance from the two sides of the known sheet to the result
        static double SheetDistance(MeshOffset o, double wCells)
        {
            var tree = new DMeshAABBTree3(o.Result, true);
            double worst = 0;
            for (int i = 0; i <= 12; ++i)
                for (int j = 0; j <= 12; ++j)
                    foreach (double z in new[] { Z0 + Ad, Z0 + Ad + wCells * H }) {
                        tree.FindNearestTriangle(new Vector3d(X0 + (X1 - X0) * i / 12, Y0 + (Y1 - Y0) * j / 12, z), out double sq);
                        worst = Math.Max(worst, Math.Sqrt(sq));
                    }
            return worst;
        }

        static void AssertClean(MeshOffset o)
        {
            Assert.True(o.SelfIntersectionFree);
            Assert.True(o.BandCertified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        [Theory]
        [InlineData(0.4, 2)]
        [InlineData(0.2, 4)]
        public void SheetThinnerThanACell_IsReported_AndRefinedBack(double w, int maxFactor)
        {
            DMesh3 m = BlockWithPlate(w);
            MeshOffset check = Run(m, -Ad, true, false);
            Assert.True(check.UncertifiedTriangles == 0 && check.BandDeviation <= 0.5 * H);      // where there is a result, it is right
            Assert.False(check.BandCertified);                         // but the certificate needs the whole surface
            Assert.False(check.SurfaceComplete);
            Assert.True(check.MissingBound >= check.MissingDistance && check.MissingBound < check.MissingDistance + H);
            Assert.True(SheetDistance(check, w) > Ad);
            Assert.True(check.MissingPoints > 100);
            Assert.True(check.OffsetPointsChecked > check.MissingPoints);
            Assert.True(check.MissingDistance > 4 * Ad);
            Assert.Equal(1, check.MissingRefineFactor);

            MeshOffset refined = Run(m, -Ad, true, true);
            Assert.Equal(0, refined.MissingPoints);
            Assert.Equal(0, refined.MissingDistance);
            Assert.True(refined.SurfaceComplete && refined.MissingBound <= 0.5 * H);
            Assert.InRange(refined.MissingRefineFactor, 2, maxFactor);
            Assert.True(SheetDistance(refined, w) <= 0.5 * H * (1 + 1e-9));
            AssertClean(refined);
        }

        [Fact]
        public void SheetTooWideForTheFinestCells_StaysReported()
        {
            DMesh3 m = BlockWithPlate(0.06);
            // (h / 32 would find it, with more cells than a tip may have)
            MeshOffset check = Run(m, -Ad, true, false), refined = Run(m, -Ad, true, true);
            Assert.True(refined.RefineRejectReason == "node limit" || refined.RefineRejectReason == "work limit", refined.RefineRejectReason);
            Assert.True(check.MissingPoints > 100);
            // (the finer cells show the wider rim where the sheet meets the block, not the sheet)
            Assert.InRange(refined.MissingPoints, check.MissingPoints / 2, check.MissingPoints);
            Assert.True(refined.MissingDistance > 4 * Ad && refined.MissingBound >= refined.MissingDistance);
            Assert.False(refined.SurfaceComplete || refined.BandCertified);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refined.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void NothingMissing_IsNotReported()
        {
            foreach (DMesh3 m in new[] { Box(0, 0, 0, 2, 2, 2), BlockWithPlate(3) }) {
                MeshOffset o = Run(m, -Ad, true, true);
                Assert.True(o.OffsetPointsChecked > 100);
                Assert.Equal(0, o.MissingPoints);
                Assert.Equal(1, o.MissingRefineFactor);
                Assert.True(o.BandCertified);
            }
        }

        // a plate of exactly 2 |d|: its sheet has no volume and does not count; only the tip of the wedge towards it, inside the block, is thinner than a cell
        [Fact]
        public void SheetWithoutVolume_IsNotReported()
        {
            MeshOffset o = Run(BlockWithPlate(0), -Ad, true, false);
            Assert.True(o.MissingBound < 0.3 * Ad);
        }

        // #2623: a cube with a flange of 2 m + t: its inset by 1 has a sheet of the thickness t that reaches 4 out (cell 0.25). Too thin to be found, so it must be reported
        static DMesh3 CubeWithFlange(double t, double end = 13)
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 8, 8, 8), Box(7, 0, 3, end, 8, 5 + t), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(u.Compute());
            return u.Result;
        }

        [Theory]
        [InlineData(0.0001)]
        [InlineData(0.001)]     // 0.004 cells
        [InlineData(0.003)]
        public void SheetTooThinToRefine_IsNeverComplete(double t)
        {
            MeshOffset o = Run(CubeWithFlange(t), -1, true, true);
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.True(o.MissingThinPoints > 100, $"{o.MissingThinPoints}");
            var tree = new DMeshAABBTree3(o.Result, true);
            double end = 0;         // the far edge of the sheet, x = 12
            for (double y = 1; y <= 7; y += 0.25) { tree.FindNearestTriangle(new Vector3d(12, y, 4), out double sq); end = Math.Max(end, Math.Sqrt(sq)); }
            Assert.True(end > 3);
            Assert.InRange(o.MissingThinDistance, end - 0.25, end + 1e-9);
            Assert.True(o.MissingBound >= end, $"{o.MissingBound} {end}");
        }

        // the limit of one cell from both sides: the sheet reaches 0.2 or 0.6 past the cube's inset (tolerance 0.125, cell 0.25)
        [Theory]
        [InlineData(9.2, true)]
        [InlineData(9.6, false)]
        public void SheetTooThinToRefine_OnlyNamedUpToACell(double end, bool complete)
        {
            MeshOffset o = Run(CubeWithFlange(0.001, end), -1, true, true);
            Assert.True(o.MissingThinPoints > 0);
            Assert.True(complete ? o.MissingThinDistance < 0.375 : o.MissingThinDistance > 0.375 && o.MissingThinDistance < 0.875, $"{o.MissingThinDistance}");
            Assert.Equal(complete, o.SurfaceComplete);
            Assert.Equal(complete, o.BandCertified);
        }

        // the run at a coarser cell, which replaces the one that was refused, brings its numbers along
        [Fact]
        public void SheetTooThinToRefine_AtACoarserCell_IsReported()
        {
            DMesh3 m = CubeWithFlange(0.001);
            MeshOffset one = Run(new DMesh3(m), -1, true, true, set: x => x.CellSize = 0.5);
            var o = new MeshOffset(m, -1) { CellSize = 0.01, MaxGridNodes = 100000, MaxStoredNodes = 100000, AllowCoarserCell = true, RefineMissingSurface = true };
            Assert.True(o.Compute());
            Assert.True(o.CoarserCellUsed && o.Result.IsSameMesh(one.Result, true));
            Assert.True(one.MissingThinPoints > 0);
            Assert.Equal((one.MissingThinPoints, one.MissingThinDistance, one.SurfaceComplete), (o.MissingThinPoints, o.MissingThinDistance, o.SurfaceComplete));
        }

        // a sheet 0.08 cells wide and 4 long: the patches are split until their centres lie in it (244 points if they are not)
        [Fact]
        public void SheetTooThinToRefine_AndNarrow_IsFoundAllAlong()
        {
            DMesh3 m = Box(0, 0, 0, 2.02, 6, 2.001);
            new MeshEditor(m).AppendMesh(Box(5, 0, 0, 8, 6, 3));
            MeshOffset o = Run(m, -1, true, true);
            Assert.False(o.SurfaceComplete);
            Assert.True(o.MissingThinPoints > 600, $"{o.MissingThinPoints}");
        }

        // the same with walls of strips 0.01 wide (0.04 cells): each patch lies in front of several triangles
        [Fact]
        public void SheetTooThinToRefine_BetweenNarrowTriangles_IsNeverComplete()
        {
            const int N = 300;
            var m = new DMesh3();
            for (int i = 0; i <= N; ++i)
                foreach (var (y, z) in new[] { (0.0, 0.0), (3.0, 0.0), (3.0, 2.001), (0.0, 2.001) }) m.AppendVertex(new Vector3d(3.0 * i / N, y, z));
            void quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < N; ++i)
                for (int k = 0; k < 4; ++k) quad(4 * i + k, 4 * i + (k + 1) % 4, 4 * i + 4 + (k + 1) % 4, 4 * i + 4 + k);
            quad(3, 2, 1, 0); quad(4 * N, 4 * N + 1, 4 * N + 2, 4 * N + 3);
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
            Assert.True(m.IsClosed());
            new MeshEditor(m).AppendMesh(Box(5, 0, 0, 8, 3, 3));      // (keeps the result from being empty)
            MeshOffset o = Run(m, -1, true, false);
            Assert.False(o.SurfaceComplete);
            Assert.True(o.MissingThinPoints > 100 && o.MissingThinDistance > 3, $"{o.MissingThinPoints} {o.MissingThinDistance}");
        }

        // a plate 3 x 2.25 with a fine grid on both sides over [1, 2] x [1, 1.25], where its inset by 1 leaves a sheet, and a box 6 away
        static DMesh3 FineWalls(double thick, int perUnit)
        {
            List<double> lines(double end, int n)
            {
                var l = new List<double> { 0, 0.98 };
                for (int i = 0; i <= n; ++i) l.Add(1 + (double)i / perUnit);
                l.Add(l[l.Count - 1] + 0.02); l.Add(end);
                return l;
            }
            List<double> xs = lines(3, perUnit), ys = lines(2.25, perUnit / 4);
            int nx = xs.Count, ny = ys.Count;
            var m = new DMesh3();
            foreach (double z in new[] { 0, thick })
                foreach (double y in ys)
                    foreach (double x in xs) m.AppendVertex(new Vector3d(x, y, z));
            int id(int i, int j, int k) => k * nx * ny + j * nx + i;
            void quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) { quad(id(i, j, 1), id(i + 1, j, 1), id(i + 1, j + 1, 1), id(i, j + 1, 1)); quad(id(i, j, 0), id(i, j + 1, 0), id(i + 1, j + 1, 0), id(i + 1, j, 0)); }
            for (int i = 0; i + 1 < nx; ++i) { quad(id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 0, 1), id(i, 0, 1)); quad(id(i + 1, ny - 1, 0), id(i, ny - 1, 0), id(i, ny - 1, 1), id(i + 1, ny - 1, 1)); }
            for (int j = 0; j + 1 < ny; ++j) { quad(id(nx - 1, j, 0), id(nx - 1, j + 1, 0), id(nx - 1, j + 1, 1), id(nx - 1, j, 1)); quad(id(0, j + 1, 0), id(0, j, 0), id(0, j, 1), id(0, j + 1, 1)); }
            Assert.True(m.IsClosed());
            new MeshEditor(m).AppendMesh(Box(6, 0, 0, 9, 3, 3));
            Assert.True(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x > 0);
            return m;
        }

        // the first patch over a triangle is no larger than the triangle: also a small one must see the sheet behind it
        [Theory]
        [InlineData(2.0002, 76)]     // triangles of 0.026 cells, a sheet of 0.0004 cells
        [InlineData(2.002, 76)]
        [InlineData(2.002, 200)]     // 0.01 cells
        public void SheetTooThinToRefine_BehindSmallTriangles_IsNeverComplete(double thick, int perUnit)
        {
            var o = new MeshOffset(FineWalls(thick, perUnit), -1) { RelativeCellSize = 0.5, RefineMissingSurface = true };
            Assert.True(o.Compute());
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.True(o.MissingThinPoints > 100 && o.MissingBound > 5, $"{o.MissingThinPoints} {o.MissingBound}");
        }

        // the same small triangles in front of a touching box 2.002 thick: the offset of the shared face is thin there, but on the wrong side
        [Fact]
        public void ThinSheetInsideATouchingPart_BehindSmallTriangles_IsNotReported()
        {
            DMesh3 m = FineWalls(2, 76);
            new MeshEditor(m).AppendMesh(Box(0, 0, 2, 3, 2.25, 4.002));
            var o = new MeshOffset(m, 1) { RelativeCellSize = 0.5, RefineMissingSurface = true };
            Assert.True(o.Compute());
            Assert.Equal(0, o.MissingThinPoints);
            Assert.True(o.SurfaceComplete);
        }

        // out of work: a patch that is not decided counts as missing. The flange 2.001 x 2.001 leaves a thread 4 long, which no centre of a first patch hits
        [Fact]
        public void ThinPatchesOutOfWork_CountAsMissing()
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 8, 8, 8), Box(7, 3, 3, 13, 5.001, 5.001), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(u.Compute());
            DMesh3 result = Box(1, 1, 1, 7, 7, 7);
            MeshOffset.Cover none = MeshOffset.cover_offset(u.Result, new DMeshAABBTree3(u.Result, true), result, -1, 0.3, 0.15, true, () => false, thinLimit: 0);
            for (double x = 9; x < 11.9; x += 0.3)
                Assert.Contains(none.Thin, t => t.At.Distance(new Vector3d(x, 4.0005, 4.0005)) < t.Radius + 0.3);
        }

        // two touching boxes, the second 2.001 thick: the offset of the shared face lies in the middle of the second one, thin, but on the wrong side
        [Fact]
        public void ThinSheetInsideATouchingPart_IsNotReported()
        {
            DMesh3 m = Box(0, 0, 0, 6, 6, 2);
            new MeshEditor(m).AppendMesh(Box(0, 0, 2, 6, 6, 4.001));
            MeshOffset o = Run(m, 1, true, false);
            Assert.Equal(0, o.MissingThinPoints);
            Assert.True(o.SurfaceComplete);
        }

        // a flange of exactly 2 leaves a sheet without volume, which is none
        [Fact]
        public void FlangeOfExactlyTwiceTheDistance_LeavesNoSheet()
        {
            MeshOffset o = Run(CubeWithFlange(0), -1, true, true);
            Assert.True(o.BandCertified);
            Assert.Equal(0, o.MissingThinPoints);
            Assert.Equal(0, o.MissingThinDistance);
        }

        // the same outwards: two blocks with a gap of 2 + t between them keep a gap of t
        [Fact]
        public void GapTooThinToRefine_IsNeverComplete()
        {
            DMesh3 m = Box(0, 0, 0, 6, 6, 2);
            new MeshEditor(m).AppendMesh(Box(0, 0, 4.001, 6, 6, 6));
            MeshOffset o = Run(m, 1, true, true);
            Assert.False(o.SurfaceComplete || o.BandCertified);
            Assert.True(o.MissingThinPoints > 100 && o.MissingThinDistance > 2, $"{o.MissingThinPoints} {o.MissingThinDistance}");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SheetTooThinToRefine_InEveryFrame_SerialAgainAndCheckAlone(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = CubeWithFlange(0.001), m = Invariance.Transformed(plain, s);
            MeshOffset one = Run(plain, -1, true, false), o = Run(m, -s.Scale, true, false), serial = Run(m, -s.Scale, true, false, parallel: false);
            Assert.False(o.SurfaceComplete);
            Assert.InRange(o.MissingThinPoints, 0.8 * one.MissingThinPoints, 1.25 * one.MissingThinPoints);
            // (measured 19,280, about half of them the smallest patches at the rim of the sheet, #3134: a patch is not split further once its centre is a point of the offset
            // surface, up to rounding. Else many times as many)
            Assert.InRange(one.MissingThinPoints, 101, 25000);
            Assert.InRange(o.MissingThinDistance / s.Scale, one.MissingThinDistance - 0.3, one.MissingThinDistance + 0.3);
            Assert.Equal(o.MissingThinPoints, serial.MissingThinPoints);
            Assert.Equal(BitConverter.DoubleToInt64Bits(o.MissingThinDistance), BitConverter.DoubleToInt64Bits(serial.MissingThinDistance));
            if (name.StartsWith("scale 2^")) {
                Assert.Equal(one.MissingThinPoints, o.MissingThinPoints);
                Assert.Equal(one.MissingThinDistance * s.Scale, o.MissingThinDistance);
            }
            int points = o.MissingThinPoints;
            o.Compute();
            Assert.Equal(points, o.MissingThinPoints);
        }

        // the face shared by two touching parts has its offset inside the other part: not offset surface, not missing
        [Fact]
        public void TouchingParts_TheirContactIsNotReported()
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(m, Box(1, 0, 0, 2, 1, 1));
            foreach (double d in new[] { 0.1, -0.1 }) {
                MeshOffset o = Run(m, d, true, false);
                Assert.Equal(0, o.MissingPoints);
                Assert.True(o.BandCertified);
            }
        }

        [Fact]
        public void OutwardGapThinnerThanACell_IsReported_AndRefinedBack()
        {
            // two boxes 2 d + 0.4 cells apart: the outward offset leaves a slit between them
            DMesh3 m = Box(0, 0, 0, 1, 2, 2);
            MeshEditor.Append(m, Box(1 + 2 * Ad + 0.4 * H, 0, 0, 3, 2, 2));
            MeshOffset check = Run(m, Ad, true, false), refined = Run(m, Ad, true, true);
            Assert.True(check.MissingPoints > 100);
            Assert.True(check.MissingDistance > 2 * Ad);
            Assert.Equal(0, refined.MissingPoints);
            AssertClean(refined);
            var tree = new DMeshAABBTree3(refined.Result, true);
            Assert.False(tree.IsInside(new Vector3d(1 + Ad + 0.2 * H, 1, 1)));      // the middle of the slit
            Assert.True(new DMeshAABBTree3(check.Result, true).IsInside(new Vector3d(1 + Ad + 0.2 * H, 1, 1)));
        }

        [Fact]
        public void TheCheckAlone_DoesNotChangeTheMesh()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset off = Run(m, -Ad, false, false), check = Run(m, -Ad, true, false);
            Assert.Equal("", Invariance.Difference(off.Result, check.Result));
            Assert.Equal(off.BandDeviation, check.BandDeviation);
            Assert.Equal(0, off.OffsetPointsChecked);
            Assert.Equal(0, off.MissingPoints);
            Assert.False(off.BandCertified);                           // unchecked is not certified
            Assert.True(double.IsPositiveInfinity(off.MissingBound));
            var defaults = new MeshOffset(m, -Ad);
            Assert.True(defaults.CheckMissingSurface);
            Assert.True(defaults.RefineMissingSurface);
            Assert.False(off.PhaseMilliseconds.ContainsKey("missing"));
        }

        // (Harmen 2026-12-23: repair by default, and mark what stays)
        [Fact]
        public void ByDefault_MissingSurfaceIsRepaired_AndWithoutTheCheckNothingIs()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset plain = Run(m, -Ad, true, false), repaired = Run(m, -Ad, true, true), unchecked_ = Run(m, -Ad, false, true);
            var defaults = new MeshOffset(m, -Ad);
            Assert.True(defaults.Compute());
            Assert.False(plain.SurfaceComplete);
            Assert.True(defaults.SurfaceComplete && defaults.BandCertified && defaults.MissingRefineFactor > 1);
            Assert.Equal("", Invariance.Difference(repaired.Result, defaults.Result));
            Assert.Equal("", Invariance.Difference(plain.Result, unchecked_.Result));
            Assert.False(unchecked_.BandCertified || unchecked_.SurfaceComplete);
            // nothing missing: the mesh is the one without the option
            DMesh3 whole = Box(0, 0, 0, 2, 2, 2);
            var same = new MeshOffset(whole, -Ad);
            Assert.True(same.Compute());
            Assert.Equal("", Invariance.Difference(Run(whole, -Ad, true, false).Result, same.Result));
        }

        [Fact]
        public void Serial_Parallel_AndReuse_GiveTheSame()
        {
            DMesh3 m = BlockWithPlate(0.2);
            MeshOffset a = Run(m, -Ad, true, true), b = Run(m, -Ad, true, true, parallel: false);
            Assert.Equal("", Invariance.Difference(a.Result, b.Result));
            Assert.Equal(a.OffsetPointsChecked, b.OffsetPointsChecked);
            DMesh3 first = a.Result;
            Assert.True(a.Compute());
            Assert.Equal("", Invariance.Difference(first, a.Result));
            Assert.Equal(b.MissingRefineFactor, a.MissingRefineFactor);
            a.CheckMissingSurface = a.RefineMissingSurface = false;
            Assert.True(a.Compute());
            Assert.Equal(0, a.OffsetPointsChecked);
            Assert.Equal(1, a.MissingRefineFactor);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset o = Run(Invariance.Transformed(m, s), -Ad * s.Scale, true, true);
            Assert.Equal(0, o.MissingPoints);
            Assert.True(o.OffsetPointsChecked > 1000);
            Assert.True(o.SelfIntersectionFree);
            Assert.True(o.BandDeviation <= 0.5 * H * s.Scale * 1.001);      // (the rounding of the far frames comes on top of the tolerance)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            // (the rounding of the way back from a far frame is in the bound: complete, it is the tolerance)
            Assert.True(!o.SurfaceComplete || o.MissingBound >= 0.5 * H * s.Scale * (1 - 1e-13));
            double v = Invariance.Volume(Run(m, -Ad, true, true).Result);
            Assert.InRange(Invariance.Volume(o.Result) / Math.Pow(s.Scale, 3), 0.97 * v, 1.03 * v);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                MeshOffset one = Run(m, -Ad, true, true);
                Assert.Equal("", Invariance.Difference(one.Result, Invariance.MappedBack(o.Result, s)));
                Assert.Equal(one.OffsetPointsChecked, o.OffsetPointsChecked);
                MeshOffset c1 = Run(m, -Ad, true, false), cs = Run(Invariance.Transformed(m, s), -Ad * s.Scale, true, false);
                Assert.Equal(c1.MissingPoints, cs.MissingPoints);
                Assert.Equal(c1.MissingDistance, cs.MissingDistance / s.Scale);
            }
        }

        [Fact]
        public void NodeLimit_KeepsTheFirstResult_AndTheReport()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset check = Run(m, -Ad, true, false), o = Run(m, -Ad, true, true, set: x => x.MaxStoredNodes = 1000);
            Assert.Equal("node limit", o.RefineRejectReason);
            Assert.Equal(check.MissingPoints, o.MissingPoints);
            Assert.Equal(check.MissingDistance, o.MissingDistance);
            Assert.Equal("", Invariance.Difference(check.Result, o.Result));
        }

        [Fact]
        public void TheFinerAndCoarserRuns_CarryTheCheck()
        {
            using var loose = new CentreBoundsOnly();     // (the case needs triangles that this bound does not certify)
            DMesh3 m = BlockWithPlate(0.2);
            // outward (round edges), the tolerance below the bound of the first grid: the finer run certifies and replaces it
            MeshOffset plain = Run(m, Ad, true, false);
            MeshOffset f = Run(m, Ad, true, false, set: x => { x.FallbackToFinerCell = true; x.BandTolerance = 0.2 * plain.BandDeviation; });
            Assert.True(f.FinerCellUsed);
            Assert.True(f.OffsetPointsChecked > 3 * plain.OffsetPointsChecked);      // about one per (finer) cell
            MeshOffset c = Run(m, -Ad, true, false, set: x => { x.AllowCoarserCell = true; x.MaxGridNodes = 100000; x.MaxStoredNodes = 20000; });
            Assert.True(c.CoarserCellUsed);
            Assert.True(c.OffsetPointsChecked > 0);
        }

        // the result is within the band and only lacks the sheet (the repair is off): half the cell finds it. Before, the finer cell was tried only for triangles off the band
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FinerCell_IsTriedWhereOnlySurfaceIsMissing(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = BlockWithPlate(0.6), m = Invariance.Transformed(plain, s);
            Action<MeshOffset> on = x => x.FallbackToFinerCell = true;
            MeshOffset off = Run(m, -Ad * s.Scale, true, false), o = Run(m, -Ad * s.Scale, true, false, set: on), serial = Run(m, -Ad * s.Scale, true, false, parallel: false, set: on);
            Assert.False(off.BandCertified);
            if (name != "utm" && name != "scale 1e-3") Assert.True(off.UncertifiedTriangles == 0 && !off.SurfaceComplete);     // (there the rounding puts nodes into the sheet, and two triangles are off the band)
            Assert.True(o.FinerCellTried && o.FinerCellUsed);
            AssertClean(o);
            Assert.Equal("", Invariance.Difference(o.Result, serial.Result));
            if (name.StartsWith("scale 2^"))
                Assert.Equal("", Invariance.Difference(Invariance.Transformed(Run(plain, -Ad, true, false, set: on).Result, s), o.Result));
            DMesh3 first = o.Result;
            o.Compute();
            Assert.Equal("", Invariance.Difference(first, o.Result));
        }

        // a sheet that half the cell finds a part of only: the finer result stands in where the farthest missing part is at most half as far, and does not say that it is complete
        [Theory]
        [InlineData(0.2)]
        [InlineData(0.03)]
        public void FinerCell_ThatIsNotCompleteEither_IsKeptWhereMuchLessIsMissing(double w)
        {
            DMesh3 m = Rotated(BlockWithPlate(w), 25);
            MeshOffset off = Run(m, -Ad, true, false), o = Run(m, -Ad, true, false, set: x => x.FallbackToFinerCell = true);
            Assert.True(o.FinerCellTried && o.FinerCellUsed);
            Assert.False(off.SurfaceComplete || o.SurfaceComplete || o.BandCertified);
            Assert.True(o.MissingBound <= 0.5 * off.MissingBound, $"{o.MissingBound} {off.MissingBound}");
            Assert.Equal(0.5 * off.UsedCellSize, o.UsedCellSize, 12);
        }

        // a result within the band and complete that crosses itself (far from the origin) is no certified one either
        [Fact]
        public void FinerCell_IsTriedWhereTheResultCrossesItself()
        {
            DMesh3 input = Invariance.Transformed(MeshOffsetFrameVerdictTests.FuzzerInput(300245, out double d), Similarity.Utm);
            Action<MeshOffset> set = x => { x.RetryAtSuggestedCell = false; x.RelativeCellSize = 0.5; x.MaxAttempts = 1; x.BandTolerance = 0.9 * Math.Abs(d); };
            MeshOffset off = Run(input, d, true, false, set: set), o = Run(input, d, true, false, set: x => { set(x); x.FallbackToFinerCell = true; });
            Assert.True(off.SurfaceComplete && off.UncertifiedTriangles == 0 && !off.SelfIntersectionFree);
            Assert.True(o.FinerCellTried);
            Assert.Equal(o.FinerCellUsed, o.BandCertified);       // (kept only if it is certified)
        }

        // without the check nothing is ever certified: a finer cell cannot help, and is not computed
        [Fact]
        public void FinerCell_IsNotTriedWithoutTheCheck()
        {
            MeshOffset o = Run(BlockWithPlate(0.6), -Ad, false, false, set: x => x.FallbackToFinerCell = true);
            Assert.False(o.BandCertified || o.FinerCellTried);
            // within the band, but it crosses itself: the finer result would not be certified either, so it would always be thrown away
            DMesh3 far = Invariance.Transformed(MeshOffsetFrameVerdictTests.FuzzerInput(300245, out double d), Similarity.Utm);
            o = Run(far, d, false, false, set: x => { x.RetryAtSuggestedCell = false; x.RelativeCellSize = 0.5; x.MaxAttempts = 1; x.BandTolerance = 0.9 * Math.Abs(d); x.FallbackToFinerCell = true; });
            Assert.False(o.SelfIntersectionFree || o.UncertifiedTriangles > 0 || o.FinerCellTried);
        }

        static DMesh3 Rotated(DMesh3 m, double angle)
        {
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle));
            return m;
        }

        // the sheet is back at half the cell, but a few triangles have a larger band deviation than before: the round is repeated with their cells among the finer ones, which
        // certifies the whole result
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ARoundWithAWorseBand_IsRepeated_WithTheCellsOfItsUncertifiedTriangles(bool part)
        {
            DMesh3 m = Rotated(new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2), Box(1, 0.3, Z0, 3, 1.8, Z0 + 2 * Ad + 0.6 * H), ExactMeshBoolean.Operations.Union) is var u && u.Compute() ? u.Result : null, 50);
            Action<MeshOffset> set = x => { x.BandTolerance = 0.09 * Ad; x.LocalRefinement = part; };
            MeshOffset check = Run(m, -Ad, true, false, set: set), o = Run(m, -Ad, true, true, set: set);
            Assert.False(check.BandCertified);
            Assert.True(check.MissingPoints > 100);
            Assert.Equal(2, o.MissingRefineFactor);
            Assert.Equal(0, o.MissingPoints);
            Assert.True(o.SurfaceComplete);
            Assert.Equal("", o.RefineRejectReason);
            AssertClean(o);
            var first = TriangleSet(o.Result);
            Assert.True(o.Compute());
            Assert.Equal(first, TriangleSet(o.Result));
            Assert.Equal("", Invariance.Difference(o.Result, Run(m, -Ad, true, true, parallel: false, set: set).Result));
        }

        [Fact]
        public void ARepeatedRound_IsScaleInvariant()
        {
            DMesh3 m = Rotated(new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2), Box(1, 0.3, Z0, 3, 1.8, Z0 + 2 * Ad + 0.6 * H), ExactMeshBoolean.Operations.Union) is var u && u.Compute() ? u.Result : null, 50);
            MeshOffset at1 = Run(m, -Ad, true, true, set: x => x.BandTolerance = 0.09 * Ad);
            Assert.True(at1.SurfaceComplete && at1.BandCertified);
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                MeshOffset o = Run(Invariance.Transformed(m, s), s.ApplyLength(-Ad), true, true, set: x => x.BandTolerance = s.ApplyLength(0.09 * Ad));
                Assert.True(o.SurfaceComplete && o.BandCertified, s.Name);
                Assert.Equal(at1.MissingRefineFactor, o.MissingRefineFactor);
                Assert.Equal("", Invariance.Difference(at1.Result, Invariance.MappedBack(o.Result, s)));
            }
        }

        static DMesh3 BoxWithSheetGap(int degrees, double w, double length, double width) => Rotated(new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2),
            Box(1, 0.3, 0.8, length, width, 0.8 + 2 * Ad + w * H), ExactMeshBoolean.Operations.Union) is var u && u.Compute() ? u.Result : null, degrees);

        // with the cells of the uncertified triangles alone the repeated round stays as uncertified as before; with those around them it is kept, and the surface is complete
        [Fact]
        public void ARepeatedRound_NeedsTheCellsAroundTheUncertifiedOnes()
        {
            MeshOffset o = Run(BoxWithSheetGap(112, 0.6, 2.6, 1.2), -Ad, true, true, set: x => { x.BandTolerance = 0.06 * Ad; x.GradedRounds = false; });
            Assert.True(o.SurfaceComplete);
            Assert.Equal(8, o.MissingRefineFactor);
            Assert.True(o.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        // a long triangular prism along z with a box at its lower end, which leaves a sheet thinner than a cell there
        static DMesh3 PrismWithBox(double angle, double a, double b, double turn, Vector3d lo, Vector3d hi)
        {
            double r = angle * MathUtil.Deg2Rad;
            var p = new DMesh3();
            foreach (double z in new[] { 0.0, 4.0 }) {
                p.AppendVertex(new Vector3d(0, 0, z)); p.AppendVertex(new Vector3d(a, 0, z)); p.AppendVertex(new Vector3d(b * Math.Cos(r), b * Math.Sin(r), z));
            }
            p.AppendTriangle(0, 2, 1); p.AppendTriangle(3, 4, 5);
            for (int i = 0; i < 3; ++i) { int j = (i + 1) % 3; p.AppendTriangle(i, j, 3 + j); p.AppendTriangle(i, 3 + j, 3 + i); }
            var u = new ExactMeshBoolean(p, Box(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            MeshTransforms.Rotate(u.Result, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, turn));
            return u.Result;
        }
        static DMesh3 LongEdge(int shape) => shape == 0 ? PrismWithBox(74, 1.28, 1.2, 163, new Vector3d(0.345, 0.0725, -0.6), new Vector3d(0.7711, 0.771, 0.393))
            : PrismWithBox(73.3, 1.358, 1.08, 143, new Vector3d(0.112, -0.193, -0.6), new Vector3d(0.7016, 0.3805, 0.151));

        // the finer cells end on an edge that looks the same all along z, where the border leaves the same uncertified triangles wherever it is: a repeat with one more row of cells
        // changes nothing. The cells along the edge up to its end do
        [Theory]
        [InlineData(0, 2)] [InlineData(1, 4)]
        public void ABorderOnALongEdge_IsMovedToItsEnd(int shape, int factor)
        {
            DMesh3 m = LongEdge(shape);
            Action<MeshOffset> cell = x => x.CellSize = 0.125;
            Assert.False(Run(m, -0.25, true, false, set: cell).SurfaceComplete);
            MeshOffset o = Run(m, -0.25, true, true, set: cell);
            Assert.True(o.SurfaceComplete, o.RefineRejectReason);
            Assert.Equal(factor, o.MissingRefineFactor);
            AssertClean(o);
            Assert.Equal("", Invariance.Difference(o.Result, Run(m, -0.25, true, true, parallel: false, set: cell).Result));
            var first = TriangleSet(o.Result);
            Assert.True(o.Compute());
            Assert.Equal(first, TriangleSet(o.Result));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ABorderOnALongEdge_IsMovedToItsEnd_AtEveryPosition(string name)
        {
            DMesh3 m = LongEdge(0);
            Similarity s = Similarity.ByName(name);
            MeshOffset at1 = Run(m, -0.25, true, true, set: x => x.CellSize = 0.125);
            MeshOffset o = Run(Invariance.Transformed(m, s), -0.25 * s.Scale, true, true, set: x => x.CellSize = 0.125 * s.Scale);
            Assert.True(o.SurfaceComplete && o.BandDeviation <= 0.0625 * s.Scale, $"{o.RefineRejectReason} {o.SurfaceComplete} {o.BandDeviation}");
            // (at 5e9 times its size from the origin the rounding on the way back makes triangles degenerate or cross: no certificate then)
            Assert.Equal(o.SelfIntersectionFree, o.BandCertified);
            Assert.Equal(o.SelfIntersectionFree, MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) == "");
            Assert.True(o.SelfIntersectionFree || name == "rotated, scale 1e-3, utm", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true));
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) Assert.Equal("", Invariance.Difference(at1.Result, Invariance.MappedBack(o.Result, s)));
        }

        // the cells of a rejected round: the same number and deviation twice means that the bad ones only moved, and the way they went is followed to the end of the grid, once
        [Fact]
        public void RejectedCells_FollowTheWayOfABorderThatChangesNothing()
        {
            Func<MeshOffset.RejectedCells, int, double, Vector3i[], (bool, List<Vector3i>)> add = (r, unc, dev, cells) => { var bad = cells.ToList(); bool again = r.Add(bad, 2, unc, dev); return (again, bad); };
            foreach (int sign in new[] { 1, -1 })
                for (int axis = 0; axis < 3; ++axis)
                    foreach (var (unc, dev, follows) in new[] { (5, 0.5, true), (4, 0.5, false), (5, 0.4999, false), (5, 0.5 + 1e-9, true) }) {
                        var end = new Vector3i(40, 41, 42);
                        var cells = new MeshOffset.RejectedCells(end);
                        Vector3i c = new Vector3i(20, 20, 20), far = c;
                        Assert.True(add(cells, 5, 0.5, new[] { c }).Item1);
                        c[axis] += 2 * sign;
                        var (again, all) = add(cells, unc, dev, new[] { c });
                        Assert.True(again);
                        far[axis] = sign > 0 ? end[axis] : 0;
                        Assert.Equal(follows, all.Contains(far));
                        for (Vector3i on = c; follows && on[axis] >= 0 && on[axis] <= end[axis]; on[axis] += sign) Assert.Contains(on, all);
                        Assert.True(all.All(v => v.x >= 0 && v.y >= 0 && v.z >= 0 && v[axis] <= end[axis] + 2));
                        // (elsewhere, so that there are new cells: the same number and deviation after the way was followed is the end of the repeats)
                        c[(axis + 1) % 3] = 90;
                        Assert.Equal(!follows, add(cells, 5, 0.5, new[] { c }).Item1);
                    }
        }

        [Fact]
        public void RejectedCells_FollowTheLastStep_AgainAtTheNextFactor_AndDropAWayThatDidNotHelp()
        {
            var end = new Vector3i(60, 60, 60);
            var cells = new MeshOffset.RejectedCells(end);
            Func<int, int, Vector3i, (bool, List<Vector3i>)> add = (F, unc, c) => { var bad = new List<Vector3i> { c }; bool again = cells.Add(bad, F, unc, 0.5); return (again, bad); };
            // a turn: the way of the last step (y) counts, not that from the first cell
            add(2, 6, new Vector3i(20, 20, 20));
            add(2, 5, new Vector3i(22, 20, 20));
            var (again, all) = add(2, 5, new Vector3i(22, 22, 20));
            Assert.True(again);
            Assert.Contains(new Vector3i(22, 60, 20), all);
            Assert.DoesNotContain(new Vector3i(40, 38, 20), all);
            // no help: the way's cells are dropped, those of the bad triangles stay
            var (stopped, left) = add(2, 5, new Vector3i(22, 24, 20));
            Assert.False(stopped);
            Assert.DoesNotContain(new Vector3i(22, 60, 20), left);
            foreach (var c in new[] { new Vector3i(20, 20, 20), new Vector3i(22, 22, 20), new Vector3i(22, 24, 20) }) Assert.Contains(c, left);
            Assert.Equal(left.Count, left.Distinct().Count());
            // the next factor starts anew, and a dropped cell can come back
            add(4, 5, new Vector3i(22, 30, 20));
            var (more, next) = add(4, 5, new Vector3i(22, 32, 20));
            Assert.True(more);
            Assert.Contains(new Vector3i(22, 60, 20), next);
        }

        // a round that gets on (each time another number of triangles) is repeated: at the finest factor, after which nothing else needs the rest of the work limit, more often
        [Theory]
        [InlineData(2, 3)] [InlineData(4, 3)] [InlineData(8, 8)]
        public void RejectedCells_AtTheFinestFactor_AreRepeatedMoreOften(int F, int repeats)
        {
            var cells = new MeshOffset.RejectedCells(new Vector3i(1000, 1000, 1000));
            int count = 0;
            while (cells.Add(new List<Vector3i> { new Vector3i(10, 10 * count + 10, 10) }, F, 100 - count, 0.5)) ++count;
            Assert.Equal(repeats, count);
        }

        [Fact]
        public void RejectedCells_TheWayHasALimit()
        {
            var cells = new MeshOffset.RejectedCells(new Vector3i(1000, 1000, 1000));
            var first = Enumerable.Range(0, 2000).Select(i => new Vector3i(500, 4 * (i % 50), 4 * (i / 50))).ToList();
            var bad = first.ToList();
            Assert.True(cells.Add(bad, 2, 9, 0.5));
            bad = first.Select(c => new Vector3i(c.x + 3, c.y, c.z)).ToList();
            Assert.True(cells.Add(bad, 2, 9, 0.5));
            Assert.InRange(bad.Count, MeshOffset.RejectedCells.MaxWayCells, MeshOffset.RejectedCells.MaxWayCells + 2 * 27 * first.Count + 27);
        }

        // the finer contour has one flat triangle (the second box, far off, makes the limit larger): before, it rejected the round, and the surface stayed incomplete
        [Theory]
        [InlineData(67, 0.3, 2.8, true)]
        [InlineData(18, 0.15, 2.9, true)]
        [InlineData(159, 0.3, 2.7, false)]
        [InlineData(11, 0.1, 2.9, false)]
        public void AFlatTriangleOfTheFinerContour_DoesNotRejectTheRound(int degrees, double w, double length, bool part)
        {
            DMesh3 m = BoxWithSheetGap(degrees, w, length, 1.2);
            MeshEditor.Append(m, Box(40, 0, 0, 41, 1, 1));
            MeshOffset o = Run(m, -Ad, true, true, set: x => x.LocalRefinement = part);
            Assert.True(o.SurfaceComplete && o.BandCertified, o.RefineRejectReason);
            AssertClean(o);
        }

        // a box with one more vertex on an edge at the distance eps from its end: two triangles with the short edge between both. Far off a small box, so that the
        // diagonal of the mesh is about 1e4 and triangles of an area below 2e-4 count as flat
        static DMesh3 BoxWithShortEdge(double eps, out int corner, out int near)
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1);
            corner = m.VertexIndices().First(v => m.GetVertex(v) == new Vector3d(1, 1, 1));
            int other = m.VertexIndices().First(v => m.GetVertex(v) == new Vector3d(1, 1, 0));
            DMesh3.EdgeSplitInfo info;
            Assert.Equal(MeshResult.Ok, m.SplitEdge(m.FindEdge(corner, other), out info));
            near = info.vNew;
            m.SetVertex(near, new Vector3d(1, 1, 1 - eps));
            MeshEditor.Append(m, Box(1e4, 0, 0, 1e4 + 1, 1, 1));
            return m;
        }

        [Fact]
        public void AFlatTriangle_IsCollapsed()
        {
            DMesh3 m = BoxWithShortEdge(1e-4, out int corner, out int near);
            int n = m.TriangleCount;
            Assert.True(MeshOffset.collapse_flat(m, 0) > 0);
            Assert.Equal(n - 2, m.TriangleCount);
            Assert.True(m.IsVertex(corner) != m.IsVertex(near));
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void NoFlatTriangle_NothingIsCollapsed()
        {
            DMesh3 m = BoxWithShortEdge(1e-2, out _, out _), before = new DMesh3(m);
            Assert.Equal(0, MeshOffset.collapse_flat(m, 0));
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // triangles from before the join stay as they are: with one of them at each end of the short edge nothing is collapsed
        [Fact]
        public void AFlatTriangle_WithOlderTrianglesAround_Stays()
        {
            DMesh3 m = BoxWithShortEdge(1e-4, out int corner, out int near);
            int from = 1 + Math.Max(m.VtxTrianglesItr(corner).Min(), m.VtxTrianglesItr(near).Min());
            DMesh3 before = new DMesh3(m);
            Assert.Equal(0, MeshOffset.collapse_flat(m, from));
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // random clusters of vertices at short edges, next to each other and to a second part: a collapse leaves the mesh closed and free of crossings, and every one takes a flat
        // triangle away without a new one
        [Fact]
        public void FlatTriangles_InRandomClusters_CollapseCleanly()
        {
            var r = new Random(7);
            int tried = 0, all = 0, left = 0;
            for (int n = 0; n < 1500; ++n) {
                DMesh3 m = Box(0, 0, 0, 1, 1, 1);
                double eps = Math.Pow(10, -1.5 - 2.5 * r.NextDouble());
                var close = new List<int> { m.VertexIndices().First(v => m.GetVertex(v) == new Vector3d(1, 1, 1)) };
                for (int k = 0; k < 5; ++k) {
                    int v = close[r.Next(close.Count)];
                    int[] edges = m.VtxEdgesItr(v).ToArray();
                    DMesh3.EdgeSplitInfo info;
                    Assert.Equal(MeshResult.Ok, m.SplitEdge(edges[r.Next(edges.Length)], out info));
                    Vector3d along = m.GetVertex(info.vNew) - m.GetVertex(v);
                    along *= Math.Min(1, eps * (0.2 + r.NextDouble()) / along.Length);
                    m.SetVertex(info.vNew, m.GetVertex(v) + along + 0.3 * along.Length * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                    close.Add(info.vNew);
                }
                Vector3d c = new Vector3d(1, 1, 1) + eps * new Vector3d(r.NextDouble() - 0.7, r.NextDouble() - 0.7, r.NextDouble() - 0.7);
                double e = 0.05 * eps;
                MeshEditor.Append(m, Box(c.x - e, c.y - e, c.z - e, c.x + e, c.y + e, c.z + e));
                if (MeshRepairMetrics.HasSelfIntersections(m)) continue;
                ++tried;
                MeshEditor.Append(m, Box(1e4, 0, 0, 1e4 + 1, 1, 1));
                double floor = 2e-12 * m.GetBounds().DiagonalLength * m.GetBounds().DiagonalLength;
                Func<int> flat = () => m.TriangleIndices().Count(t => m.GetTriArea(t) < floor);
                int before = flat(), collapsed = MeshOffset.collapse_flat(m, 0);
                all += collapsed;
                left += flat();
                Assert.True(flat() <= before - collapsed, $"case {n}");
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m), $"case {n}");
                Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly), $"case {n}");
            }
            // (1253, 9513 and 5014; 5091 are left without a second try for the triangles around a collapse, 5103 with the shortest edge only; 9668 collapses if one may leave as many)
            Assert.True(tried > 1000 && all < 9600 && left < 5050, $"{tried} meshes, {all} collapses, {left} flat left");
        }

        // a collapse has to see the triangles that earlier ones moved, not only where they were: 5 of 49,383 larger clusters (9 or 17 splits) cross themselves without it, this is one
        // of them (case 459 of its seed; the ones before only advance the random numbers)
        [Fact]
        public void AFlatTriangle_BesideOneMovedBefore_CollapsesCleanly()
        {
            var r = new Random(1013);
            DMesh3 m = null;
            for (int n = 0; n < 460; ++n) {
                m = Box(0, 0, 0, 1, 1, 1);
                double eps = Math.Pow(10, -1.5 - 2.5 * r.NextDouble());
                var close = new List<int> { m.VertexIndices().First(v => m.GetVertex(v) == new Vector3d(1, 1, 1)) };
                for (int k = 0; k < 9; ++k) {
                    int v = close[r.Next(close.Count)];
                    int[] edges = m.VtxEdgesItr(v).ToArray();
                    DMesh3.EdgeSplitInfo info;
                    if (m.SplitEdge(edges[r.Next(edges.Length)], out info) != MeshResult.Ok) continue;
                    Vector3d along = m.GetVertex(info.vNew) - m.GetVertex(v);
                    if (!(along.Length > 0)) continue;
                    along *= Math.Min(1, eps * (0.2 + r.NextDouble()) / along.Length);
                    m.SetVertex(info.vNew, m.GetVertex(v) + along + 0.3 * along.Length * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                    close.Add(info.vNew);
                }
            }
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            MeshEditor.Append(m, Box(1e4, 0, 0, 1e4 + 1, 1, 1));
            Assert.True(MeshOffset.collapse_flat(m, 0) > 1);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        internal static DMesh3 FarBlockWithPlate(int seed)
        {
            var r = new Random(seed);
            double thick = 0.5 + 0.0625 * (0.05 + 0.8 * r.NextDouble());
            var u = new ExactMeshBoolean(Box(0, 0, 0, 1.2, 1.2, 1.2), Box(1, 0.1, 0.3, 1.7, 1, 0.3 + thick), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            DMesh3 m = u.Result;
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized, 60 * r.NextDouble()));
            MeshTransforms.Translate(m, new Vector3d(3e7 * (1 + r.NextDouble()), 5e7 * (1 + r.NextDouble()), 100 * r.NextDouble()));
            return m;
        }

        // Far from the origin the finer cells can cross after the way back on every grid, where a later grid is free without them (the second in 1890, the third in 1509, after
        // the two attempts with finer cells): the repair must not make the result worse than with the option off
        [Theory]
        [InlineData(1890, 2, false)] [InlineData(1509, 3, false)] [InlineData(1890, 2, true)] [InlineData(1509, 3, true)]
        public void FarFromTheOrigin_TheRepairLeavesTheResultFreeOfCrossings(int seed, int freeGrid, bool steps)
        {
            DMesh3 m = FarBlockWithPlate(seed);
            MeshOffset off = Run(new DMesh3(m), -0.25, true, false, set: o => o.CellSize = 0.125), on = Run(m, -0.25, true, true, set: o => { o.CellSize = 0.125; o.GradedRounds = steps; });
            Assert.True(off.SelfIntersectionFree && off.Attempts == freeGrid && !off.SurfaceComplete);
            Assert.True(on.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, true) ?? "");
            Assert.InRange(on.Attempts, steps ? 1 : 2, 2);       // (with finer cells)
        }

        // the result without the finer cells says of itself what the run with the option off says, also when computed again on the same instance.
        // 1507 and 357: from the attempt with finer cells; 251: from a later grid
        [Theory]
        [InlineData(1507)] [InlineData(357)] [InlineData(251)]
        public void FarFromTheOrigin_TheResultWithoutFinerCells_ReportsWhatIsMissing(int seed)
        {
            DMesh3 m = FarBlockWithPlate(seed);
            MeshOffset off = Run(new DMesh3(m), -0.25, true, false, set: o => o.CellSize = 0.125), on = Run(m, -0.25, true, true, set: o => { o.CellSize = 0.125; o.MaxAttempts = seed == 251 ? 4 : 1; });
            for (int round = 0; round < 2; ++round) {
                Assert.Equal("self-intersecting", on.RefineRejectReason);
                Assert.Equal(1, on.MissingRefineFactor);
                Assert.True(on.Result.IsSameMesh(off.Result, true));
                Assert.Equal((off.SurfaceComplete, off.BandCertified, off.MissingBound, off.MissingPoints, off.BandDeviation, off.UncertifiedTriangles, off.MissingThinPoints, off.MissingThinDistance),
                    (on.SurfaceComplete, on.BandCertified, on.MissingBound, on.MissingPoints, on.BandDeviation, on.UncertifiedTriangles, on.MissingThinPoints, on.MissingThinDistance));
                on.Compute();
            }
            Assert.False(off.SurfaceComplete);
            Assert.True(off.MissingThinPoints > 0 && off.MissingThinDistance > 0, $"thin {off.MissingThinPoints}");
        }

        // Far from the origin a time limit can end in any attempt: a Success is always free of crossings, and where the limit was enough for the run with the option off there is
        // a result. 1507: the first grid is free without the finer cells only; 884: not even that, the second grid is
        [Theory]
        [InlineData(1507, true, false)] [InlineData(884, false, false)] [InlineData(1507, true, true)] [InlineData(884, false, true)]
        public void FarFromTheOrigin_ACancelNeverGivesAResultWithCrossings(int seed, bool firstIsFree, bool steps)
        {
            DMesh3 m = FarBlockWithPlate(seed);
            Func<bool, long, (MeshOffset, long)> run = (refine, stop) => {
                long polls = 0;
                var o = new MeshOffset(new DMesh3(m), -0.25) { FallbackToFinerCell = false, CellSize = 0.125, UseParallel = false, RefineMissingSurface = refine, GradedRounds = steps };
                o.CancelF = () => ++polls > stop;
                o.Compute();
                return (o, polls);
            };
            var (on, all) = run(true, long.MaxValue);
            var (off, before) = run(false, long.MaxValue);
            Assert.True((on.Attempts == 2 || (steps && on.Attempts == 1)) && on.SelfIntersectionFree && off.SelfIntersectionFree && off.Attempts == (firstIsFree ? 1 : 2));
            int cut = 0;
            for (long stop = before; stop < all; stop += Math.Max(1, (all - before) / (steps ? 6 : 12))) {
                MeshOffset o = run(true, stop).Item1;
                if (o.ResultStatus == MeshOffset.Status.Success || o.ResultStatus == MeshOffset.Status.LargePartMissing) {
                    Assert.True(o.SelfIntersectionFree, $"{stop} of {all}");
                    if (o.RefineRejectReason == "cancelled") ++cut;
                } else {
                    Assert.True(!firstIsFree && o.ResultStatus == MeshOffset.Status.Cancelled && o.Result == null, $"{stop} of {all}: {o.ResultStatus}");
                }
            }
            // (884 with the steps: the first grid itself gets free, at its end, so a limit before that ends in Cancelled)
            Assert.True(cut > (steps ? 1 : 3) || (steps && !firstIsFree && on.Attempts == 1), $"{cut} results, {on.Attempts} attempts");
        }

        // a time limit that ends during the repair gives the result reached so far, not Cancelled: a caller that had enough time without the repair still gets a result
        [Fact]
        public void ACancelDuringTheRepair_GivesTheResultSoFar()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset off = Run(new DMesh3(m), -Ad, true, false), on = Run(new DMesh3(m), -Ad, true, true);
            Assert.True(on.SurfaceComplete && !off.SurfaceComplete);
            int partial = 0;
            foreach (int calls in new[] { 1, 2, 4, 8, 16, 32, 64, 128 }) {
                int seen = 0;
                MeshOffset o = Run(new DMesh3(m), -Ad, true, true, false, x => x.CancelF = () => x.PhaseMilliseconds.ContainsKey("missing") && ++seen >= calls);
                if (o.RefineRejectReason == "cancelled") ++partial;
                Assert.True(o.SelfIntersectionFree && o.Result.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, true) ?? "");
                if (o.MissingRefineFactor == 1) {
                    Assert.False(o.SurfaceComplete || o.BandCertified);
                    Assert.True(o.Result.IsSameMesh(off.Result, true));
                    Assert.Equal(off.MissingBound, o.MissingBound);
                }
            }
            Assert.True(partial > 2, $"{partial}");
            // before the repair starts it is still Cancelled
            var early = new MeshOffset(new DMesh3(m), -Ad) { CancelF = () => true };
            Assert.False(early.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, early.ResultStatus);
        }

        // a slab about 2 |d| thick with a wavy top: the inset is a wavy sheet around zero thickness
        static DMesh3 WavySlab(double h, int nx = 9, int ny = 5)
        {
            var m = new DMesh3();
            Func<int, int, int, int> id = (i, j, k) => k * (nx + 1) * (ny + 1) + j * (nx + 1) + i;
            for (int k = 0; k < 2; ++k) for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) {
                double x = 3.0 * i / nx, y = 1.8 * j / ny;
                m.AppendVertex(new Vector3d(x, y, k == 0 ? 0 : 0.5 + 0.3 * h * Math.Sin(4 * x) * Math.Cos(5 * y)));
            }
            Action<int, int, int, int> quad = (a, b, c, e) => { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, e); };
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                quad(id(i, j, 0), id(i, j + 1, 0), id(i + 1, j + 1, 0), id(i + 1, j, 0));
                quad(id(i, j, 1), id(i + 1, j, 1), id(i + 1, j + 1, 1), id(i, j + 1, 1));
            }
            for (int i = 0; i < nx; ++i) { quad(id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 0, 1), id(i, 0, 1)); quad(id(i + 1, ny, 0), id(i, ny, 0), id(i, ny, 1), id(i + 1, ny, 1)); }
            for (int j = 0; j < ny; ++j) { quad(id(0, j + 1, 0), id(0, j, 0), id(0, j, 1), id(0, j + 1, 1)); quad(id(nx, j, 0), id(nx, j + 1, 0), id(nx, j + 1, 1), id(nx, j, 1)); }
            return m;
        }

        // Where the two sides of a sheet are nearly parallel, the patches at its rim are settled by the corners of the patch. By their radius alone they are split down to
        // the smallest ones: millions, and 20 minutes on a finer grid. What the cover finds is right: points of the sheet are within the bound
        [Fact]
        public void AWavySheetOfNoThickness_NeedsFewPatches()
        {
            const double h = 0.0625;
            DMesh3 m = WavySlab(h);
            var tree = new DMeshAABBTree3(m, true);
            // the points of the sheet over the flat lower side with a part of depth behind
            var r = new Random(3);
            var sheet = new List<Vector3d>();
            for (int i = 0; i < 100000; ++i) {
                var y = new Vector3d(3 * r.NextDouble(), 1.8 * r.NextDouble(), 0.25);
                if (Math.Sqrt(tree_distance2(tree, y)) >= 0.25 * (1 - 1e-9) && Math.Sqrt(tree_distance2(tree, y + 0.02 * h * Vector3d.AxisZ)) >= 0.25 + 0.01 * h) sheet.Add(y);
            }
            Assert.True(sheet.Count > 5000, $"{sheet.Count} points");
            // (results that hold next to nothing, in several places: the farthest point of the sheet is at another part of its rim for each)
            for (int k = 0; k < 6; ++k) {
                double x0 = 0.4 + 0.42 * k, y0 = 0.3 + 0.37 * (k % 4);
                DMesh3 far = Box(x0, y0, 0.24, x0 + 0.1, y0 + 0.1, 0.26);
                MeshOffset.Cover c = MeshOffset.cover_offset(m, tree, far, -0.25, h, 0.12 * h, true, () => false);
                Assert.True(c.Missing.Count > 100, $"{c.Missing.Count} missing");
                Assert.True(c.Patches < 300000, $"{c.Patches} patches");
                var farTree = new DMeshAABBTree3(far, true);
                double away = sheet.Max(y => Math.Sqrt(tree_distance2(farTree, y)));
                Assert.True(away <= c.Bound, $"{k}: {away / h} cells, bound {c.Bound / h}");
            }
        }

        // the triangle of the input found last answers many of the searches: the cover is the same, bit for bit, as with a search for every patch
        [Theory]
        [InlineData(-1.0, false)] [InlineData(-1.0, true)] [InlineData(1.0, false)] [InlineData(0.99951, true)]
        public void TheTriangleFoundLast_DoesNotChangeTheCover(double d, bool parallel)
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 8, 8, 8), Box(7, 3, 3, 13, 5.001, 5.001), ExactMeshBoolean.Operations.Union) { SafeRounding = true };
            Assert.True(u.Compute());
            var tree = new DMeshAABBTree3(u.Result, true);
            DMesh3 result = d < 0 ? Box(1, 1, 1, 7, 7, 7) : Box(-1, -1, -1, 9, 9, 9);
            MeshOffset.Cover with = MeshOffset.cover_offset(u.Result, tree, result, d, 0.3, 0.15, parallel, () => false);
            MeshOffset.Cover without;
            MeshOffset.NoNearestHintForTests = true;
            try { without = MeshOffset.cover_offset(u.Result, tree, result, d, 0.3, 0.15, parallel, () => false); }
            finally { MeshOffset.NoNearestHintForTests = false; }

            Assert.True(with.HintHits > 100, $"{with.HintHits} searches answered");
            Assert.Equal(0, without.HintHits);
            Assert.True(without.Missing.Count > 0);
            Assert.Equal(without.Missing, with.Missing);
            Assert.Equal(without.Open, with.Open);
            Assert.Equal(without.Thin.Select(t => (t.At, t.Radius)), with.Thin.Select(t => (t.At, t.Radius)));
            Assert.Equal(without.Bound, with.Bound);
            Assert.Equal(without.Largest, with.Largest);
            Assert.Equal((without.Patches, without.ThinPatches, without.CappedBlocks), (with.Patches, with.ThinPatches, with.CappedBlocks));
        }

        // a patch (flat, an arc swept along an edge, a cap at a vertex) is near a triangle only if all of its points are
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)]
        public void APatch_IsNear_OnlyWithAllOfItsPoints(int kind)
        {
            var r = new Random(11 + kind);
            Func<Vector3d> any = () => new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);
            const double ad = 0.4;
            int near = 0, far = 0;
            for (int n = 0; n < 12000; ++n) {
                var m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(any()), m.AppendVertex(any()), m.AppendVertex(any()));
                Vector3d c = any(), e = any().Normalized, f = e.Cross(any()).Normalized, g = e.Cross(f);
                double angle = 0.2 + r.NextDouble(), len = 0.3 * r.NextDouble(), bulge = 0;
                var under = new Vector3d[4]; var dir = new Vector3d[4];
                Func<double, double, Vector3d> at;      // (two parameters in 0 .. 1)
                if (kind == 0) {
                    for (int i = 0; i < 4; ++i) { under[i] = c + ((i & 1) * len) * e + ((i >> 1) * 0.3) * f; dir[i] = g; }
                    at = (s, t) => c + (s * len) * e + (t * 0.3) * f + ad * g;
                } else if (kind == 1) {
                    for (int i = 0; i < 4; ++i) { under[i] = c + ((i & 1) * len) * e; dir[i] = i < 2 ? f : Math.Cos(angle) * f + Math.Sin(angle) * g; }
                    at = (s, t) => c + (s * len) * e + ad * (Math.Cos(t * angle) * f + Math.Sin(t * angle) * g);
                    bulge = MeshOffset.arc_bulge(ad, angle);
                } else {
                    dir[0] = (e + 0.4 * any()).Normalized; dir[1] = (e + 0.4 * any()).Normalized; dir[2] = dir[3] = (e + 0.4 * any()).Normalized;
                    for (int i = 0; i < 4; ++i) under[i] = c;
                    Vector3d mid = (dir[0] + dir[1] + dir[2]).Normalized;
                    bulge = MeshOffset.cap_bulge(ad, dir.Max(q => q.Distance(mid)));
                    at = (s, t) => { if (s + t > 1) { s = 1 - s; t = 1 - t; } return c + ad * (s * dir[0] + t * dir[1] + (1 - s - t) * dir[2]).Normalized; };
                }
                if ((n & 1) == 1) {
                    // (a large face behind, across the middle direction: all of the bulge counts)
                    Vector3d up = kind == 2 ? (dir[0] + dir[1] + dir[2]).Normalized : (dir[0] + dir[3]).Normalized, u, v;
                    Vector3d.MakePerpVectors(ref up, out u, out v);
                    m.SetVertex(0, c - 0.1 * up + 5 * u); m.SetVertex(1, c - 0.1 * up - 3 * u + 4 * v); m.SetVertex(2, c - 0.1 * up - 3 * u - 4 * v);
                }
                double largest = 0;
                for (int i = 0; i <= 6; ++i) for (int k = 0; k <= 6; ++k)
                    largest = Math.Max(largest, Math.Sqrt(MeshQueries.TriDistanceSqr(m, 0, at(i / 6.0, k / 6.0))));
                double dist = largest * (0.98 + 0.04 * r.NextDouble());
                bool said = MeshOffset.hull_near(m, 0, under, dir, ad, bulge, dist);
                Assert.True(!said || largest < dist, $"case {n}: {largest} over {dist}");
                Assert.True(said || largest > (dist - 2 * bulge) * (1 - 1e-12), $"case {n}: near, but not found");
                if (said) ++near; else ++far;
            }
            Assert.True(near > 300 && far > 300, $"{near} near, {far} not");
        }

        // A patch that is near the input at its corners and in its middle, but not everywhere, is not dropped. The input is a block with its top at z = 0, the result is far away
        [Theory]
        [InlineData(0.001, -0.3, 0.9, 0)]        // an arc, highest beside its middle: 0.001 over |d| there
        [InlineData(-5e-6, 0, 0, 1e-5)]          // a flat patch, nearer than |d| by less than its error
        public void ASearch_KeepsAPatch_ThatIsNotNearEverywhere(double up, double t0, double t1, double error)
        {
            const double d = 0.25, h = 0.125;
            DMesh3 block = Box(-1, -1, -1, 1, 1, 0), far = Box(0, 0, 3, 0.1, 0.1, 3.1);
            var search = new MeshOffset.PatchSearch(new DMeshAABBTree3(block, true), new DMeshAABBTree3(far, true), d, h, 0.05 * h, 1000000, () => false);
            var a = new Vector3d(0.013, 0.021, up);
            if (error == 0) search.Edge(a, Vector3d.AxisX, Vector3d.AxisZ, Vector3d.AxisY, 0, 0.02, t0, t1, 0);
            else search.Face(a, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, 0.02, 0, 0.02, 0, 0.02, 0, 0.02, error);
            Assert.True(search.Missing.Count + search.Open.Count > 0 && search.Bound > 2, $"{search.Missing.Count} missing, {search.Open.Count} open, bound {search.Bound}");
        }
        static double tree_distance2(DMeshAABBTree3 tree, Vector3d y) { double sq; tree.FindNearestTriangle(y, out sq); return sq; }

        // The tip of a needle just above a plate: the offset has a small cap there, over the vertex only. The corners of the first patch over the tip are all nearer to the
        // plate than |d|, the middle is not: a patch bulges out of the hull of its corners
        [Fact]
        public void TheCapOverANeedle_IsMissing_WhereTheCornersOfItsPatchAreNot()
        {
            const double d = 0.25, h = 0.125, up = 0.1 * h;
            var cone = new DMesh3();
            int tip = cone.AppendVertex(new Vector3d(0.03, 0.02, up));
            int a = cone.AppendVertex(new Vector3d(0.028, 0.019, -0.1)), b = cone.AppendVertex(new Vector3d(0.032, 0.019, -0.1)), e = cone.AppendVertex(new Vector3d(0.03, 0.023, -0.1));
            cone.AppendTriangle(tip, a, b); cone.AppendTriangle(tip, b, e); cone.AppendTriangle(tip, e, a); cone.AppendTriangle(a, e, b);
            DMesh3 plate = Box(-1, -1, -0.5, 1, 1, 0);
            var u = new ExactMeshBoolean(plate, cone, ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            var of = new MeshOffset(plate, d) { CellSize = h };
            Assert.True(of.Compute());
            for (double turn = 0; turn < 180; turn += 4) {
                DMesh3 m = Rotated(new DMesh3(u.Result), turn), without = Rotated(new DMesh3(of.Result), turn);
                Vector3d top = Rotated(new DMesh3(cone), turn).GetVertex(tip);
                MeshOffset.Cover c = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), without, d, h, 0.05 * h, false, () => false,
                    y => y.Distance(top) < d + h);
                Assert.True(c.Missing.Count > 0 && c.Bound >= up * 0.999, $"{turn}: {c.Missing.Count} missing, bound {c.Bound / h} cells");
            }
        }

        static DMesh3 Cylinder(int slices) => new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 1, Height = 1, Slices = slices, NoSharedVertices = false }.Generate().MakeDMesh();
        static DMesh3 LBlock()
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 1), Box(1, 1, -1, 3, 3, 2), ExactMeshBoolean.Operations.Difference);
            Assert.True(u.Compute());
            return u.Result;
        }

        // The bound holds for every point of the offset surface, whatever mesh is given as the result: random points over the faces, the edges and the vertices of
        // the input that are on the offset surface are within it. The results here are the offset itself, moved, of another distance, and that of a part only
        [Theory]
        [InlineData(0, -1)] [InlineData(0, 1)] [InlineData(1, -1)] [InlineData(1, 1)] [InlineData(2, -1)] [InlineData(2, 1)]
        public void TheBound_HoldsForRandomPointsOfTheOffsetSurface(int shape, int sign)
        {
            DMesh3 m = Rotated(shape == 0 ? BlockWithPlate(0.4) : shape == 1 ? Cylinder(9) : LBlock(), 20);
            double d = sign * Ad;
            var tree = new DMeshAABBTree3(m, true);
            var random = new Random(7);
            var points = new List<Vector3d>();
            var tids = new List<int>(m.TriangleIndices());
            var eids = new List<int>(m.EdgeIndices());
            int faces = 0, edges = 0, vertices = 0;
            for (int i = 0; i < 24000; ++i) {
                int kind = i % 3;
                Vector3d p, n;
                if (kind == 0) {
                    int t = tids[random.Next(tids.Count)];
                    double u = random.NextDouble(), v = random.NextDouble();
                    if (u + v > 1) { u = 1 - u; v = 1 - v; }
                    p = m.GetTriBaryPoint(t, u, v, 1 - u - v); n = sign * m.GetTriNormal(t);
                } else {
                    Index2i ev = m.GetEdgeV(eids[random.Next(eids.Count)]);
                    double t = kind == 1 ? random.NextDouble() : 0;
                    p = (1 - t) * m.GetVertex(ev.a) + t * m.GetVertex(ev.b);
                    n = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                    if (kind == 1) { Vector3d e = (m.GetVertex(ev.b) - m.GetVertex(ev.a)).Normalized; n -= n.Dot(e) * e; }
                    n = n.Normalized;
                }
                Vector3d y = p + Ad * n;
                tree.FindNearestTriangle(y, out double sq);
                tree.FindNearestTriangle(p + (Ad + 0.02 * H) * n, out double deep);
                if (Math.Sqrt(sq) < Ad * (1 - 1e-12) || Math.Sqrt(deep) < Ad + 0.0101 * H || tree.IsInside(y) != d < 0) continue;
                points.Add(y);
                if (kind == 0) ++faces; else if (kind == 1) ++edges; else ++vertices;
            }
            Assert.True(faces > 1000);
            if (sign > 0) Assert.True(edges > 100 && vertices > 100);      // (inward only reflex edges have an arc: none on the cylinder)

            DMesh3 own = Run(m, d, true, false).Result, moved = new DMesh3(own), other = Run(m, 0.9 * d, true, false).Result;
            MeshTransforms.Translate(moved, new Vector3d(0.3 * H, 0.4 * H, -0.2 * H));
            DMesh3 part = Box(-0.5, -0.5, -0.5, 0.5, 0.5, 0.5);
            foreach (DMesh3 result in new[] { own, moved, other, part }) {
                MeshOffset.Cover cover = MeshOffset.cover_offset(m, tree, result, d, H, 0.5 * H, true, () => false);
                var rt = new DMeshAABBTree3(result, true);
                double worst = 0;
                foreach (Vector3d y in points) { rt.FindNearestTriangle(y, out double sq); worst = Math.Max(worst, Math.Sqrt(sq)); }
                Assert.True(worst <= cover.Bound, $"{worst} > {cover.Bound}");
                Assert.True(cover.Bound <= Math.Max(0.5 * H, worst) + H, $"{cover.Bound} against {worst}");       // and it is tight, within a cell
                foreach (Vector3d y in cover.Missing) {
                    tree.FindNearestTriangle(y, out double sq);
                    Assert.InRange(Math.Sqrt(sq), Ad * (1 - 2e-9), Ad * (1 + 2e-9));
                    Assert.Equal(d < 0, tree.IsInside(y));
                }
                if (result == part) Assert.True(cover.Missing.Count > 1000);
            }
        }

        // an offset much smaller than a patch: the centres of the first patches over the box are no points of it, but it lies in their balls
        [Fact]
        public void OffsetSmallerThanAPatch_IsNotOverlooked()
        {
            int k = 0;
            foreach (Vector3d w in new[] { new Vector3d(0.1, 0.11, 0.12), new Vector3d(0.15, 0.09, 0.13), new Vector3d(0.08, 0.17, 0.1), new Vector3d(0.2, 0.12, 0.09) }) {
                DMesh3 m = Rotated(Box(0, 0, 0, 2 * Ad + w.x * H, 2 * Ad + w.y * H, 2 * Ad + w.z * H), 30 * k++), far = Box(5, 5, 5, 6, 6, 6);
                Vector3d middle = m.CachedBounds.Center;
                MeshOffset.Cover cover = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), far, -Ad, H, 0.5 * H, true, () => false);
                new DMeshAABBTree3(far, true).FindNearestTriangle(middle, out double sq);
                Assert.True(cover.Missing.Count > 0);
                Assert.InRange(cover.Bound, Math.Sqrt(sq), Math.Sqrt(sq) + H);
            }
        }

        // needles and slits of no width in the triangulation do not break the cover: the same solid with an extra, degenerate, strip of triangles
        [Fact]
        public void NeedleTriangles_AreCovered()
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2);
            int e = m.EdgeIndices().First(i => m.GetEdgeV(i) is var v && m.GetVertex(v.a).Distance(m.GetVertex(v.b)) > 2.5);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo split, 0.5));
            Assert.Equal(MeshResult.Ok, m.SplitEdge(m.FindEdge(split.vNew, m.GetEdgeV(split.eNewBN).a == split.vNew ? m.GetEdgeV(split.eNewBN).b : m.GetEdgeV(split.eNewBN).a), out DMesh3.EdgeSplitInfo s2, 1e-13));
            foreach (double d in new[] { -Ad, Ad }) {
                MeshOffset o = Run(m, d, true, false);
                Assert.True(o.SurfaceComplete);
                Assert.True(o.BandCertified);
                Assert.Equal(0, o.MissingPoints);
            }
        }

        // a box whose top has one more vertex, w beside its diagonal: a triangle of height about w. Its normal is known only to about 1e-15 / w, and splitting patches
        // does not make that error smaller: the splitting has to end all the same (#2623)
        [Theory]
        [InlineData(1e-13)]
        [InlineData(5e-13)]
        [InlineData(1.2e-12)]
        [InlineData(1e-11)]
        [InlineData(1e-10)]
        [InlineData(1e-9)]
        [InlineData(1e-6)]
        public void VeryThinTriangle_IsCovered(double w)
        {
            Func<double, DMesh3> boxTo = (zTop) => {
                var v = new List<Vector3d>();
                for (int i = 0; i < 8; ++i) v.Add(new Vector3d((i & 1) != 0 ? 1 : 0, (i & 2) != 0 ? 1 : 0, (i & 4) != 0 ? zTop : 0));
                v.Add(new Vector3d(0.5 + w, 0.5 - w, zTop));
                var m = DMesh3Builder.Build<Vector3d, Index3i, Vector3d>(v, new[] {
                    new Index3i(0, 3, 1), new Index3i(0, 2, 3), new Index3i(0, 1, 5), new Index3i(0, 5, 4), new Index3i(2, 7, 3), new Index3i(2, 6, 7),
                    new Index3i(0, 4, 6), new Index3i(0, 6, 2), new Index3i(1, 3, 7), new Index3i(1, 7, 5),
                    new Index3i(4, 7, 6), new Index3i(4, 5, 8), new Index3i(5, 7, 8), new Index3i(7, 4, 8) });
                Assert.True(m.IsClosed());
                return m;
            };
            foreach (double d in new[] { -0.1, 0.1 }) {
                MeshOffset o = Run(boxTo(1), d, true, false);
                Assert.True(o.SurfaceComplete);
                Assert.True(o.BandCertified);
            }
            // and with missing surface: a plate that keeps a sheet of 0.14 d, beside a box
            DMesh3 plate = boxTo(0.107);
            MeshEditor.Append(plate, Box(1.5, 0, 0, 1.8, 0.3, 0.3));
            MeshOffset sheet = Run(plate, -0.05, true, false);
            Assert.False(sheet.SurfaceComplete);
            Assert.False(sheet.BandCertified);
            Assert.True(sheet.MissingBound > 0.3);
            Assert.True(sheet.MissingPoints > 0);
        }

        // the number of patches grows with 1 / tolerance^2: each block has a limit, and what it does not prove enters the bound
        [Fact]
        public void TinyTolerance_StopsAtTheLimit_WithAValidBound()
        {
            const double S = 0.625;
            DMesh3 m = Box(0, 0, 0, S, S, S);
            using var old = new BallsOnly();      // (asked for whole patches, the check needs far fewer: MeshOffsetWholePatchTests)
            MeshOffset o = Run(m, -Ad, true, false, set: x => x.BandTolerance = 1e-4 * Ad);
            Assert.False(o.SurfaceComplete);
            Assert.False(o.BandCertified);
            Assert.InRange(o.OffsetPointsChecked, 1000000, 8000000);
            Assert.InRange(o.OpenPatches, 1, 100000);
            var rt = new DMeshAABBTree3(o.Result, true);
            foreach (Vector3d corner in new[] { new Vector3d(Ad, Ad, Ad), new Vector3d(S - Ad, S - Ad, S - Ad), new Vector3d(Ad, 0.5 * S, S - Ad) }) {
                rt.FindNearestTriangle(corner, out double sq);
                Assert.True(Math.Sqrt(sq) <= o.MissingBound);
            }
            Assert.True(o.MissingBound < 0.2 * H);
            Assert.Equal(o.OffsetPointsChecked, Run(m, -Ad, true, false, parallel: false, set: x => x.BandTolerance = 1e-4 * Ad).OffsetPointsChecked);
        }

        // what the limit leaves open is known only by its centre: its radius is in the bound. The exact inner box with a hole much smaller than the patches after the limit
        [Theory]
        [InlineData(0.12888, 0.11825)]
        [InlineData(0.1417, 0.1789)]
        public void HoleBesideTheCentresOfOpenPatches_IsInTheBound(double x, double y)
        {
            const double hole = 2e-4;
            var q = new Vector3d(x, y, 0.1);
            DMesh3 m = Box(0, 0, 0, 0.3, 0.3, 0.3), result = Box(0.1, 0.1, 0.1, 0.2, 0.2, 0.2);
            Func<int, double> toQ = (t) => { Index3i v = result.GetTriangle(t); return Math.Sqrt(new DistPoint3Triangle3(q, new Triangle3d(result.GetVertex(v.a), result.GetVertex(v.b), result.GetVertex(v.c))).GetSquared()); };
            // the longest edge of a triangle near q is split until it is short
            for (bool split = true; split; ) {
                split = false;
                foreach (int t in result.TriangleIndices().ToList()) {
                    if (!result.IsTriangle(t) || toQ(t) > 2 * hole) continue;
                    int e = Enumerable.Range(0, 3).Select(i => result.GetTriEdge(t, i)).OrderByDescending(i => { Index2i v = result.GetEdgeV(i); return result.GetVertex(v.a).Distance(result.GetVertex(v.b)); }).First();
                    Index2i ev = result.GetEdgeV(e);
                    if (result.GetVertex(ev.a).Distance(result.GetVertex(ev.b)) < 0.2 * hole) continue;
                    Assert.Equal(MeshResult.Ok, result.SplitEdge(e, out DMesh3.EdgeSplitInfo _));
                    split = true;
                }
            }
            foreach (int t in result.TriangleIndices().ToList()) if (toQ(t) < hole) result.RemoveTriangle(t, true, false);
            new DMeshAABBTree3(result, true).FindNearestTriangle(q, out double sq);
            Assert.InRange(Math.Sqrt(sq), hole, 1.5 * hole);
            MeshOffset.Cover cover = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), result, -0.1, 0.0125, 1e-5, true, () => false);
            Assert.True(cover.Bound >= Math.Sqrt(sq), $"{Math.Sqrt(sq)} > {cover.Bound}");
            Assert.True(cover.Bound < 1e-3);
        }

        [Fact]
        public void Cancel_InsideABlock_IsCancelled()
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1), own = Run(m, -Ad, true, false).Result;
            int asked = 0;
            MeshOffset.Cover cover = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), own, -Ad, H, 1e-4 * Ad, false, () => ++asked > 3, block: 1e9);      // (one block)
            Assert.Equal(4, asked);
            Assert.Equal(double.PositiveInfinity, cover.Bound);
        }

        // prisms along z with a convex edge at the origin, one sharper than 90 degrees and one almost flat: a hole in the result around the middle of its arc
        [Theory]
        [InlineData("acute", 1.02)]
        [InlineData("acute", 1.3)]
        [InlineData("shallow", 1.02)]
        [InlineData("shallow", 1.3)]
        public void HoleAtAnAcuteOrShallowEdge_IsSeen(string edge, double size)
        {
            const double D = 0.1, h = D / 4, tol = 0.5 * h;
            double c = Math.Cos(20 * MathUtil.Deg2Rad), s = Math.Sin(20 * MathUtil.Deg2Rad), t = Math.Tan(0.075);
            var section = edge == "acute" ? new[] { new Vector2d(0, 0), new Vector2d(c, -s), new Vector2d(c, s) }
                                          : new[] { new Vector2d(0, 0), new Vector2d(1, t), new Vector2d(1, 1), new Vector2d(-1, 1), new Vector2d(-1, t) };
            Vector3d y = new Vector3d(0, 0, 0.5) + D * (edge == "acute" ? new Vector3d(-1, 0, 0) : new Vector3d(0, -1, 0));
            int k = section.Length;
            var v = section.Select(q => new Vector3d(q.x, q.y, 0)).Concat(section.Select(q => new Vector3d(q.x, q.y, 1))).ToList();
            var f = new List<Index3i>();
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                f.Add(new Index3i(i, j, j + k)); f.Add(new Index3i(i, j + k, i + k));
                if (i > 0 && j > 0) { f.Add(new Index3i(0, j, i)); f.Add(new Index3i(k, i + k, j + k)); }
            }
            DMesh3 m = DMesh3Builder.Build<Vector3d, Index3i, Vector3d>(v, f), fine = new DMesh3(Run(m, D, true, false).Result);
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 0);
            // (small triangles near y, so that the hole has the size asked for)
            for (int round = 0; round < 6; ++round)
                foreach (int e in fine.EdgeIndices().ToList())
                    if (fine.IsEdge(e) && fine.GetEdgePoint(e, 0.5).Distance(y) < 4 * tol && fine.GetVertex(fine.GetEdgeV(e).a).Distance(fine.GetVertex(fine.GetEdgeV(e).b)) > 0.03 * tol)
                        fine.SplitEdge(e, out DMesh3.EdgeSplitInfo _);
            foreach (int tid in fine.TriangleIndices().ToList())
                if (Enumerable.Range(0, 3).Any(i => fine.GetVertex(fine.GetTriangle(tid)[i]).Distance(y) < size * tol)) fine.RemoveTriangle(tid, true, false);
            new DMeshAABBTree3(fine, true).FindNearestTriangle(y, out double sq);
            Assert.InRange(Math.Sqrt(sq), 1.01 * tol, 2 * tol);
            MeshOffset.Cover cover = MeshOffset.cover_offset(m, new DMeshAABBTree3(m, true), fine, D, h, tol, true, () => false);
            Assert.True(cover.Bound >= Math.Sqrt(sq), $"{Math.Sqrt(sq)} > {cover.Bound}");
        }

        // the documented limit is about 0.02 cells: a sheet of 0.031 is still found, up to its far end
        [Fact]
        public void SheetJustAboveTheDepthLimit_IsReported()
        {
            MeshOffset o = Run(BlockWithPlate(0.031), -Ad, true, false);
            Assert.False(o.SurfaceComplete);
            Assert.True(o.MissingDistance > 1.5);
        }

        // the blocks of the parallel loop share out the patches and lose none: the same number for blocks of every size
        [Fact]
        public void Blocks_HoldEveryPatchOnce()
        {
            DMesh3 m = Rotated(LBlock(), 20), own = Run(m, Ad, true, false).Result;
            var tree = new DMeshAABBTree3(m, true);
            Func<double, MeshOffset.Cover> run = (block) => MeshOffset.cover_offset(m, tree, own, Ad, H, 0.5 * H, true, () => false, null, block);
            long whole = run(1e9).Patches;
            Assert.True(whole > 10000);
            foreach (double block in new[] { 1.0, 50, 512, 5000 }) Assert.Equal(whole, run(block).Patches);
            // (fewer patches than first ones: within the limit of the whole search, however low it is)
            MeshOffset.Cover low = MeshOffset.cover_offset(m, tree, own, Ad, H, 0.5 * H, true, () => false, null, 16, mostPatches: 1);
            Assert.Equal(0, low.CappedBlocks);
            Assert.Equal(whole, low.Patches);
        }

        // the limit on the patches of the whole search (#3147): the blocks after it are split less, so less is proven, but what is missing stays missing, within the bound. Which blocks
        // these are does not depend on the threads, and a search within the limit is the same as without one
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WorkLimitOfTheWholeSearch_KeepsWhatIsMissing(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            double h = 0.0625 * sim.Scale, tol = 0.12 * h;
            DMesh3 m = Invariance.Transformed(WavySlab(0.0625), sim), far = Invariance.Transformed(Box(0.4, 0.3, 0.24, 0.5, 0.4, 0.26), sim);
            var tree = new DMeshAABBTree3(m, true);
            Func<long, bool, MeshOffset.Cover> run = (most, parallel) => MeshOffset.cover_offset(m, tree, far, -0.25 * sim.Scale, h, tol, parallel, () => false, block: 16, mostPatches: most);
            MeshOffset.Cover full = run(long.MaxValue, true), usual = run(MeshOffset.MaxCoverPatches, true), cut = run(0, true), serial = run(0, false);
            Assert.Equal(0, full.CappedBlocks);
            Assert.Equal(0, usual.CappedBlocks);
            Assert.Equal(full.Missing, usual.Missing);
            Assert.Equal(full.Open, usual.Open);
            Assert.Equal(full.Bound, usual.Bound);
            Assert.True(cut.CappedBlocks > 100, $"{cut.CappedBlocks} blocks");
            Assert.True(cut.Patches < 0.95 * full.Patches, $"{cut.Patches} of {full.Patches} patches");
            Assert.True(cut.Largest > tol && cut.Missing.Count > 0);
            Assert.True(cut.Bound >= full.Largest, $"{cut.Bound / h} {full.Largest / h}");
            // (where the coordinates are rounded, more patches are left undecided)
            Assert.True(cut.Bound < full.Bound + ((frame == "rotated, scale 1e-3, utm") ? 4 : 1) * h, $"{cut.Bound / h} {full.Bound / h}");
            Assert.Equal(cut.CappedBlocks, serial.CappedBlocks);
            Assert.Equal(cut.Patches, serial.Patches);
            Assert.Equal(cut.Missing, serial.Missing);
            Assert.Equal(cut.Open, serial.Open);
            Assert.Equal(cut.Bound, serial.Bound);
        }

        // the same limit with thin sheets, which have a limit of their own: walls of exactly 2 |d| leave no sheet and the limit adds no report, a sheet 0.004 cells thick still is, to its far edge.
        // The boxes in the result are too small, just within the tolerance: the work that reaches the limit
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void WorkLimitOfTheWholeSearch_JudgesThinSheetsAsBefore(bool sheet)
        {
            DMesh3 m = sheet ? CubeWithFlange(0.001) : FineWalls(2, 76), result = sheet ? Box(1.1, 1.1, 1.1, 6.9, 6.9, 6.9) : Box(7.2, 1.2, 1.2, 7.8, 1.8, 1.8);
            double h = sheet ? 0.25 : 0.5;
            var tree = new DMeshAABBTree3(m, true);
            Func<long, MeshOffset.Cover> run = most => MeshOffset.cover_offset(m, tree, result, -1, h, 0.5 * h, true, () => false, block: 1, mostPatches: most);
            MeshOffset.Cover full = run(long.MaxValue), cut = run(0);
            Assert.Equal(0, full.CappedBlocks);
            Assert.True(cut.CappedBlocks > 10, $"{cut.CappedBlocks} blocks, {full.Patches} {cut.Patches} patches");
            string count = $"{full.Thin.Count} {cut.Thin.Count}, {cut.CappedBlocks} blocks, {full.Patches} {cut.Patches} patches";
            if (!sheet) { Assert.True(cut.Thin.Count <= full.Thin.Count, count); return; }
            for (double y = 1.5; y <= 6.5; y += 0.5)
                Assert.True(cut.Thin.Any(t => t.At.Distance(new Vector3d(11.9, y, 4)) < h), count);
        }

        // a hole in the result, and a tolerance that only its middle exceeds: a patch is covered only if all of its ball is within the tolerance, not its centre
        [Fact]
        public void HoleJustAboveTheTolerance_IsSeen()
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2), own = Run(m, Ad, true, false).Result;
            var tree = new DMeshAABBTree3(m, true);
            foreach (Vector2d q in new[] { new Vector2d(0.61, 1.13), new Vector2d(1.27, 0.83), new Vector2d(1.51, 1.42), new Vector2d(0.43, 0.52) }) {
                var y = new Vector3d(q.x, q.y, 2 + Ad);
                var holed = new DMesh3(own);
                int v = own.VertexIndices().OrderBy(i => own.GetVertex(i).DistanceSquared(y)).First();
                foreach (int t in own.VtxTrianglesItr(v).ToList()) holed.RemoveTriangle(t, true, false);
                var rt = new DMeshAABBTree3(holed, true);
                double widest = 0;
                for (int i = -100; i <= 100; ++i)
                    for (int j = -100; j <= 100; ++j) {
                        rt.FindNearestTriangle(own.GetVertex(v) + 0.015 * H * new Vector3d(i, j, 0), out double sq);
                        widest = Math.Max(widest, Math.Sqrt(sq));
                    }
                Assert.True(widest > 0.4 * H);
                MeshOffset.Cover cover = MeshOffset.cover_offset(m, tree, holed, Ad, H, 0.98 * widest, true, () => false);
                Assert.True(cover.Bound >= widest, $"{widest} > {cover.Bound}");
                Assert.True(cover.Missing.Count > 0);
            }
        }

        // the mesh with a dent of a cell around y, towards p
        static DMesh3 Dented(DMesh3 mesh, Vector3d y, Vector3d p)
        {
            var m = new DMesh3(mesh);
            Vector3d to = (p - y).Normalized;
            foreach (int v in mesh.VertexIndices()) {
                double t = m.GetVertex(v).Distance(y) / (1.9 * H);
                if (t < 1) m.SetVertex(v, m.GetVertex(v) + H * Math.Min(1, 2 * (1 - t)) * to);
            }
            return m;
        }

        // the round parts are covered by themselves, not only next to the faces: a dent in the middle of the sphere at a corner, or of the arc along an edge, also
        // where a needle of no width lies between the edge's two faces
        [Theory]
        [InlineData("corner")]
        [InlineData("edge")]
        [InlineData("edge with a needle")]
        public void DentInARoundPart_IsSeen(string where)
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2);
            DMesh3 result = Run(m, Ad, true, false).Result;
            Vector3d p = where == "corner" ? new Vector3d(2, 2, 2) : new Vector3d(2, 2, 1), y = p + Ad * (where == "corner" ? new Vector3d(1, 1, 1) : new Vector3d(1, 1, 0)).Normalized;
            if (where == "edge with a needle") {
                int e = m.EdgeIndices().First(i => { Vector3d c = m.GetEdgePoint(i, 0.5); return c.Distance(p) < 1e-9; });
                int t = m.GetEdgeT(e).a;
                Index3i tri = m.GetTriangle(t);
                Index2i ev = m.GetEdgeV(e);
                int c3 = IndexUtil.find_tri_other_vtx(ev.a, ev.b, tri), k = tri.a == c3 ? 0 : tri.b == c3 ? 1 : 2, a = tri[(k + 1) % 3], b = tri[(k + 2) % 3];
                Assert.Equal(MeshResult.Ok, m.RemoveTriangle(t, false, false));
                int q = m.AppendVertex(p);
                Assert.True(m.AppendTriangle(a, q, c3) >= 0 && m.AppendTriangle(q, b, c3) >= 0 && m.AppendTriangle(a, b, q) >= 0);
                Assert.True(m.IsClosed());
            }
            var tree = new DMeshAABBTree3(m, true);
            MeshOffset.Cover whole = MeshOffset.cover_offset(m, tree, result, Ad, H, 0.5 * H, true, () => false), dented = MeshOffset.cover_offset(m, tree, Dented(result, y, p), Ad, H, 0.5 * H, true, () => false);
            Assert.Equal(0.5 * H, whole.Bound);
            Assert.True(dented.Missing.Count > 0);
            Assert.True(dented.Missing.All(x => x.Distance(y) < 2 * H));
            Assert.InRange(dented.Bound, 0.6 * H, 1.8 * H);
        }

        // the pruned search finds the same cells as testing every fine cell
        [Fact]
        public void CrossedFineCells_AreThoseOfTheFullSearch()
        {
            DMesh3 m = Rotated(BlockWithPlate(0.4), 20);
            var tree = new DMeshAABBTree3(m, true);
            const int F = 8;
            double h = 4 * H, hf = h / F;
            var origin = new Vector3d(-2.01, -2.02, -2.03);
            var cache = new Dictionary<Vector3i, double>();
            Func<Vector3i, double> field = (n) => {
                if (cache.TryGetValue(n, out double val)) return val;
                Vector3d q = origin + hf * new Vector3d(n.x, n.y, n.z);
                tree.FindNearestTriangle(q, out double sq);
                return cache[n] = -Ad + (tree.IsInside(q) ? 1 : -1) * Math.Sqrt(sq);
            };
            int total = 0;
            for (int c = 0; c < 20 * 20 * 20; ++c) {
                var lo = new Vector3i(F * (c % 20), F * (c / 20 % 20), F * (c / 400));
                Vector3d mid = origin + hf * (new Vector3d(lo.x, lo.y, lo.z) + 0.5 * F * Vector3d.One);
                tree.FindNearestTriangle(mid, out double d2);
                if (Math.Abs(Math.Sqrt(d2) - Ad) > h) continue;
                var found = new List<Vector3i>();
                long evaluations = 0;
                MeshOffset.crossed_fine_cells(tree, field, origin, h, Ad, lo, F, F, found, ref evaluations);
                var full = new HashSet<Vector3i>();
                for (int o = 0; o < F * F * F; ++o) {
                    var fc = new Vector3i(lo.x + o % F, lo.y + o / F % F, lo.z + o / (F * F));
                    int inside = 0;
                    for (int q = 0; q < 8; ++q) if (field(new Vector3i(fc.x + (q & 1), fc.y + ((q >> 1) & 1), fc.z + (q >> 2))) > 0) ++inside;
                    if (inside > 0 && inside < 8) full.Add(fc);
                }
                Assert.True(full.SetEquals(found) && full.Count == found.Count);
                total += found.Count;
            }
            Assert.True(total > 1000);
        }

        // a face of the cell (0,0,0) at F = 4: the finer surface is hidden from the coarse grid if the corners agree and a node between them does not, or an edge has two crossings
        [Fact]
        public void HiddenCrossing_OnAFace()
        {
            const int F = 4;
            for (int axis = 0; axis < 3; ++axis)
                for (int side = 0; side < 2; ++side)
                    foreach (int sign in new[] { 1, -1 }) {
                        int u = (axis + 1) % 3, v = (axis + 2) % 3;
                        Func<Func<int, int, bool>, bool> hidden = (inside) => {
                            Func<Vector3i, double> fine = (n) => (n[axis] == F * side && inside(n[u], n[v]) ? 1 : -1) * sign;
                            Func<Vector3i, double> coarse = (n) => fine(new Vector3i(F * n.x, F * n.y, F * n.z));
                            var cells = new List<Vector3i>();
                            for (int o = 0; o < F * F * F; ++o) cells.Add(new Vector3i(o % F, o / F % F, o / (F * F)));
                            return MeshOffset.hidden_crossing(coarse, fine, cells, Vector3i.Zero, axis, side, F);
                        };
                        Assert.False(hidden((a, b) => false));
                        Assert.False(hidden((a, b) => true));
                        Assert.False(hidden((a, b) => a < 2));                  // one line across: the corners see it
                        Assert.True(hidden((a, b) => a == 2 && b == 1));        // an island
                        Assert.True(hidden((a, b) => a == 2));                  // a strip between the corners
                        Assert.True(hidden((a, b) => a < 2 || (a == 3 && b == 0)));     // the corners see a line, one edge has more
                        Assert.True(hidden((a, b) => b < 2 || (b == 3 && a == F)));
                    }
        }

        // where the finer triangles do not survive the way back to a far position on any grid (hook), the coarse mesh is returned, with its report
        [Fact]
        public void NoCleanAttemptWithFinerCells_ReturnsTheCoarseMesh()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset check = Run(m, -Ad, true, false), o = Run(m, -Ad, true, true, set: x => x.ForceRetryForTests = true);
            Assert.Equal(4, o.Attempts);
            Assert.True(o.SelfIntersectionFree);
            Assert.Equal(check.MissingPoints, o.MissingPoints);
            Assert.Equal(1, o.MissingRefineFactor);
            Assert.Equal("", Invariance.Difference(check.Result, o.Result));
        }

        // a block with a small plate (thickness 2 |d| + 0.4 cells), so that most of the surface is away from the missing sheet; "pocket": the same as a hollow in a
        // larger block, whose surface around the sheet has a negative volume (DualContouring turns an open part with one over)
        static DMesh3 BlockWithSmallPlate(string shape)
        {
            var u = new ExactMeshBoolean(Box(0, 0, 0, 3, 3, 3), Box(2, 1.2, Z0, 3.9, 2, Z0 + 2 * Ad + 0.4 * H), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            if (shape == "plate") return u.Result;
            var p = new ExactMeshBoolean(Box(-0.7, -0.7, -0.7, 4.6, 3.7, 3.7), u.Result, ExactMeshBoolean.Operations.Difference);
            Assert.True(p.Compute());
            return p.Result;
        }
        internal static List<string> TriangleSet(DMesh3 m)
        {
            var all = new List<string>();
            foreach (Index3i t in m.Triangles()) {
                var c = new[] { t.a, t.b, t.c }.Select(v => m.GetVertex(v)).Select(v => $"{v.x:R} {v.y:R} {v.z:R}").ToArray();
                int k = Enumerable.Range(0, 3).OrderBy(i => c[i], StringComparer.Ordinal).First();
                all.Add(c[k] + "|" + c[(k + 1) % 3] + "|" + c[(k + 2) % 3]);      // (keeps the orientation)
            }
            all.Sort(StringComparer.Ordinal);
            return all;
        }

        [Theory]
        [InlineData("plate", -Ad)]
        [InlineData("pocket", Ad)]
        public void TheRepairOfAPart_IsTheOneOfTheWholeGrid(string shape, double d)
        {
            DMesh3 m = BlockWithSmallPlate(shape);
            var part = Run(m, d, true, true, set: o => o.GradedRounds = false);      // (the steps cut fewer cells than a round on the whole grid)
            var whole = Run(m, d, true, true, set: o => o.LocalRefinement = false);
            Assert.True(part.LocalRounds > 0);
            Assert.Equal(0, whole.LocalRounds);
            Assert.True(part.SurfaceComplete);
            AssertClean(part);
            Assert.Equal(whole.MissingRefineFactor, part.MissingRefineFactor);
            Assert.Equal(whole.UncertifiedTriangles, part.UncertifiedTriangles);
            Assert.Equal(whole.BandDeviation, part.BandDeviation);
            Assert.Equal(TriangleSet(whole.Result), TriangleSet(part.Result));
            Assert.True(part.OffsetPointsChecked < whole.OffsetPointsChecked);
            Assert.InRange(part.LocalTriangles, 100, part.Result.TriangleCount / 2);      // (the part does not spread along the connected surface)
            // the certificates of the returned mesh, computed again on all of it
            var tree = new DMeshAABBTree3(m, true);
            MeshOffset.band_deviation(m, tree, part.Result, d, 0.5 * H, part.MaxBandSplitDepth, true, out int uncertified);
            Assert.Equal(0, uncertified);
            var cover = MeshOffset.cover_offset(m, tree, part.Result, d, H, 0.5 * H, true, () => false);
            Assert.True(cover.Bound <= 0.5 * H);
        }

        [Fact]
        public void TheRepairOfAPart_SerialParallelAndReuse_GiveTheSame()
        {
            DMesh3 m = BlockWithSmallPlate("plate");
            var a = Run(m, -Ad, true, true);
            var first = TriangleSet(a.Result);
            int rounds = a.LocalRounds;
            Assert.True(rounds > 0);
            Assert.True(a.Compute());
            Assert.Equal(rounds, a.LocalRounds);
            Assert.Equal("", Invariance.Difference(a.Result, Run(m, -Ad, true, true, parallel: false).Result));
            Assert.Equal(first, TriangleSet(a.Result));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                MeshOffset o = Run(Invariance.Transformed(m, s), -Ad * s.Scale, true, true);
                Assert.Equal(rounds, o.LocalRounds);
                Assert.Equal("", Invariance.Difference(a.Result, Invariance.MappedBack(o.Result, s)));
                Assert.Equal(a.OffsetPointsChecked, o.OffsetPointsChecked);
            }
        }

        [Fact]
        public void TheRepairOfAPart_KeepsTheUncertifiedTrianglesElsewhere()
        {
            using var loose = new CentreBoundsOnly();     // (the case needs triangles that this bound does not certify)
            // with one split only, some triangles at the inner edges are not certified, those of a thick arm on the far side too: they stay counted after a repair of a part
            var u = new ExactMeshBoolean(BlockWithSmallPlate("plate"), Box(-1.5, 0.9, 0.7, 1, 2.2, 2.1), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            DMesh3 m = u.Result;
            Action<MeshOffset> coarse = o => { o.MaxBandSplitDepth = 1; o.ExtraCertifyDepth = 0; };
            var part = Run(m, -Ad, true, true, set: o => { coarse(o); o.GradedRounds = false; });
            var whole = Run(m, -Ad, true, true, set: o => { coarse(o); o.LocalRefinement = false; });
            Assert.True(part.SurfaceComplete);
            Assert.True(part.LocalRounds > 0);
            var far = new List<int>();
            MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), whole.Result, -Ad, 0.5 * H, 1, true, out int _, far);
            Assert.Contains(far, t => whole.Result.GetTriCentroid(t).x < 1);
            Assert.True(whole.UncertifiedTriangles > 0);
            Assert.Equal(whole.UncertifiedTriangles, part.UncertifiedTriangles);
            Assert.Equal(whole.BandDeviation, part.BandDeviation, 12);
            Assert.Equal(TriangleSet(whole.Result), TriangleSet(part.Result));
        }

        [Fact]
        public void TheRepairOfAPart_FarFromTheOrigin_KeepsTheCertificate()
        {
            // the way back to the input's position adds a rounding term to the bound: the kept part must bring its own deviation, not the whole tolerance
            DMesh3 m = BlockWithSmallPlate("plate");
            MeshTransforms.Translate(m, new Vector3d(1234.567, -777.1, 333.3));
            var part = Run(m, -Ad, true, true, set: o => { o.BandTolerance = 0.3 * H; o.GradedRounds = false; });
            var whole = Run(m, -Ad, true, true, set: o => { o.BandTolerance = 0.3 * H; o.LocalRefinement = false; });
            Assert.True(part.LocalRounds > 0);
            Assert.True(whole.BandCertified);
            Assert.True(part.BandCertified);
            Assert.Equal(whole.BandDeviation, part.BandDeviation);
            Assert.Equal(TriangleSet(whole.Result), TriangleSet(part.Result));
        }

        [Fact]
        public void TheRepairOfAPart_StillReportsAPlateThatStaysMissing()
        {
            // the plate of 0.4 cells is found by the finer cells, a second one of 0.03 cells beside it only by more of them than the limit allows
            var u = new ExactMeshBoolean(BlockWithSmallPlate("plate"), Box(2, 1.2, Z0 + 1.0, 3.9, 2, Z0 + 1.0 + 2 * Ad + 0.03 * H), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            var part = Run(u.Result, -Ad, true, true, set: o => { o.MaxStoredNodes = 1000000; o.GradedRounds = false; });
            var whole = Run(u.Result, -Ad, true, true, set: o => { o.MaxStoredNodes = 1000000; o.LocalRefinement = false; });
            Assert.Equal("node limit", part.RefineRejectReason);
            Assert.True(part.LocalRounds > 0);
            Assert.True(part.MissingRefineFactor > 1);
            Assert.False(part.SurfaceComplete);
            Assert.False(part.BandCertified);
            Assert.Equal(whole.MissingBound, part.MissingBound);
            Assert.Equal(whole.MissingPoints, part.MissingPoints);
            Assert.Equal(whole.OpenPatches, part.OpenPatches);
        }

        [Fact]
        public void Cancel_DuringTheCheck_IsCancelled()
        {
            DMesh3 m = BlockWithPlate(0.4);
            var o = new MeshOffset(m, -Ad) { RefineMissingSurface = true };
            o.CancelF = () => o.PhaseMilliseconds.ContainsKey("band");
            Assert.False(o.Compute());
            Assert.Equal(MeshOffset.Status.Cancelled, o.ResultStatus);
            Assert.Null(o.Result);
            Assert.Equal(0, o.MissingPoints);
        }

        // CancelF that says yes once and no afterwards, at every stage of the repair: the run ends, no phase goes on from the unfinished one before
        [Fact]
        public void ACancelSeenOnce_EndsTheRun_InEveryPhaseOfTheRepair()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0.3)) }.Generate().MakeDMesh();
            MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 1), new Vector3d(1, 1, 0.3)) }.Generate().MakeDMesh());
            int total = 0, before = 0;
            var o = new MeshOffset(m, 0.33) { RefineMissingSurface = true, UseParallel = false };
            o.CancelF = () => { ++total; if (!o.PhaseMilliseconds.ContainsKey("band")) before = total; return false; };
            Assert.True(o.Compute());
            Assert.True(total > before + 10, $"{total} {before}");
            for (int i = 0; i < 12; ++i) {
                int at = before + 1 + (int)((long)i * (total - before - 1) / 11), n = 0, late = 0;
                Func<bool> once = () => { ++n; if (n > at) ++late; return n == at; };
                o.CancelF = once;
                bool ok = o.Compute();
                Assert.Same(once, o.CancelF);
                Assert.Equal(0, late);      // (not asked again after the yes)
                if (ok) Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result) ?? "");
                else Assert.Equal(MeshOffset.Status.Cancelled, o.ResultStatus);
            }
        }
    }
}
