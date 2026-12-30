using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.LostPieceLength / FilledPieceLength (#4098): one connected piece of the input's surface that can be seen and is gone or filled is marked from 5 % of the diagonal on,
    /// however small its share of the area is
    /// </summary>
    public class MeshRobustRepairLostPiecesTests
    {
        const MeshRobustRepair.Losses None = MeshRobustRepair.Losses.None, Outer = MeshRobustRepair.Losses.OuterSurface, Open = MeshRobustRepair.Losses.OpenSurface, Narrow = MeshRobustRepair.Losses.NarrowSpace;

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x0 + x1, y0 + y1, z0 + z1) / 2, new Vector3d(x1 - x0, y1 - y0, z1 - z0) / 2) }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Cube() { return Box(0, 0, 0, 1, 1, 1); }

        // a closed bar above the cube, 0.02 wide and thick: 0.27 % of the area for a length of 0.2
        static DMesh3 Bar(double length, double x = 0.1, double y = 0.5) { return Box(x, y, 1.1, x + length, y + 0.02, 1.12); }

        // the same as an open sheet
        static DMesh3 Sheet(double length)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0.1, 0.5, 1.1)), b = m.AppendVertex(new Vector3d(0.1 + length, 0.5, 1.1)), c = m.AppendVertex(new Vector3d(0.1 + length, 0.52, 1.1)), d = m.AppendVertex(new Vector3d(0.1, 0.52, 1.1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        // two boxes with a gap between them, and the box that fills it
        static DMesh3 TwoBoxes(double gap, double depth = 1) { return Join(Box(0, 0, 0, 1, 1, 1), Box(1 + gap, 0, 0, 2, 1, depth)); }
        static DMesh3 Filled() { return Box(0, 0, 0, 2, 1, 1); }

        // the repair gives result; the later stages are off
        static MeshRobustRepair Repair(DMesh3 given, DMesh3 result, bool mark = true)
        {
            return new MeshRobustRepair(new DMesh3(given)) {
                RepairF = m => new DMesh3(result), ExactResolve = false, AlphaWrapFallback = false, CheckLostComponents = false, MinVolumeIoU = 0, MarkLostSurface = mark
            };
        }

        static MeshRobustRepair Run(DMesh3 given, DMesh3 result, bool mark = true)
        {
            MeshRobustRepair r = Repair(given, result, mark);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        /// <summary> how often a repair that ended with this result asks CancelF for the mark, after the result stands (for tests that cancel at every call) </summary>
        internal static int Questions(DMesh3 given, MeshRobustRepair r)
        {
            int n = 1;
            // (after the grid step and the wrap nothing is asked about filled pieces, so fewer places are looked at closely)
            bool moved = r.ResultPath == MeshRobustRepair.ResultPaths.Solidify || r.ResultPath == MeshRobustRepair.ResultPaths.AlphaWrap;
            Assert.True(MeshRobustRepairLostPieces.Longest(given, r.Mesh, () => { System.Threading.Interlocked.Increment(ref n); return false; }, out _, out _, askFilled: moved == false));
            return n;
        }

        static double Diagonal(DMesh3 m) { return m.CachedBounds.DiagonalLength; }

        [Fact]
        public void APieceOfASolidThatIsGone_IsMarked_HoweverSmallItsArea()
        {
            DMesh3 given = Join(Cube(), Bar(0.2));
            MeshRobustRepair r = Run(given, Cube());
            Assert.InRange(r.LostSurfaceShare, 0.001, 0.5 * MeshRobustRepair.LostSurfaceMarkShare);
            Assert.InRange(r.LostPieceLength, 0.19 / Diagonal(given), 0.203 / Diagonal(given));
            Assert.Equal(0.0, r.FilledPieceLength);
            Assert.Equal(Outer, r.ResultLosses);
        }

        [Fact]
        public void ASheetThatIsGone_HasItsOwnFlag()
        {
            MeshRobustRepair r = Run(Join(Cube(), Sheet(0.2)), Cube());
            Assert.True(r.LostSurfaceShare < 0.1 * MeshRobustRepair.LostSurfaceMarkShare);
            Assert.True(r.LostPieceLength > 2 * MeshRobustRepair.LostPieceMarkLength);
            Assert.Equal(Open, r.ResultLosses);
        }

        [Fact]
        public void APieceInAClosedHollow_IsNotSeen_AndNotGone()
        {
            DMesh3 wall = Box(0.2, 0.2, 0.2, 0.8, 0.8, 0.8);
            wall.ReverseOrientation();
            DMesh3 hollow = Join(Cube(), wall), given = Join(hollow, Box(0.3, 0.5, 0.5, 0.6, 0.52, 0.52));
            MeshRobustRepairLostPieces.Piece gone, filled;
            Assert.True(MeshRobustRepairLostPieces.Longest(given, hollow, () => false, out gone, out filled));
            Assert.Equal(0.0, gone.Length);
            // (seen through a hole in both walls)
            DMesh3 open = new DMesh3(given);
            foreach (int t in System.Linq.Enumerable.ToArray(open.TriangleIndices()))
                if (open.GetTriCentroid(t).z > 0.75)
                    open.RemoveTriangle(t);
            Assert.True(MeshRobustRepairLostPieces.Longest(open, hollow, () => false, out gone, out filled));
            Assert.InRange(gone.Length, 0.28 / Diagonal(given), 0.32 / Diagonal(given));
        }

        // the part of a sheet that is stuck into a solid was never seen, also where a cell of the grid of samples has some outside and some inside (turned: the grid follows the axes)
        [Fact]
        public void TheFootOfAFin_InsideTheSolid_IsNotFilled()
        {
            DMesh3 given = Cube(), solid = Cube();
            int a = given.AppendVertex(new Vector3d(0.9, 0.5, 0)), b = given.AppendVertex(new Vector3d(2, 0.5, 0)), c = given.AppendVertex(new Vector3d(2, 0.5, 1)), d = given.AppendVertex(new Vector3d(0.9, 0.5, 1));
            given.AppendTriangle(a, b, c);
            given.AppendTriangle(a, c, d);
            foreach (double degrees in new[] { 0, 17.0, 40.0 }) {
                var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees);
                for (int i = 0; i < 4; ++i) {
                    DMesh3 moved = new DMesh3(given), result = new DMesh3(solid);
                    foreach (DMesh3 m in new[] { moved, result }) {
                        MeshTransforms.Rotate(m, Vector3d.Zero, turn);
                        MeshTransforms.Translate(m, i * new Vector3d(0.0021, 0.0013, 0.0007));
                    }
                    MeshRobustRepairLostPieces.Piece gone, filled;
                    Assert.True(MeshRobustRepairLostPieces.Longest(moved, result, () => false, out gone, out filled));
                    Assert.Equal(0.0, filled.Length);
                    Assert.True(gone.Length > 0.4);
                }
            }
        }

        [Theory]
        [InlineData(0.08, false)]
        [InlineData(0.105, true)]
        public void TheLimitIsFivePercentOfTheDiagonal(double length, bool marked)
        {
            DMesh3 given = Join(Cube(), Bar(length));
            MeshRobustRepair r = Run(given, Cube());
            Assert.Equal(length / Diagonal(given), r.LostPieceLength, 0.005);
            Assert.Equal(marked, r.LostPieceLength >= MeshRobustRepair.LostPieceMarkLength);
            // (the bar is a solid: LostSolidLength marks shorter ones too)
            Assert.Equal(Outer, r.ResultLosses);
        }

        // two long triangles, a tenth as wide as the samples are apart: a row of samples without gaps
        [Fact]
        public void AThinStrip_IsOnePiece()
        {
            var strip = new DMesh3();
            int a = strip.AppendVertex(new Vector3d(0.1, 0.5, 1.1)), b = strip.AppendVertex(new Vector3d(0.9, 0.5, 1.1)), c = strip.AppendVertex(new Vector3d(0.9, 0.501, 1.1)), d = strip.AppendVertex(new Vector3d(0.1, 0.501, 1.1));
            strip.AppendTriangle(a, b, c);
            strip.AppendTriangle(a, c, d);
            DMesh3 given = Join(Cube(), strip);
            MeshRobustRepairLostPieces.Piece gone;
            Assert.True(MeshRobustRepairLostPieces.Longest(given, Cube(), () => false, out gone, out _));
            Assert.InRange(gone.Length, 0.78 / Diagonal(given), 0.801 / Diagonal(given));
        }

        // most of what is lost is that of a solid; the longest piece is a sheet
        [Fact]
        public void BesideAMarkForTheArea_NoSecondFlagIsSet()
        {
            MeshRobustRepair r = Run(Join(Cube(), Box(0.2, 0.2, 1.2, 0.5, 0.5, 1.5), Sheet(0.8)), Cube());
            Assert.True(r.LostSurfaceShare > 5 * MeshRobustRepair.LostSurfaceMarkShare);
            Assert.InRange(r.LostPieceLength, 0.3, 0.6);
            Assert.Equal(Outer, r.ResultLosses);
        }

        // a large sheet decides the mark for the area; the longest piece is one of a solid, and is named too
        [Fact]
        public void APieceOfASolid_IsNamedBesideALostSheet()
        {
            DMesh3 sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(0.1, 0.1, 1.3)), b = sheet.AppendVertex(new Vector3d(0.5, 0.1, 1.3)), c = sheet.AppendVertex(new Vector3d(0.5, 0.5, 1.3)), d = sheet.AppendVertex(new Vector3d(0.1, 0.5, 1.3));
            sheet.AppendTriangle(a, b, c);
            sheet.AppendTriangle(a, c, d);
            Assert.Equal(Open, Run(Join(Cube(), sheet), Cube()).ResultLosses);
            Assert.Equal(Open | Outer, Run(Join(Cube(), sheet, Bar(0.7, 0.05, 0.7)), Cube()).ResultLosses);
        }

        // a box with a hole in its bottom and a second one through its side, which one sees through the hole: the union closes the hole, and nothing was filled where both boxes were solid. (A space that was filled: AFilledGap_IsNarrowSpace)
        [Theory]
        [InlineData(0.2)]
        [InlineData(0.35)]
        public void WhereTwoBodiesOverlap_NothingIsFilled(double half)
        {
            DMesh3 box = Holed(half), second = Box(0.7, 0.3, 0.2, 1.3, 0.7, 0.7);
            var r = new MeshRobustRepair(Join(box, second));
            Assert.True(r.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.InRange(Invariance.Volume(r.Mesh), 1.0599, 1.0601);
            Assert.Equal(None, r.ResultLosses);
            Assert.Equal(0, r.FilledPieceLength);
        }
        // the unit cube on a grid, without the triangles of its bottom that lie within half of its middle
        static DMesh3 Holed(double half)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = 21, NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int t in new System.Collections.Generic.List<int>(m.TriangleIndices())) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z < 1e-9 && Math.Abs(c.x - 0.5) < half && Math.Abs(c.y - 0.5) < half)
                    m.RemoveTriangle(t);
            }
            return m;
        }

        /// <summary>
        /// a thin bar close above the cube, and under it plates in the cube, in the same cells of the first look: most samples there are of the plates, which nobody sees. Under a part of the bar (its place among the parts is such that the
        /// first look misses it there, and only the cells beside those find it), and under all of it (the first and the last sample of each cell are of plates, one between them is of the bar)
        /// </summary>
        [Theory]
        [InlineData(false, 4)]
        [InlineData(true, 6)]
        public void APieceOverManyHiddenSurfaces_IsWhole(bool everywhere, int place)
        {
            double cell = 4 * MeshRobustRepairLostPieces.Spacing * new Vector3d(1, 1, 1.0232).Length;
            var parts = new System.Collections.Generic.List<DMesh3>() { Box(0, 0, -0.99, 1, 1, 0.01) };
            for (int k = 0; k < 12; ++k) {
                if (k == place)
                    parts.Add(Box(3.5 * cell, 14.4 * cell, 0.0235, 17.5 * cell, 14.6 * cell, 0.0332));
                double z = 0.0002 + 0.0005 * k;
                for (int x = 5; x < 16; x += 4)
                    parts.Add(Box((everywhere ? x - 2.9 : x + 0.1) * cell, 13.1 * cell, z, (everywhere ? x + 3.9 : x + 1.9) * cell, 15.9 * cell, z + 0.0002));
            }
            MeshRobustRepair r = Run(Join(parts.ToArray()), Box(0, 0, -0.99, 1, 1, 0.01));
            Assert.InRange(r.LostPieceLength, 0.26, 0.285);     // 14 cells of 0.02
            Assert.Equal(Outer, r.ResultLosses);
        }

        /// <summary> as above, on random scenes with many thin bodies close under the top of the cube and a bar close above it, flat or rising: the length is that without the bodies, which nobody sees </summary>
        [Theory]
        [InlineData(15)]
        [InlineData(30)]
        [InlineData(60)]
        public void APieceCloseAboveManyBodies_IsAsLongAsWithoutThem(int bodies)
        {
            var random = new Random(bodies);
            for (int scene = 0; scene < 6; ++scene) {
                // (a cell of the first look is 0.035 wide, and one of the close look half of that. The bodies share the first with a flat bar; with one that rises, from less than half a percent above them, the second too)
                bool rises = scene % 2 == 1;
                double top = rises ? 0.0095 : 0.014;
                DMesh3 cube = Box(0, 0, top - 1, 1, 1, top);
                var parts = new System.Collections.Generic.List<DMesh3>() { cube };
                for (int k = 0; k < bodies; ++k) {
                    double x = 0.45 * random.NextDouble(), y = 0.45 * random.NextDouble(), z = top - 0.0055 - (rises ? 0.0035 : 0.007) * random.NextDouble();
                    parts.Add(Box(x + 0.01, y + 0.01, z, x + 0.5, y + 0.5, z + 0.002));
                }
                double from = 0.1 + 0.3 * random.NextDouble(), at = 0.1 + 0.8 * random.NextDouble(), above = top + (rises ? 0.0045 : 1.74 * (0.008 + 0.003 * random.NextDouble()));
                DMesh3 bar = Box(from, at, above, from + 0.35, at + 0.01, above + 0.002);
                if (rises)
                    foreach (int v in bar.VertexIndices())
                        bar.SetVertex(v, bar.GetVertex(v) + new Vector3d(0, 0, bar.GetVertex(v).x > from + 0.1 ? 0.012 : 0));
                parts.Insert(random.Next(1, parts.Count), bar);
                MeshRobustRepairLostPieces.Piece gone, alone;
                Assert.True(MeshRobustRepairLostPieces.Longest(Join(parts.ToArray()), cube, () => false, out gone, out _));
                Assert.True(MeshRobustRepairLostPieces.Longest(Join(cube, bar), cube, () => false, out alone, out _));
                Assert.InRange(alone.Length, 0.19, 0.21);
                Assert.True(Math.Abs(gone.Length - alone.Length) < 0.002, scene + ": " + gone.Length + ", alone " + alone.Length);
            }
        }

        [Fact]
        public void TheLengthsOfTheLastInput_AreNotKept()
        {
            MeshRobustRepair r = Run(Join(Cube(), Bar(0.2)), Cube());
            Assert.True(r.LostPieceLength > 0);
            r.MarkLostSurface = false;
            r.Mesh = Join(Cube(), Bar(0.2));
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.LostPieceLength) && double.IsNaN(r.FilledPieceLength));
        }

        // (together they would be long enough)
        [Fact]
        public void PiecesApart_AreNotAddedUp()
        {
            DMesh3 given = Join(Cube(), Bar(0.07, 0.1), Bar(0.07, 0.25), Bar(0.07, 0.4), Bar(0.07, 0.1, 0.7));
            MeshRobustRepair r = Run(given, Cube());
            Assert.InRange(r.LostPieceLength, 0.03, 0.045);
            Assert.Equal(4, r.PartsChanged);
        }

        [Fact]
        public void AFilledGap_IsNarrowSpace_AndNoLostSurface()
        {
            MeshRobustRepair r = Run(TwoBoxes(0.1), Filled());
            Assert.Equal(0.0, r.LostSurfaceShare);
            Assert.Equal(0.0, r.LostPieceLength);
            Assert.True(r.FilledPieceLength > 0.3);
            Assert.Equal(Narrow, r.ResultLosses);
        }

        [Fact]
        public void KeptSurface_IsNoPiece()
        {
            MeshRobustRepair r = Run(TwoBoxes(0.1), TwoBoxes(0.1));
            Assert.Equal(0.0, r.LostPieceLength);
            Assert.Equal(0.0, r.FilledPieceLength);
            Assert.Equal(None, r.ResultLosses);
            // (other triangles on the same surface)
            DMesh3 fine = new GridBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = 7 }.Generate().MakeDMesh();
            r = Run(Cube(), fine);
            Assert.Equal(0.0, r.LostPieceLength + r.FilledPieceLength);
        }

        // inner walls go on purpose: nobody sees them
        [Fact]
        public void SurfaceInsideTheInput_IsNoPiece()
        {
            MeshRobustRepair r = Run(Join(Cube(), Box(0.2, 0.2, 0.2, 0.8, 0.8, 0.8)), Cube());
            Assert.Equal(0.0, r.FilledPieceLength);
            Assert.Equal(0.0, r.LostPieceLength);
            Assert.Equal(None, r.ResultLosses);
        }

        // (the top of the result is lower: the whole top of the input is farther away than a sample may be, but only the second one deep enough)
        [Theory]
        [InlineData(0.003, false)]
        [InlineData(0.006, false)]
        [InlineData(0.009, true)]
        public void AShallowPiece_IsNone(double depth, bool marked)
        {
            double d = Diagonal(Cube());
            MeshRobustRepair r = Run(Cube(), Box(0, 0, 0, 1, 1, 1 - depth * d));
            Assert.Equal(marked, r.LostPieceLength > 0.5);
            Assert.Equal(marked, r.LostPieceLength > 0);
            // and filled, where the result is higher
            r = Run(Cube(), Box(0, 0, 0, 1, 1, 1 + depth * d));
            Assert.Equal(marked, r.FilledPieceLength > 0.5);
            Assert.Equal(marked ? Narrow : None, r.ResultLosses);
        }

        // a sheet that became a plate is inside the solid, but not filled
        [Fact]
        public void AThickenedSheet_IsNoFilledPiece()
        {
            DMesh3 sheet = Sheet(0.2);
            MeshRobustRepair r = Run(Join(Cube(), sheet), Join(Cube(), Box(0.09, 0.49, 1.085, 0.31, 0.53, 1.115)));
            Assert.Equal(0.0, r.FilledPieceLength);
            Assert.Equal(0.0, r.LostPieceLength);
            // (the wall of a thin solid in a block is one)
            r = Run(Join(Cube(), Bar(0.2)), Join(Cube(), Box(0.05, 0.4, 1.05, 0.35, 0.62, 1.2)));
            Assert.True(r.FilledPieceLength > 0.1);
            Assert.Equal(Narrow, r.ResultLosses);
        }

        // it describes only: the mesh, the success and the other numbers are those without it, and a caller that refuses open surfaces refuses no more than before
        [Fact]
        public void TheMark_ChangesNothingElse()
        {
            DMesh3 given = Join(Cube(), Sheet(0.2));
            MeshRobustRepair with = Run(given, Cube()), without = Run(given, Cube(), false);
            Assert.True(with.Mesh.IsSameMesh(without.Mesh, true));
            Assert.Equal(without.ResultReason, with.ResultReason);
            Assert.True(double.IsNaN(without.LostPieceLength) && double.IsNaN(without.FilledPieceLength));
            Assert.Equal(None, without.ResultLosses);

            MeshRobustRepair strict = Repair(given, Cube());
            strict.RefuseOpenSurfaces = true;
            Assert.True(strict.Apply(), strict.ResultReason);
            Assert.Equal(Open, strict.ResultLosses);
        }

        // a result that is marked for its area keeps the flags it has: they say which kind of surface is most of the loss
        [Fact]
        public void AMarkForTheArea_StaysAsItIs()
        {
            DMesh3 given = Join(Cube(), Box(0, 0, 1.3, 1, 1, 1.32), Sheet(0.2));
            MeshRobustRepair r = Repair(given, Cube()), refused = Repair(given, Cube());
            r.MaxLostSurfaceShare = 1;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.LostSurfaceShare > MeshRobustRepair.LostSurfaceMarkShare);
            Assert.Equal(Outer, r.ResultLosses);
            // (refused, as more than a tenth is gone, the result says the same)
            Assert.False(refused.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, refused.ResultReason);
            Assert.Equal(r.ResultLosses, refused.ResultLosses);
            Assert.Equal(r.LostPieceLength, refused.LostPieceLength);
        }

        // count open sheets of 0.01 by 0.01 above the cube, each far shorter than LostPieceMarkLength
        static DMesh3 Specks(int count, double side = 0.01)
        {
            var m = new DMesh3();
            for (int i = 0; i < count; ++i) {
                double x = 0.05 + 0.03 * (i % 30), y = 0.05 + 0.03 * (i / 30);
                int a = m.AppendVertex(new Vector3d(x, y, 1.1)), b = m.AppendVertex(new Vector3d(x + side, y, 1.1)), c = m.AppendVertex(new Vector3d(x + side, y + side, 1.1)), d = m.AppendVertex(new Vector3d(x, y + side, 1.1));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            return m;
        }

        // the same with closed boxes of 0.006, so small and so near to the cube that LostSolidLength does not see them
        static DMesh3 SmallBoxes(int count)
        {
            var m = new DMesh3();
            for (int i = 0; i < count; ++i)
                MeshEditor.Append(m, Box(0.05 + 0.03 * (i % 30), 0.05 + 0.03 * (i / 30), 1.004, 0.056 + 0.03 * (i % 30), 0.056 + 0.03 * (i / 30), 1.01));
            return m;
        }

        [Fact]
        public void ManySmallLosses_AreMarkedTogether()
        {
            // (100 of 1e-4 beside an area of 6)
            MeshRobustRepair sheets = Run(Join(Cube(), Specks(100)), Cube()), solids = Run(Join(Cube(), SmallBoxes(40)), Cube());
            foreach (MeshRobustRepair r in new[] { sheets, solids }) {
                Assert.InRange(r.LostSurfaceShare, MeshRobustRepair.SmallLossMarkShare, 0.5 * MeshRobustRepair.LostSurfaceMarkShare);
                Assert.True(r.LostPieceLength < MeshRobustRepair.LostPieceMarkLength);
            }
            Assert.Equal(Open, sheets.ResultLosses);
            Assert.True(sheets.LostSurfaceShare == sheets.LostOpenSurfaceShare);
            Assert.Equal(Outer, solids.ResultLosses);
        }

        [Fact]
        public void FewSmallLosses_AreNotMarked()
        {
            foreach (DMesh3 lost in new[] { Specks(50), SmallBoxes(20) }) {
                MeshRobustRepair r = Run(Join(Cube(), lost), Cube());
                Assert.InRange(r.LostSurfaceShare, 0.5 * MeshRobustRepair.SmallLossMarkShare, 0.9 * MeshRobustRepair.SmallLossMarkShare);
                // (a solid part that is gone has a mark of its own, however small it is)
                bool solid = r.LostOpenSurfaceShare == 0;
                Assert.Equal(solid ? MeshRobustRepair.Losses.Body : None, r.ResultLosses);
                Assert.Equal(solid ? 20 : 0, r.PartsChanged);
            }
        }

        // both kinds below the limit, together above it: the larger one
        [Fact]
        public void TwoKindsOfSmallLosses_GiveTheLargerOne()
        {
            MeshRobustRepair open = Run(Join(Cube(), Specks(50), SmallBoxes(10)), Cube()), solid = Run(Join(Cube(), Specks(30), SmallBoxes(20)), Cube());
            foreach (MeshRobustRepair r in new[] { open, solid }) {
                Assert.True(r.LostSurfaceShare > MeshRobustRepair.SmallLossMarkShare);
                Assert.True(Math.Max(r.LostOpenSurfaceShare, r.LostSurfaceShare - r.LostOpenSurfaceShare) < MeshRobustRepair.SmallLossMarkShare);
            }
            // (the boxes are solids that are gone, too: only a mark for their surface says so already)
            Assert.Equal(Open | MeshRobustRepair.Losses.Body, open.ResultLosses);
            Assert.Equal(Outer, solid.ResultLosses);
        }

        // small sheets that are gone do not hide that solids are
        [Theory]
        [InlineData(1)]
        [InlineData(10)]
        [InlineData(20)]
        public void SmallLossesOfSheets_DoNotHideALostSolid(int boxes)
        {
            MeshRobustRepair r = Run(Join(Cube(), Specks(100), SmallBoxes(boxes)), Cube());
            Assert.True(r.LostSurfaceShare < MeshRobustRepair.LostSurfaceMarkShare);
            Assert.Equal(boxes, r.PartsChanged);
            Assert.Equal(Open | MeshRobustRepair.Losses.Body, r.ResultLosses);
        }

        // the mark is all that small losses change: the same mesh, status and next step as without it, also where open surfaces are refused
        [Fact]
        public void SmallLossesTogether_ChangeOnlyTheMark()
        {
            DMesh3 given = Join(Cube(), Specks(100));
            MeshRobustRepair with = Run(given, Cube()), without = Run(given, Cube(), mark: false), inner = Repair(given, Cube());
            inner.NoLostPieces = true;
            Assert.True(inner.Apply(), inner.ResultReason);
            Assert.True(with.Mesh.IsSameMesh(without.Mesh, true));
            Assert.Equal((without.ResultPath, without.ResultReason, None), (with.ResultPath, with.ResultReason, without.ResultLosses));
            Assert.Equal((inner.NextStep, None), (with.NextStep, inner.ResultLosses));
            MeshRobustRepair strict = Repair(given, Cube());
            strict.RefuseOpenSurfaces = true;
            Assert.True(strict.Apply(), strict.ResultReason);
            Assert.Equal(Open, strict.ResultLosses);
        }

        // an open file, where a large loss names the next step
        [Fact]
        public void SmallLossesTogether_NameNoNextStep()
        {
            DMesh3 open = Cube();
            open.RemoveTriangle(0);
            MeshRobustRepair small = new MeshRobustRepair(Join(open, Specks(100))), large = new MeshRobustRepair(Join(open, Specks(100, 0.028)));
            Assert.True(small.Apply(), small.ResultReason);
            Assert.True(large.Apply(), large.ResultReason);
            Assert.InRange(small.LostSurfaceShare, MeshRobustRepair.SmallLossMarkShare, 0.5 * MeshRobustRepair.LostSurfaceMarkShare);
            Assert.True(large.LostSurfaceShare > MeshRobustRepair.LostSurfaceMarkShare);
            Assert.Equal((Open, ""), (small.ResultLosses, small.NextStep));
            Assert.Equal((Open, MeshRobustRepair.NextStepWrapInput), (large.ResultLosses, large.NextStep));
        }

        [Fact]
        public void SmallLossesTogether_AreNamedBesideAFilledGap()
        {
            // (the gap of AFilledGap_IsNarrowSpace_AndNoLostSurface)
            MeshRobustRepair r = Run(Join(TwoBoxes(0.1), Specks(150)), Filled());
            Assert.InRange(r.LostSurfaceShare, MeshRobustRepair.SmallLossMarkShare, 0.5 * MeshRobustRepair.LostSurfaceMarkShare);
            Assert.Equal(Open | Narrow, r.ResultLosses);
        }

        [Theory, MemberData(nameof(Frames))]
        public void ManySmallLosses_InEveryFrame_AndTwice(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (DMesh3 lost in new[] { Specks(100), SmallBoxes(40) }) {
                DMesh3 given = Join(Cube(), lost);
                MeshRobustRepair b = Run(given, Cube()), r = Repair(Invariance.Transformed(given, s), Invariance.Transformed(Cube(), s));
                for (int run = 0; run < 2; ++run) {
                    r.Mesh = Invariance.Transformed(given, s);
                    Assert.True(r.Apply(), r.ResultReason);
                    // (at 5.7e6 the coordinates of a box of 6e-6 are too coarse to tell for all its sides what is solid: some also count as open)
                    Assert.True(r.ResultLosses.HasFlag(b.ResultLosses), r.ResultLosses.ToString());
                    if (s.IsExact)
                        Assert.Equal((b.ResultLosses, b.LostSurfaceShare, b.LostOpenSurfaceShare), (r.ResultLosses, r.LostSurfaceShare, r.LostOpenSurfaceShare));
                }
                r.RepairF = null;
                r.Mesh = Invariance.Transformed(Cube(), s);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(None, r.ResultLosses);
            }
        }

        public static TheoryData<string> Frames() { var d = new TheoryData<string>(); foreach (Similarity s in Similarity.All()) d.Add(s.Name); return d; }

        [Theory, MemberData(nameof(Frames))]
        public void InEveryFrame_AndTwice(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach ((DMesh3 given, DMesh3 result) in new[] { (Join(Cube(), Bar(0.2)), Cube()), (TwoBoxes(0.1), Filled()) }) {
                MeshRobustRepair b = Run(given, result), r = Repair(Invariance.Transformed(given, s), Invariance.Transformed(result, s));
                for (int run = 0; run < 2; ++run) {
                    r.Mesh = Invariance.Transformed(given, s);
                    Assert.True(r.Apply(), r.ResultReason);
                    Assert.Equal(b.ResultLosses, r.ResultLosses);
                    if (s.IsExact) {
                        Assert.Equal(b.LostPieceLength, r.LostPieceLength);
                        Assert.Equal(b.FilledPieceLength, r.FilledPieceLength);
                    } else {    // (lengths are shares of the axis aligned bounds, which a rotation changes, and the rays are fixed)
                        Assert.InRange(r.LostPieceLength, 0.6 * b.LostPieceLength, 1.2 * b.LostPieceLength);
                        Assert.InRange(r.FilledPieceLength, 0.6 * b.FilledPieceLength, 1.2 * b.FilledPieceLength);
                    }
                }
                // (nothing stays for the next input)
                r.RepairF = null;
                r.Mesh = Invariance.Transformed(Cube(), s);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(None, r.ResultLosses);
                Assert.False(r.LostPieceLength > 0 || r.FilledPieceLength > 0);
            }
        }

        [Fact]
        public void ParallelEqualsSerial()
        {
            foreach ((DMesh3 given, DMesh3 result) in new[] { (Join(Cube(), Bar(0.2), Bar(0.15, 0.1, 0.8)), Cube()), (TwoBoxes(0.1), Filled()) }) {
                MeshRobustRepairLostPieces.Piece gone, filled, gone2, filled2;
                Assert.True(MeshRobustRepairLostPieces.Longest(given, result, () => false, out gone, out filled, parallel: false));
                Assert.True(gone.Length + filled.Length > 0.1);
                for (int i = 0; i < 3; ++i) {
                    Assert.True(MeshRobustRepairLostPieces.Longest(given, result, () => false, out gone2, out filled2));
                    Assert.Equal(gone, gone2);
                    Assert.Equal(filled, filled2);
                }
            }
        }

        [Fact]
        public void ACancel_EndsTheMarkOnly()
        {
            DMesh3 given = Join(Cube(), Bar(0.2));
            Assert.False(MeshRobustRepairLostPieces.Longest(given, Cube(), () => true, out _, out _));
            // the first question in the mark is answered with yes
            MeshRobustRepair r = Repair(given, Cube());
            int asked = 0;
            r.CancelF = () => r.PhaseMilliseconds.ContainsKey("lost_surface") && ++asked > 1;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(asked > 1);
            Assert.True(double.IsNaN(r.LostPieceLength) && double.IsNaN(r.FilledPieceLength));
            // (the share of the area was known before the cancel)
            Assert.InRange(r.LostSurfaceShare, MeshRobustRepair.SmallLossMarkShare, 0.5 * MeshRobustRepair.LostSurfaceMarkShare);
            Assert.Equal(Outer, r.ResultLosses);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRobustRepairLostPiecesTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRobustRepairLostPiecesTests
            {
                /// <summary>
                /// a file whose lost surface is nearly all inside other bodies: winding numbers and rays are asked for a few samples of each place first. Asked for each sample, the mark took 4 to 5 times as
                /// long as the whole repair before it; now about half as long (the best of three runs)
                /// </summary>
                [Fact]
                public void OverlappingBodies_TakeLittleTime()
                {
                    var parts = new DMesh3[12];
                    var random = new Random(7);
                    for (int i = 0; i < parts.Length; ++i) {
                        parts[i] = new Sphere3Generator_NormalizedCube() { Radius = 0.3 + 0.1 * random.NextDouble(), EdgeVertices = 12 }.Generate().MakeDMesh();
                        MeshTransforms.Translate(parts[i], random.NextDouble(), random.NextDouble(), random.NextDouble());
                    }
                    double best = double.PositiveInfinity;
                    for (int run = 0; run < 3; ++run) {
                        var r = new MeshRobustRepair(Join(parts));
                        var time = System.Diagnostics.Stopwatch.StartNew();
                        Assert.True(r.Apply());
                        Assert.Equal(None, r.ResultLosses);
                        double mark = r.PhaseMilliseconds["lost_pieces"];
                        best = Math.Min(best, mark / (time.Elapsed.TotalMilliseconds - mark));
                    }
                    Assert.True(best < 1.8, "the mark takes " + best + " times as long as the repair");
                }
            }
        }

        // ---- the shortcuts (#4428): the same answers as when each sample is asked each question

        static void SameWithoutShortcuts(DMesh3 given, DMesh3 result, bool askFilled = true)
        {
            Assert.True(MeshRobustRepairLostPieces.Longest(given, result, () => false, out var gone, out var filled, 0, askFilled, shortcuts: false));
            Assert.True(MeshRobustRepairLostPieces.Longest(given, result, () => false, out var goneNow, out var filledNow, 0, askFilled));
            Assert.Equal((gone.Length, gone.OfSolid, filled.Length), (goneNow.Length, goneNow.OfSolid, filledNow.Length));
        }

        static DMesh3 Turned(DMesh3 m, System.Random r)
        {
            MeshTransforms.Rotate(m, m.CachedBounds.Center, new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized, 360 * r.NextDouble()));
            return m;
        }

        [Theory]
        [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)] [InlineData(6)]
        public void Shortcuts_GiveTheSameAnswers(int seed)
        {
            var r = new System.Random(seed);
            DMesh3 a = Turned(Box(0, 0, 0, 1, 0.8, 0.5), r), b = Turned(Box(0.3, 0.2, 0.2, 1.2, 0.9, 0.9), r), bar = Turned(Bar(0.3), r), given = Join(a, b, bar, Turned(Sheet(0.3), r));
            var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute());
            SameWithoutShortcuts(given, union.Result);
            // (moved by about the limit of what is lost: some patches are half in, half out)
            DMesh3 moved = new DMesh3(union.Result);
            MeshTransforms.Translate(moved, new Vector3d(0.002, 0.0015, 0.001) * r.NextDouble() * Diagonal(given));
            SameWithoutShortcuts(given, moved);
            // (an open result has no sides)
            foreach (int t in System.Linq.Enumerable.ToArray(moved.TriangleIndices()))
                if (r.Next(4) == 0)
                    moved.RemoveTriangle(t);
            SameWithoutShortcuts(given, moved);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Shortcuts_GiveTheSameAnswers_ForAFilledGap(bool askFilled)
        {
            SameWithoutShortcuts(Join(TwoBoxes(0.05), Turned(Bar(0.3), new System.Random(1))), Filled(), askFilled);
        }

        // a wall that goes through the opening of a bowl and touches none of it: far from the result all along, and yet its lower end is inside
        [Fact]
        public void AnOpenResult_HasNoSides()
        {
            DMesh3 bowl = Cube();
            foreach (int t in System.Linq.Enumerable.ToArray(bowl.TriangleIndices()))
                if (bowl.GetTriNormal(t).z > 0.5)
                    bowl.RemoveTriangle(t);
            DMesh3 given = Join(bowl, Box(0.3, 0.3, 0.2, 0.7, 0.4, 1.8));
            SameWithoutShortcuts(given, bowl);
            Assert.True(MeshRobustRepairLostPieces.Longest(given, bowl, () => false, out var gone, out _));
            Assert.InRange(gone.Length * Diagonal(given), 0.7, 1.4);
        }

        // a large sheet above the cube, between many hidden ones in the order of the triangles: the first look at each cell sees only hidden ones
        [Fact]
        public void ALargePieceAmongHiddenSurfaces_IsFound()
        {
            DMesh3 At(double z)
            {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0.2, 0.2, z)), b = m.AppendVertex(new Vector3d(0.5, 0.2, z)), c = m.AppendVertex(new Vector3d(0.5, 0.5, z)), d = m.AppendVertex(new Vector3d(0.2, 0.5, z));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
                return m;
            }
            var parts = new System.Collections.Generic.List<DMesh3>() { Cube() };
            for (int i = 0; i < 21; ++i)
                parts.Add(At(i == 8 ? 1.0145 : 0.989 - 0.0001 * i));
            // (at some heights the sheet and the hidden ones share the cells of the first look)
            for (int i = 0; i < 6; ++i) {
                DMesh3 given = Join(parts.ToArray()), cube = Cube();
                MeshTransforms.Translate(given, new Vector3d(0, 0, 0.0058 * i));
                MeshTransforms.Translate(cube, new Vector3d(0, 0, 0.0058 * i));
                SameWithoutShortcuts(given, cube, false);
                Assert.True(MeshRobustRepairLostPieces.Longest(given, cube, () => false, out var gone, out _, 0, false));
                Assert.InRange(gone.Length * Diagonal(given), 0.38, 0.45);
            }
        }

        // a repair of a small model asks a few dozen times whether to stop: 736 questions made a test that cancels at each of them take 23 s (#4428)
        [Fact]
        public void TheCallerIsNotAsked_ForSamplesThatNeedNoQuestion()
        {
            DMesh3 given = Join(Box(0, 0, 0, 1, 1, 1), Box(2, 0, 0, 3, 1, 1));
            int asked = 0;
            Assert.True(MeshRobustRepairLostPieces.Longest(given, given, () => { System.Threading.Interlocked.Increment(ref asked); return false; }, out _, out _));
            DMesh3 moved = new DMesh3(given);
            MeshTransforms.Translate(moved, new Vector3d(0.001, 0, 0));
            asked = 0;
            Assert.True(MeshRobustRepairLostPieces.Longest(given, moved, () => { System.Threading.Interlocked.Increment(ref asked); return false; }, out _, out _));
            Assert.InRange(asked, 3, 40);
        }

        // the samples of single triangles: one that lies across the end of the result, needles, and one with a corner far outside of its longest edge's middle
        [Fact]
        public void MarkFar_IsWhatEachSampleSays()
        {
            var r = new System.Random(7);
            var buffers = new MeshRobustRepairLostPieces.Buffers();
            DMesh3 result = Join(Cube(), Box(1.001, 0, 0, 1.6, 0.4, 0.3));
            var tree = new DMeshAABBTree3(result, true);
            int near = 0, far = 0, inPatches = 0, outPatches = 0;
            for (int i = 0; i < 120; ++i) {
                var m = new DMesh3();
                Vector3d P() { return new Vector3d(2 * r.NextDouble() - 0.2, 1.4 * r.NextDouble() - 0.2, r.Next(2) == 0 ? 1.0 : 1.004 * r.NextDouble()); }
                Vector3d a = P(), b = P(), c = i % 3 == 0 ? a + 0.6 * (b - a) + 0.004 * r.NextDouble() * Vector3d.AxisY : P();
                if (i % 2 == 0)
                    a.z = b.z = c.z = 1 + 0.004 * r.NextDouble();
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                MeshRobustRepairLostPieces.Rows rows = MeshRobustRepairLostPieces.rows_of(m, 0, 2 * MeshRobustRepairLostPieces.Spacing * MeshRobustRepairLostPieces.Pitch);
                sbyte[] each = new sbyte[rows.Count], patches = new sbyte[rows.Count];
                var patch = new int[rows.Count];
                var inside = new bool[rows.Count];
                MeshRobustRepairLostPieces.mark_far(rows, tree, 0.004, each, () => false, eachSample: true);
                MeshRobustRepairLostPieces.mark_far(rows, tree, 0.004, patches, () => false, patch: patch);
                Assert.Equal(each, patches);
                // (what is kept of them: those that are lost, in their order; the buffers are those of the triangle before)
                MeshRobustRepairLostPieces.LostSamples kept = MeshRobustRepairLostPieces.lost_samples(m, 0, rows.Pitch, tree, 0.004, buffers, () => false, false);
                int next = 0;
                var before = new int[rows.Count + 1];     // lost ones before each
                for (int k = 0; k < rows.Count; ++k)
                    before[k + 1] = before[k] + each[k];
                for (int s = 0; s < rows.Strips; ++s)
                    for (int k = rows.First[s]; k < rows.First[s + 1]; ++k)
                        if (each[k] == 1) {
                            Assert.Equal(rows.Sample(s, k), kept.Points[next]);
                            Assert.Equal(rows.AreaIn(s), kept.Areas[next]);
                            Assert.Equal(patch[k] < 0, kept.Patch[next] < 0);
                            if (patch[k] >= 0)
                                Assert.Equal(before[patch[k]], kept.Patch[next]);
                            ++next;
                        }
                Assert.Equal(next, kept.Points == null ? 0 : kept.Points.Count);
                for (int s = 0; s < rows.Strips; ++s)
                    for (int k = rows.First[s]; k < rows.First[s + 1]; ++k) {
                        Vector3d p = rows.Sample(s, k);
                        Assert.Equal(tree.FindNearestTriangle(p, out _, 0.004) == DMesh3.InvalidID ? 1 : 0, each[k]);
                        if (each[k] == 0 || patch[k] < 0)
                            continue;
                        // (all of a patch lies on the side of its first sample)
                        Assert.True(patch[k] <= k && patch[patch[k]] == patch[k]);
                        inside[k] = System.Math.Abs(tree.WindingNumber(p)) > 0.5;
                        Assert.Equal(inside[patch[k]], inside[k]);
                        if (inside[k]) ++inPatches; else ++outPatches;
                    }
                foreach (sbyte e in each)
                    if (e == 0) ++near; else ++far;
            }
            Assert.True(near > 5000 && far > 5000 && inPatches > 5000 && outPatches > 5000, near + " " + far + " " + inPatches + " " + outPatches);
        }

        [Fact]
        public void ARay_IsStoppedByTheSameQuestion_WhateverWasHitBefore()
        {
            var r = new System.Random(5);
            DMesh3 m = Join(Cube(), Turned(Box(1.5, 0, 0, 2, 0.5, 0.5), r), Sheet(0.4));
            var tree = new DMeshAABBTree3(m, true);
            int hits = 0, hit = DMesh3.InvalidID;
            for (int i = 0; i < 3000; ++i) {
                var ray = new Ray3d(new Vector3d(4 * r.NextDouble() - 1, 3 * r.NextDouble() - 1, 3 * r.NextDouble() - 1), new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized);
                bool any = tree.HitsAnyTriangle(ray, ref hit);
                Assert.Equal(tree.FindNearestHitTriangle(ray) != DMesh3.InvalidID, any);
                Assert.Equal(any, tree.HitsAnyTriangle(ray));
                Assert.True(any == false || MeshQueries.TriangleIntersection(m, hit, ray).Result == IntersectionResult.Intersects);
                hits += any ? 1 : 0;
            }
            Assert.InRange(hits, 300, 2700);
        }
    }
}
