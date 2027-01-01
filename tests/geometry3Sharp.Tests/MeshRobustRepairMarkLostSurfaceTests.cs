using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.MarkLostSurface / ResultLosses (#3248): a result that lost a thin wall on the outside is marked, also where the derived tolerance
    /// of MeasureLostArea (2 grid cells after a Solidify) hides the loss; a right result is not, on a closed input and after a fallback.
    /// </summary>
    public class MeshRobustRepairMarkLostSurfaceTests
    {
        readonly ITestOutputHelper o;
        public MeshRobustRepairMarkLostSurfaceTests(ITestOutputHelper output) { o = output; }

        static DMesh3 Box(Vector3d c, Vector3d half) { return new TrivialBox3Generator() { Box = new Box3d(c, half) }.Generate().MakeDMesh(); }

        static DMesh3 Sphere(double radius, int n)
        {
            return new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
        }

        // a unit box and a closed plate of 0.004 thickness, 0.04 above it: thinner than a cell of the grid (0.036), and nearer to the box than 2 cells
        internal static DMesh3 BoxWithThinPlate()
        {
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 1.042), new Vector3d(.5, .5, .002)));
            return m;
        }

        static DMesh3 BoxWithInteriorWall()
        {
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .05, .5)));
            return m;
        }

        // an open sheet through the face x = 1 of a unit box, from 0.1 inside to height outside: no solid keeps it
        static DMesh3 BoxWithFin(double height)
        {
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            int a = m.AppendVertex(new Vector3d(0.9, 0.5, 0)), b = m.AppendVertex(new Vector3d(1 + height, 0.5, 0));
            int c = m.AppendVertex(new Vector3d(1 + height, 0.5, 1)), d = m.AppendVertex(new Vector3d(0.9, 0.5, 1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        static DMesh3 SphereWithHole(int n)
        {
            DMesh3 m = Sphere(1, n);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).z > 0.97).ToList())
                m.RemoveTriangle(t, true, false);
            Assert.False(m.IsClosed());
            return m;
        }

        // the grid is the only stage: no repair result, no exact resolve, no wrap; its volume check is off, so that it returns what it lost
        static readonly Action<MeshRobustRepair> GridOnly = r => {
            r.RepairF = m => new DMesh3(); r.ExactResolve = false; r.AlphaWrapFallback = false; r.CheckLostComponents = false; r.MinVolumeIoU = 0;
        };

        static MeshRobustRepair Run(DMesh3 mesh, Action<MeshRobustRepair> configure = null, bool mark = true)
        {
            // (the marks of large losses are looked at here: what MaxLostSurfaceShare refuses is in MeshRobustRepairMaxLostSurfaceTests)
            var r = new MeshRobustRepair(mesh) { MarkLostSurface = mark, MaxLostSurfaceShare = 1 };
            configure?.Invoke(r);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        static string Bits(DMesh3 m)
        {
            return string.Join(";", m.VertexIndices().Select(v => {
                Vector3d p = m.GetVertex(v);
                return BitConverter.DoubleToInt64Bits(p.x) + "," + BitConverter.DoubleToInt64Bits(p.y) + "," + BitConverter.DoubleToInt64Bits(p.z);
            })) + "|" + string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()));
        }

        [Fact]
        public void ThinPlateLostByTheGrid_IsMarked_WhereTheDerivedToleranceHidesIt()
        {
            var r = Run(BoxWithThinPlate(), c => { GridOnly(c); c.SolidifyResolution = 48; c.MeasureLostArea = true; });
            o.WriteLine($"path {r.ResultPath} share {r.LostSurfaceShare} derived {r.LostOutsideShare} tolerance {r.UsedLostAreaTolerance}");
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.True(MeshMeasurements.BoundsT(r.Mesh, r.Mesh.TriangleIndices()).Max.z < 1.02, "the plate is lost");
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
            Assert.InRange(r.LostSurfaceShare, 0.24, 0.27);      // the plate: 2.016 of 8.016
            Assert.True(r.LostOutsideShare < MeshRobustRepair.LostSurfaceMarkShare, "the report at its derived tolerance does not see it");
        }

        [Theory]
        [InlineData(60)]
        [InlineData(600)]
        public void ThinPlateLost_IsMarked_AlsoWithAPartFarAway(double distance)
        {
            // the diagonal of the scene would give a limit of 0.06 or 0.6: the lost plate is 0.044 above the box
            DMesh3 m = BoxWithThinPlate();
            MeshEditor.Append(m, Box(new Vector3d(distance, 0.5, 0.5), new Vector3d(.5, .5, .5)));
            DMesh3 lost = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            MeshEditor.Append(lost, Box(new Vector3d(distance, 0.5, 0.5), new Vector3d(.5, .5, .5)));
            var r = Run(m, c => { GridOnly(c); c.RepairF = x => lost; });
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
            Assert.Equal(2.016 / 14.016, r.LostSurfaceShare, 6);
            // the same file as loose triangles: its parts, not its triangles, give the limit
            var soup = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                m.GetTriVertices(t, ref a, ref b, ref c);
                soup.AppendTriangle(soup.AppendVertex(a), soup.AppendVertex(b), soup.AppendVertex(c));
            }
            Assert.Equal(r.LostSurfaceShare, Run(soup, c => { GridOnly(c); c.RepairF = x => lost; }).LostSurfaceShare, 12);
        }

        [Fact]
        public void TheLargestPart_GivesTheLimit_NotTheFirst()
        {
            // a small box first, then the body, whose top is 0.001 lower in the result: within 0.1 % of the body's diagonal (0.0017), not of the small box's
            DMesh3 small = Box(new Vector3d(60, 0, 0), new Vector3d(.05, .05, .05)), m = new DMesh3(small), result = new DMesh3(small);
            MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5)));
            MeshEditor.Append(result, Box(new Vector3d(0.5, 0.5, 0.4995), new Vector3d(.5, .5, .4995)));
            var r = Run(m, c => { GridOnly(c); c.RepairF = x => result; });
            Assert.Equal(0.0, r.LostSurfaceShare);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        [Fact]
        public void LooseTriangles_AreOnePart_NotMeasuredByTheirOwnSize()
        {
            // the surface lies 0.002 outside the result: within 0.1 % of the sphere's diagonal (3.46), not of a triangle's (at most 0.3)
            DMesh3 ball = Sphere(1, 12), soup = new DMesh3(), result = Sphere(0.998, 12), box = Box(new Vector3d(60, 0, 0), new Vector3d(.5, .5, .5));
            foreach (int t in ball.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                ball.GetTriVertices(t, ref a, ref b, ref c);
                soup.AppendTriangle(soup.AppendVertex(a), soup.AppendVertex(b), soup.AppendVertex(c));
            }
            MeshEditor.Append(soup, box);
            MeshEditor.Append(result, box);
            var r = Run(soup, c => { GridOnly(c); c.RepairF = x => result; });
            Assert.Equal(0.0, r.LostSurfaceShare);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        [Fact]
        public void TheLimit_FollowsTheInput_NotTheResult()
        {
            // a rod of 0.5 % of the area makes the input 21 long and is lost; the top of the box is 0.01 lower: within 0.1 % of the input's
            // diagonal, not of the result's
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            MeshEditor.Append(m, Box(new Vector3d(11, 0.5, 0.5), new Vector3d(10, 2e-4, 2e-4)));
            DMesh3 result = Box(new Vector3d(0.5, 0.5, 0.495), new Vector3d(.5, .5, .495));
            var r = Run(m, c => { GridOnly(c); c.RepairF = x => result; });
            Assert.InRange(r.LostSurfaceShare, 0.004, 0.006);
            // (the rod has the mark by its length alone)
            Assert.InRange(r.LostPieceLength, 0.9, 1);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
        }

        [Fact]
        public void ThinPlateKept_IsNotMarked()
        {
            var r = Run(BoxWithThinPlate());
            Assert.Equal(1.004, MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x, 6);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.Equal(0.0, r.LostSurfaceShare);
        }

        [Fact]
        public void RightResults_AreNotMarked()
        {
            // closed inputs: clean, and with an interior wall that is dropped by design
            var closed = Run(Sphere(1, 12));
            Assert.Equal(MeshRobustRepair.Losses.None, closed.ResultLosses);
            Assert.Equal(0.0, closed.LostSurfaceShare);
            var wall = Run(BoxWithInteriorWall(), c => c.MeasureLostArea = true);
            Assert.True(wall.LostAreaShare > 0.2, "the wall's faces are lost, " + wall.LostAreaShare);
            Assert.Equal(MeshRobustRepair.Losses.None, wall.ResultLosses);
            Assert.True(wall.LostSurfaceShare < 0.001, "share " + wall.LostSurfaceShare);
            // a hole that the repair closes: nothing of the input is gone
            var hole = Run(SphereWithHole(12));
            Assert.Equal(MeshRobustRepair.Losses.None, hole.ResultLosses);
            Assert.True(hole.LostSurfaceShare < 0.001, "share " + hole.LostSurfaceShare);
        }

        [Fact]
        public void RightFallbackResult_IsNotMarked()
        {
            // the grid at its default resolution: every wall is there, the surface is the contour's
            foreach (Func<DMesh3> make in new Func<DMesh3>[] { () => Sphere(1, 12), () => SphereWithHole(12), BoxWithInteriorWall }) {
                var r = Run(make(), GridOnly);
                o.WriteLine($"path {r.ResultPath} share {r.LostSurfaceShare}");
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
                Assert.False(double.IsNaN(r.LostSurfaceShare));
                Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            }
        }

        [Fact]
        public void TheLimitIsOnePercentOfTheInputsArea()
        {
            // a repair that drops a small cube of side s beside the unit cube: the lost share is s^2 / (1 + s^2)
            foreach (double side in new double[] { 0.0995, 0.101 }) {
                DMesh3 large = Box(Vector3d.Zero, new Vector3d(.5, .5, .5));
                var input = new DMesh3(large);
                MeshEditor.Append(input, Box(new Vector3d(1, 0, 0), new Vector3d(side / 2, side / 2, side / 2)));
                var r = new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None, MarkLostSurface = true, RepairF = m => new DMesh3(large), NoCompletion = true };
                r.PassThroughCleanParts = false;
                Assert.False(r.Apply());        // (a lost part; the mark is measured all the same)
                Assert.Equal(12, r.Mesh.TriangleCount);
                Assert.Equal(side * side / (1 + side * side), r.LostSurfaceShare, 12);
                Assert.Equal(side > 0.1005 ? MeshRobustRepair.Losses.OuterSurface : MeshRobustRepair.Losses.None, r.ResultLosses);
            }
        }

        [Theory]
        [InlineData(0.8e-3, false)]
        [InlineData(1.2e-3, true)]
        public void TheToleranceIsATenthOfAPercentOfTheDiagonal(double relative, bool marked)
        {
            // a repair that returns the unit box with its top (a sixth of the area) lower by the given part of the diagonal
            double d = relative * Math.Sqrt(3);
            var r = Run(Box(Vector3d.Zero, new Vector3d(.5, .5, .5)), c => {
                c.PassThroughCleanParts = false;
                c.RepairF = m => Box(new Vector3d(0, 0, -d / 2), new Vector3d(.5, .5, .5 - d / 2));
            });
            Assert.Equal(0.5 - d, MeshMeasurements.BoundsT(r.Mesh, r.Mesh.TriangleIndices()).Max.z, 9);
            Assert.Equal(marked ? MeshRobustRepair.Losses.OuterSurface : MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.InRange(r.LostSurfaceShare, marked ? 0.16 : 0.0, marked ? 0.17 : 0.0);
        }

        [Fact]
        public void OnByDefault_ALostWallAndALostSheetAreMarked()
        {
            var wall = new MeshRobustRepair(BoxWithThinPlate()) { MaxLostSurfaceShare = 1 };
            GridOnly(wall);
            wall.SolidifyResolution = 48;
            Assert.True(wall.Apply(), wall.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wall.Mesh));
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, wall.ResultLosses);
            Assert.InRange(wall.LostSurfaceShare, 0.24, 0.27);
            var sheet = new MeshRobustRepair(BoxWithFin(1)) { MaxLostSurfaceShare = 1 };
            Assert.True(sheet.Apply(), sheet.ResultReason);
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, sheet.ResultLosses);
            // a clean input is passed through: measured, nothing lost
            var clean = new MeshRobustRepair(Box(Vector3d.Zero, new Vector3d(.5, .5, .5)));
            Assert.True(clean.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, clean.ResultLosses);
            Assert.Equal(0.0, clean.LostSurfaceShare);
        }

        [Fact]
        public void SwitchedOff_NothingIsMeasured_AndTheMarkChangesNoOtherOutput()
        {
            foreach (Action<MeshRobustRepair> configure in new Action<MeshRobustRepair>[] { c => { }, c => c.MeasureLostArea = true }) {
                var off = Run(BoxWithFin(1), configure, mark: false);
                var on = Run(BoxWithFin(1), configure);
                Assert.True(double.IsNaN(off.LostSurfaceShare));
                Assert.Equal(MeshRobustRepair.Losses.None, off.ResultLosses);
                Assert.Equal(MeshRobustRepair.Losses.OpenSurface, on.ResultLosses);
                Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
                Assert.Equal(off.ResultReason, on.ResultReason);
                Assert.Equal(off.ResultPath, on.ResultPath);
                // (the report of MeasureLostArea, NaN without it)
                Assert.Equal(off.LostArea, on.LostArea);
                Assert.Equal(off.LostOutsideShare, on.LostOutsideShare);
                Assert.Equal(off.UsedLostAreaTolerance, on.UsedLostAreaTolerance);
                Assert.Equal(off.LostTriangleIds, on.LostTriangleIds);
            }
        }

        [Fact]
        public void Reuse_RepeatedRuns_GiveTheSameShare_AndASwitchedOffRunResets()
        {
            var r = Run(BoxWithFin(1));
            double first = r.LostSurfaceShare;
            Assert.Equal(1.0 / 7.1, first, 2);
            Assert.Equal(first, r.LostOpenSurfaceShare);
            // the result as input: nothing is lost
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.Equal(0.0, r.LostSurfaceShare);
            r.Mesh.Copy(BoxWithFin(1));
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, r.ResultLosses);
            Assert.Equal(BitConverter.DoubleToInt64Bits(first), BitConverter.DoubleToInt64Bits(r.LostSurfaceShare));
            r.MarkLostSurface = false;
            r.Mesh.Copy(BoxWithFin(1));
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.True(double.IsNaN(r.LostSurfaceShare) && double.IsNaN(r.LostOpenSurfaceShare));
        }

        [Fact]
        public void EmptyInput_AndACancel_AreNotMeasured_TheCancelledMarkKeepsTheSuccess()
        {
            var empty = new MeshRobustRepair(new DMesh3()) { MarkLostSurface = true };
            empty.Apply();
            Assert.Equal(MeshRobustRepair.Losses.None, empty.ResultLosses);
            Assert.True(double.IsNaN(empty.LostSurfaceShare));

            // (ResultPath is set just before the mark; every stage before it runs to its end)
            var r = new MeshRobustRepair(BoxWithFin(1)) { MarkLostSurface = true, MaxLostSurfaceShare = 1 };
            r.CancelF = () => r.ResultPath != MeshRobustRepair.ResultPaths.None;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.Equal(Bits(Run(BoxWithFin(1), mark: false).Mesh), Bits(r.Mesh));
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.True(double.IsNaN(r.LostSurfaceShare));
            Assert.True(r.CutShortByCancel);      // (the success lacks the mark: the caller can tell)

            r = new MeshRobustRepair(BoxWithFin(1)) { MarkLostSurface = true, MaxLostSurfaceShare = 1 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.False(r.CutShortByCancel);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ACancelAtTheNestingCheck_IsNoSuccess(bool mark)
        {
            // a ball inside a ball, both outward, and a box across the outer wall: refused, because the two readings of the inner ball differ
            Func<MeshRobustRepair> make = () => {
                DMesh3 m = Sphere(0.5, 6);
                MeshEditor.Append(m, Sphere(0.46, 6));
                MeshEditor.Append(m, Box(new Vector3d(0.5, 0, 0), new Vector3d(.1, .1, .1)));
                return new MeshRobustRepair(m) { MarkLostSurface = mark };
            };
            var plain = make();
            int polls = 0;
            // (ResultPath is set after the stages and before the nesting check: the first poll after it is that of the check)
            plain.CancelF = () => { polls += plain.ResultPath != MeshRobustRepair.ResultPaths.None ? 1 : 0; return false; };
            Assert.False(plain.Apply());
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, plain.ResultReason);
            Assert.True(polls >= 1);
            var r = make();
            r.CancelF = () => r.ResultPath != MeshRobustRepair.ResultPaths.None;
            Assert.False(r.Apply());
            Assert.Equal("cancelled", r.ResultReason);
            Assert.Equal(plain.ResultPath, r.ResultPath);
            Assert.True(double.IsNaN(r.LostSurfaceShare));
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        [Fact]
        public void AFalseApplyThatLeavesAResult_IsMarkedToo()
        {
            // a repair that drops a small separate sphere: Apply() is false (a lost part) with the large one in Mesh
            DMesh3 large = Sphere(1, 12), small = Sphere(0.15, 12);
            MeshTransforms.Translate(small, new Vector3d(3, 0, 0));
            var input = new DMesh3(large);
            MeshEditor.Append(input, small);
            var r = new MeshRobustRepair(input) { WrapInput = MeshRobustRepair.InputWraps.None, RepairF = m => new DMesh3(large), MarkLostSurface = true, NoCompletion = true };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostSeparatePart, r.ResultReason);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.None, r.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
            Assert.Equal(0.0225 / 1.0225, r.LostSurfaceShare, 9);
        }

        // a repair result in place of the repair's own, with no other stage and no pass-through
        static MeshRobustRepair With(DMesh3 input, DMesh3 result)
        {
            var r = new MeshRobustRepair(input) { MarkLostSurface = true };
            GridOnly(r);
            r.PassThroughCleanParts = false;
            r.RepairF = m => new DMesh3(result);
            r.Apply();
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
            return r;
        }

        [Fact]
        public void AnOpenSheetAndAWall_HaveTheirOwnFlags()
        {
            DMesh3 box = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            // the wall alone, reversed too
            DMesh3 plate = BoxWithThinPlate(), reversed = new DMesh3(box), turned = Box(new Vector3d(0.5, 0.5, 1.042), new Vector3d(.5, .5, .002));
            turned.ReverseOrientation();
            MeshEditor.Append(reversed, turned);
            foreach (DMesh3 m in new DMesh3[] { plate, reversed }) {
                var wall = With(m, box);
                Assert.Equal(MeshRobustRepair.Losses.OuterSurface, wall.ResultLosses);
                Assert.Equal(2.016 / 8.016, wall.LostSurfaceShare, 9);
                Assert.Equal(0.0, wall.LostOpenSurfaceShare);
            }
            // the sheet alone, and both
            var fin = With(BoxWithFin(1), box);
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, fin.ResultLosses);
            Assert.Equal(fin.LostSurfaceShare, fin.LostOpenSurfaceShare);
            DMesh3 two = BoxWithFin(1);
            MeshEditor.Append(two, Box(new Vector3d(0.5, 0.5, 1.042), new Vector3d(.5, .5, .002)));
            var both = With(two, box);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface | MeshRobustRepair.Losses.OpenSurface, both.ResultLosses);
            Assert.Equal(2.016 / 9.116, both.LostSurfaceShare - both.LostOpenSurfaceShare, 9);
        }

        [Theory]
        [InlineData(0.09, 0.034, 4)]
        [InlineData(0.075, 0.049, 16 | 4)]    // (LostSolidLength marks the cube too)
        public void TwoSmallLosses_TogetherAboveTheLimit_SetTheLargerOne(double side, double height, int flag)
        {
            // of an area of about 6.2: a cube of 6 * side^2 and a sheet of 1 * height outside the box, each below 1 % alone
            DMesh3 box = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5)), m = BoxWithFin(height);
            MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 2), new Vector3d(side / 2, side / 2, side / 2)));
            var r = With(m, box);
            o.WriteLine($"share {r.LostSurfaceShare} open {r.LostOpenSurfaceShare}");
            Assert.True(r.LostOpenSurfaceShare <= 0.01 && r.LostSurfaceShare - r.LostOpenSurfaceShare <= 0.01 && r.LostSurfaceShare > 0.01);
            Assert.Equal((MeshRobustRepair.Losses)flag, r.ResultLosses);
        }

        [Fact]
        public void SurfaceThatTheGridMoved_IsNotGone_AsLongAsTheSolidBehindItIsThere()
        {
            // a turned box on a coarse grid: the contour cuts its edges and corners by more than 0.1 % of the diagonal
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(.5, .5, .5));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 33));
            var r = Run(m, c => { GridOnly(c); c.PassThroughCleanParts = false; c.SolidifyResolution = 16; });
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            double tol = MeshRobustRepair.LostSurfaceMarkTolerance * MeshRepairMetrics.LargestPartDiagonal(m);
            MeshRobustRepairLostArea.Report rep = MeshRobustRepairLostArea.Measure(m, r.Mesh, tol);
            o.WriteLine($"outside {rep.LostOutsideArea / rep.InputArea} share {r.LostSurfaceShare} cell {r.Solidify.UsedCellSize}");
            Assert.True(rep.LostOutsideArea / rep.InputArea > 0.02, "the surface moved, " + rep.LostOutsideArea / rep.InputArea);
            Assert.True(r.LostSurfaceShare < 0.002, "share " + r.LostSurfaceShare);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        [Fact]
        public void ALostBoss_IsGone_AlsoWithTheBodyBelowIt()
        {
            // a boss of 0.4 x 0.4 x 0.2 on the unit box: half way from its top through the body is solid in the result, just below the top is not
            DMesh3 box = Box(Vector3d.Zero, new Vector3d(.5, .5, .5)), m = new DMesh3(box);
            MeshEditor.Append(m, Box(new Vector3d(0, 0, 0.6), new Vector3d(.2, .2, .1001)));
            var r = With(m, box);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
            Assert.InRange(r.LostSurfaceShare, 0.07, 0.08);      // its top and sides, 0.48 of 6.64
        }

        [Fact]
        public void AFaceBetweenTwoSolids_IsGone_IfOneOfThemIs()
        {
            // two boxes face to face; the upper one is gone, and the lower one is lower by 0.02, which the stage may do
            DMesh3 input = Box(new Vector3d(0, 0, 0), new Vector3d(.5, .5, .5));
            MeshEditor.Append(input, Box(new Vector3d(0, 0, 1), new Vector3d(.5, .5, .5)));
            DMesh3 result = Box(new Vector3d(0, 0, -0.01), new Vector3d(.5, .5, .49));
            MeshRobustRepairLostArea.Report r = MeshRobustRepairLostArea.Measure(input, result, 1e-3, true, null, true, 0.05);
            o.WriteLine($"lost {r.LostOutsideArea} moved {r.MovedArea}");
            Assert.InRange(r.LostOutsideArea, 6.99, 7.1);       // 6 of the upper box and 1 of the lower
            Assert.InRange(r.MovedArea, 0, 0.1);                // at most the strip of 0.02 around the lower box
            Assert.Equal(0.0, r.LostOpenArea);
        }

        [Fact]
        public void UnchangedTriangles_AreNotMeasured_AndTheShareIsTheSame()
        {
            DMesh3 input = BoxWithFin(1), result = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            MeshRobustRepairLostArea.Report all = MeshRobustRepairLostArea.Measure(input, result, 1e-3), some = MeshRobustRepairLostArea.Measure(input, result, 1e-3, true, null, true, 1e-3);
            Assert.Equal(BitConverter.DoubleToInt64Bits(all.LostOutsideArea), BitConverter.DoubleToInt64Bits(some.LostOutsideArea));
            Assert.Equal(all.InputArea, some.InputArea);
            Assert.True(some.Samples > 0 && some.Samples < all.Samples / 2, some.Samples + " of " + all.Samples);
            MeshRobustRepairLostArea.Report serial = MeshRobustRepairLostArea.Measure(input, result, 1e-3, false, null, true, 1e-3);
            Assert.Equal(BitConverter.DoubleToInt64Bits(some.LostOpenArea), BitConverter.DoubleToInt64Bits(serial.LostOpenArea));
            Assert.Equal(0, MeshRobustRepairLostArea.Measure(result, new DMesh3(result), 1e-3, true, null, true, 1e-3).Samples);
            // (the same corners in another order are the other side of the triangle: its surface is there as well)
            DMesh3 turned = new DMesh3(result);
            turned.ReverseOrientation();
            Assert.Equal(0, MeshRobustRepairLostArea.Measure(result, turned, 1e-3, true, null, true, 1e-3).Samples);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SamplesInsideAClosedResult_AreAskedNoDistance_AndTheSharesStay(bool openResult)
        {
            // a box with an interior wall, a fin and a plate above it: the result keeps the box alone, 0.01 lower on top
            DMesh3 input = BoxWithInteriorWall(), result = Box(new Vector3d(0.5, 0.5, 0.495), new Vector3d(.5, .5, .495));
            MeshEditor.Append(input, BoxWithFin(1));
            MeshEditor.Append(input, BoxWithThinPlate());
            if (openResult)
                result.RemoveTriangle(result.TriangleIndices().First(), true, false);
            Assert.Equal(!openResult, result.IsClosed());
            foreach (double tol in new[] { 1e-3, 0.02 }) {
                MeshRobustRepairLostArea.Report all = MeshRobustRepairLostArea.Measure(input, result, tol), some = MeshRobustRepairLostArea.Measure(input, result, tol, true, null, true, 1e-3);
                Assert.True(all.LostOutsideArea > 1 && all.LostArea > all.LostOutsideArea + 0.9);
                Assert.Equal(BitConverter.DoubleToInt64Bits(all.LostOutsideArea), BitConverter.DoubleToInt64Bits(some.LostOutsideArea));
                Assert.Equal(all.Samples, all.Distances);
                if (openResult)
                    Assert.Equal(some.Samples, some.Distances);
                else
                    Assert.InRange(some.Distances, 1, some.Samples - 16);
                MeshRobustRepairLostArea.Report serial = MeshRobustRepairLostArea.Measure(input, result, tol, false, null, true, 1e-3);
                Assert.Equal(BitConverter.DoubleToInt64Bits(some.LostOutsideArea), BitConverter.DoubleToInt64Bits(serial.LostOutsideArea));
                Assert.Equal(BitConverter.DoubleToInt64Bits(some.LostOpenArea), BitConverter.DoubleToInt64Bits(serial.LostOpenArea));
            }
        }

        // the search up to the tolerance only: the same areas bit for bit, also where a distance is the tolerance itself or next to it
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheShortSearch_GivesTheSameAreas(bool openResult)
        {
            DMesh3 input = BoxWithInteriorWall(), result = Box(new Vector3d(0.5, 0.5, 0.495), new Vector3d(.5, .5, .495));
            MeshEditor.Append(input, BoxWithFin(1));
            MeshEditor.Append(input, BoxWithThinPlate());
            if (openResult)
                result.RemoveTriangle(result.TriangleIndices().First(), true, false);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 a = new DMesh3(input), b = new DMesh3(result);
                foreach (DMesh3 m in new[] { a, b })
                    foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
                foreach (double tol in new[] { 0, 1e-3, 0.01 * (1 - 1e-15), 0.01, 0.01 * (1 + 1e-15), 0.02 })
                    foreach (bool classify in new[] { false, true }) {
                        MeshRobustRepairLostArea.Report full = MeshRobustRepairLostArea.Measure(a, b, tol * sim.Scale, true, null, classify, 0.05 * sim.Scale),
                            quick = MeshRobustRepairLostArea.Measure(a, b, tol * sim.Scale, true, null, classify, 0.05 * sim.Scale, farthest: false);
                        Assert.True(full.LostOutsideArea > 0);
                        Assert.Equal(new[] { full.LostOutsideArea, full.LostOpenArea, full.MovedArea, full.LayerArea }, new[] { quick.LostOutsideArea, quick.LostOpenArea, quick.MovedArea, quick.LayerArea });
                        Assert.Equal(0, quick.MaxDistance);
                        if (classify == false) {
                            Assert.Equal(full.LostArea, quick.LostArea);
                            Assert.Equal(full.LostTriangles, quick.LostTriangles);
                        }
                    }
            }
        }

        [Fact]
        public void AnInsideOutClosedResult_HasNoInside_ForTheFasterOrderToo()
        {
            DMesh3 input = BoxWithInteriorWall(), result = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(.5, .5, .5));
            result.ReverseOrientation();
            MeshRobustRepairLostArea.Report all = MeshRobustRepairLostArea.Measure(input, result, 1e-3), some = MeshRobustRepairLostArea.Measure(input, result, 1e-3, true, null, true, 1e-3);
            Assert.True(all.LostOutsideArea > 0.9, all.LostOutsideArea.ToString());
            Assert.Equal(BitConverter.DoubleToInt64Bits(all.LostOutsideArea), BitConverter.DoubleToInt64Bits(some.LostOutsideArea));
        }

        [Fact]
        public void ManyLostSamples_OnlySomeAreLookedAt_TheSharesStay()
        {
            // a ball and an open square, both gone, with more samples than are looked at one by one
            DMesh3 kept = Sphere(1, 12), ball = Sphere(1, 40), input = new DMesh3(kept);
            MeshTransforms.Translate(ball, new Vector3d(4, 0, 0));
            MeshEditor.Append(input, ball);
            const int n = 100;
            var square = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    square.AppendVertex(new Vector3d(-4 + 3.0 * i / n, 3.0 * j / n, 0.3));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int v = i * (n + 1) + j;
                    square.AppendTriangle(v, v + n + 1, v + n + 2);
                    square.AppendTriangle(v, v + n + 2, v + 1);
                }
            MeshEditor.Append(input, square);
            int calls = 0;
            MeshRobustRepairLostArea.Report r = MeshRobustRepairLostArea.Measure(input, kept, 1e-3, false, () => { calls++; return false; }, true, 1e-3);
            o.WriteLine($"samples {r.Samples} lost {r.LostOutsideArea} open {r.LostOpenArea} moved {r.MovedArea} calls {calls}");
            Assert.True(r.Samples > 3 * MeshRobustRepairLostArea.MaxSorted / 2, "samples " + r.Samples);
            Assert.InRange(r.LostOpenArea, 9 * 0.98, 9 * 1.02);
            Assert.Equal(0.0, r.MovedArea);
            MeshRobustRepairLostArea.Report parallel = MeshRobustRepairLostArea.Measure(input, kept, 1e-3, true, null, true, 1e-3);
            Assert.Equal(BitConverter.DoubleToInt64Bits(r.LostOpenArea), BitConverter.DoubleToInt64Bits(parallel.LostOpenArea));
            // the looking at asks for a cancel as well, and stops
            int plain = 0;
            MeshRobustRepairLostArea.Measure(input, kept, 1e-3, false, () => { plain++; return false; });
            Assert.True(calls >= plain + 16, calls + " and " + plain);
            int left = calls;
            Assert.Null(MeshRobustRepairLostArea.Measure(input, kept, 1e-3, false, () => --left == 0, true, 1e-3));
        }

        [Fact]
        public void LooseTriangles_AreSortedWithoutTheFullSum()
        {
            // two balls and an open square, every triangle by itself: the full winding number has a term for each of them (#4425, 83 of 177 s of a repair). One ball stays, and one is gone
            // (each a little smaller: edges in the same place would cancel, and leave only those of the square to sum over)
            Func<DMesh3, DMesh3> loose = m => {
                var r = new DMesh3();
                foreach (int t in m.TriangleIndices()) {
                    Vector3d c = m.GetTriCentroid(t);
                    Func<int, int> add = k => r.AppendVertex(c + (1 - 1e-13) * (m.GetTriVertex(t, k) - c));
                    r.AppendTriangle(add(0), add(1), add(2));
                }
                return r;
            };
            DMesh3 kept = Sphere(1, 14), gone = Sphere(1, 14), input = loose(kept);
            MeshTransforms.Translate(gone, new Vector3d(4, 0, 0));
            MeshEditor.Append(input, loose(gone));
            DMesh3 square = new GriddedRectGenerator() { Width = 3, Height = 3, EdgeVertices = 9 }.Generate().MakeDMesh();
            MeshTransforms.Translate(square, new Vector3d(-4, 0, 0.3));
            MeshEditor.Append(input, loose(square));
            ExactWindingCache.DirectSums = 0;
            MeshRobustRepairLostArea.Report r1 = MeshRobustRepairLostArea.Measure(input, kept, 1e-3, false, null, true, 1e-3);
            long full = ExactWindingCache.DirectSums;
            o.WriteLine($"triangles {input.TriangleCount} samples {r1.Samples} lost {r1.LostOutsideArea} open {r1.LostOpenArea} moved {r1.MovedArea} full sums {full}");
            Assert.True(input.TriangleCount >= SolidBooleanPipeline.ResultCheck.WindingNumber.FastTerms);
            // (the square; and a little of the ball, where a ray through its centre leaves exactly between two triangles)
            Assert.InRange(r1.LostOpenArea, 9.0 - 1e-6, 9.2);
            Assert.InRange(r1.LostOutsideArea, 9 + 12, 9 + 4 * Math.PI);
            Assert.Equal(0.0, r1.MovedArea);
            Assert.True(full < 0.05 * r1.Samples, full + " full sums");
            MeshRobustRepairLostArea.Report parallel = MeshRobustRepairLostArea.Measure(input, kept, 1e-3, true, null, true, 1e-3);
            Assert.Equal(new[] { r1.LostOutsideArea, r1.LostOpenArea, r1.MovedArea, r1.LayerArea }, new[] { parallel.LostOutsideArea, parallel.LostOpenArea, parallel.MovedArea, parallel.LayerArea });
        }

        [Fact]
        public void ALostPartBetweenCornersThatAreKept_IsMeasured()
        {
            // a wedge between two boxes with all its corners at corners of the boxes: the corners are in the result, its triangles are not
            DMesh3 result = Box(new Vector3d(0, 0, 0), new Vector3d(.5, .5, .5)), wedge = new DMesh3();
            MeshEditor.Append(result, Box(new Vector3d(3, 0, 0), new Vector3d(.5, .5, .5)));
            int a = wedge.AppendVertex(new Vector3d(.5, -.5, .5)), b = wedge.AppendVertex(new Vector3d(.5, .5, .5));
            int c = wedge.AppendVertex(new Vector3d(2.5, .5, .5)), d = wedge.AppendVertex(new Vector3d(2.5, -.5, -.5));
            wedge.AppendTriangle(a, c, b); wedge.AppendTriangle(a, b, d); wedge.AppendTriangle(b, c, d); wedge.AppendTriangle(c, a, d);
            DMesh3 input = new DMesh3(result);
            MeshEditor.Append(input, wedge);
            var r = With(input, result);
            o.WriteLine($"share {r.LostSurfaceShare} open {r.LostOpenSurfaceShare}");
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses);
            Assert.InRange(r.LostSurfaceShare, 0.2, 0.4);
        }

        [Fact]
        public void AShortTubeWithoutEnds_IsAnOpenSheet()
        {
            // a cube without its bottom and top: the winding number at its centre is 2/3, and nowhere half way between its walls more
            DMesh3 kept = Box(new Vector3d(4, 0, 0), new Vector3d(.5, .5, .5)), tube = Box(Vector3d.Zero, new Vector3d(.5, .5, .5));
            foreach (int t in new List<int>(tube.TriangleIndices()))
                if (Math.Abs(tube.GetTriNormal(t).z) > 0.5)
                    tube.RemoveTriangle(t, false);
            DMesh3 input = new DMesh3(kept);
            MeshEditor.Append(input, tube);
            MeshRobustRepairLostArea.Report r = MeshRobustRepairLostArea.Measure(input, kept, 1e-3, true, null, true, 1e-3);
            Assert.Equal(4.0, r.LostOutsideArea, 9);
            Assert.Equal(r.LostOutsideArea, r.LostOpenArea);
        }

        [Fact]
        public void ManyMovedSamples_OnlySomeAreLookedAt_TheMovedAreaStays()
        {
            DMesh3 input = Sphere(1, 80), result = Sphere(0.98, 80);
            MeshRobustRepairLostArea.Report r = MeshRobustRepairLostArea.Measure(input, result, 1e-3, true, null, true, 0.05);
            o.WriteLine($"samples {r.Samples} lost {r.LostOutsideArea} moved {r.MovedArea}");
            Assert.True(r.Samples > 3 * MeshRobustRepairLostArea.MaxSorted / 2, "samples " + r.Samples);
            Assert.Equal(r.InputArea, r.LostOutsideArea, 9);
            Assert.Equal(r.LostOutsideArea, r.MovedArea, 9);
        }

        public static IEnumerable<object[]> Names() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(Names))]
        public void Invariance_TheMarkAndTheShare(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (Func<DMesh3> make in new Func<DMesh3>[] { () => BoxWithFin(1), BoxWithInteriorWall, BoxWithThinPlate }) {
                var b = Run(make());
                var r = Run(Invariance.Transformed(make(), s));
                Assert.Equal(b.ResultLosses, r.ResultLosses);
                if (s.IsExact)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(b.LostSurfaceShare), BitConverter.DoubleToInt64Bits(r.LostSurfaceShare));
                else        // (the tolerance follows the axis aligned box, so a rotated input has another one: other samples at the foot of the fin)
                    Assert.InRange(r.LostSurfaceShare - b.LostSurfaceShare, -0.005, 0.005);
            }
        }
    }
}
