using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests.SheetExt;
using Xunit;
using Roles = System.Collections.Generic.List<g3.ExactMeshBoolean.InputRole>;
using Modes = gs.SolidBooleanPipeline.SheetExtensionModes;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Sheets of the width of the workpiece, and sheets and workpieces with triangles without area as they come from a closed T-junction (#3930): neither the
    /// ends of the outer edge on the surface nor such a triangle is a contact, and a flat sheet has no curvature
    /// </summary>
    public class MeshSheetExtensionStitchedPartsTests
    {
        static DMesh3 Triangles(Vector3d[] v, params int[] t)
        {
            var m = new DMesh3();
            foreach (Vector3d p in v) m.AppendVertex(p);
            for (int i = 0; i < t.Length; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            return m;
        }

        static DMesh3 Sheet(double x0, double x1, double y0, double y1, double z)
            => Triangles(new[] { new Vector3d(x0, y0, z), new Vector3d(x1, y0, z), new Vector3d(x1, y1, z), new Vector3d(x0, y1, z) }, 0, 1, 2, 0, 2, 3);

        // a cut that is closed and clean, with this volume (of the part above the sheet)
        static MeshSheetExtension AssertCut(DMesh3 sheet, DMesh3 workpiece, double volume, double tolerance = 1e-9)
        {
            var op = new MeshSheetExtension { Sheet = sheet, Workpiece = workpiece };
            Assert.True(op.Compute(), op.Status + " " + op.Error);
            Assert.True(op.Report.Extended);
            Assert.True(op.Report.NewTriangles > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Report.Cut));
            Assert.InRange(Math.Abs(SheetRunner.Volume(op.Report.Cut)) / volume, 1 - tolerance, 1 + tolerance);
            return op;
        }

        // the frames that keep the sides of the sheet exactly in the faces of the box: no rotation
        public static IEnumerable<object[]> StraightFrames => Similarity.All().Where(s => s.Name.Contains("rotated") == false).Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(StraightFrames))]
        public void ASheetOfTheWidthOfTheBox_WithOneRimEdge_IsExtended(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double shortBy in new[] { 0.1, 0.5, 3 })
                foreach (double left in new double[] { 0, -5 })
                    AssertCut(Invariance.Transformed(Sheet(left, 60, -10, 100 - shortBy, 15), s), Invariance.Transformed(SheetGeometry.Box(0, 0, 0, 60, 100, 40), s), 60 * 100 * 25 * Math.Pow(s.Scale, 3), 1e-9 + s.Resolution(100));
        }

        [Fact]
        public void ASheetOfTheWidthOfTheBox_IsExtendedInThePipeline_AndScalesBitForBit()
        {
            Func<Similarity, DMesh3> run = s => {
                var p = new SolidBooleanPipeline(new List<DMesh3> { Invariance.Transformed(SheetGeometry.Box(0, 0, 0, 60, 100, 40), s), Invariance.Transformed(Sheet(0, 60, -10, 99.5, 15), s) }, ExactMeshBoolean.Operations.Difference) {
                    SheetExtension = Modes.StatedSheets,
                    InputRoles = new Roles(new[] { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet })
                };
                Assert.True(p.Compute(), p.Status + " " + p.Error);
                return p.Result;
            };
            DMesh3 one = run(Similarity.Identity);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(one));
            Assert.InRange(SheetRunner.Volume(one), 60 * 100 * 25 * (1 - 1e-9), 60 * 100 * 25 * (1 + 1e-9));
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                Assert.Equal("", Invariance.Difference(one, Invariance.MappedBack(run(s), s)));
        }

        // the box with a T-junction on the face y = 100 where the sheet at z = 15 leaves it: the triangle (3, 4, 10) without area closes it
        static DMesh3 StitchedBox(bool stitched)
        {
            DMesh3 m = Triangles(new[] {
                new Vector3d(0, 0, 0), new Vector3d(60, 0, 0), new Vector3d(60, 100, 0), new Vector3d(0, 100, 0), new Vector3d(0, 0, 40), new Vector3d(60, 0, 40), new Vector3d(60, 100, 40), new Vector3d(0, 100, 40),
                new Vector3d(20, 100, 0), new Vector3d(20, 100, 40), new Vector3d(20, 100, stitched ? 12 : 13) },
                0, 3, 8, 0, 8, 2, 0, 2, 1, 4, 5, 6, 4, 6, 9, 4, 9, 7, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5, 0, 1, 5, 0, 5, 4, 8, 10, 2, 10, 6, 2, 10, 9, 6);
            if (stitched) { m.AppendTriangle(3, 7, 9); m.AppendTriangle(3, 9, 8); m.AppendTriangle(8, 9, 10); }
            else { m.AppendTriangle(3, 7, 10); m.AppendTriangle(7, 9, 10); m.AppendTriangle(3, 10, 8); }
            Assert.True(m.IsClosed());
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AWorkpieceWithAClosedTJunctionOnTheExitFace_IsCutLikeThePlainOne(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (bool stitched in new[] { false, true })
                AssertCut(Invariance.Transformed(Sheet(-10, 70, -10, 99, 15), s), Invariance.Transformed(StitchedBox(stitched), s), 60 * 100 * 25 * Math.Pow(s.Scale, 3), 1e-9 + s.Resolution(100));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AFlatSheetWithAClosedTJunctionAtTheRim_HasNoCurvature(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double off in new[] { 0, 5e-12 })
                AssertNoCurvature(s, off);
        }

        // off: how far the point on the joint is above the panels, as rounding to some 12 digits leaves it (the triangle there stands upright then)
        static void AssertNoCurvature(Similarity s, double off)
        {
            // two panels, joined at x = 20 with a point more on the left one: closed by (4, 6, 5), next to the rim y = 99
            var points = new[] { new Vector3d(-10, -10, 15), new Vector3d(20, -10, 15), new Vector3d(70, -10, 15), new Vector3d(70, 99, 15), new Vector3d(20, 99, 15), new Vector3d(20, 97, 15 + off), new Vector3d(20, 90, 15), new Vector3d(-10, 99, 15) };
            DMesh3 sheet = Triangles(points, 0, 1, 6, 0, 6, 7, 7, 6, 5, 7, 5, 4, 1, 2, 6, 6, 2, 3, 6, 3, 4, 4, 5, 6);
            var op = new MeshSheetExtension { Sheet = Invariance.Transformed(sheet, s), Workpiece = Invariance.Transformed(SheetGeometry.Box(0, 0, 0, 60, 100, 40), s) };
            Assert.True(op.Diagnose());
            Assert.InRange(op.Report.Runs.Single().MaxDelta, op.DeltaMin - 1e-6, op.DeltaMin + 1e-6);
            AssertCut(op.Sheet, op.Workpiece, 60 * 100 * 25 * Math.Pow(s.Scale, 3), 1e-9 + s.Resolution(100));
        }

        [Fact]
        public void ABendBehindAClosedTJunction_IsStillSeen()
        {
            // the two panels meet at 40 degrees along x = 20, only from y = 90 to the rim, once with the T-junction and once without it: the same turning
            double c = Math.Cos(40 * MathUtil.Deg2Rad), h = Math.Sin(40 * MathUtil.Deg2Rad);
            var delta = new List<double>();
            foreach (bool stitched in new[] { false, true }) {
                Func<double, double, Vector3d> right = (x, y) => new Vector3d(20 + x * c, y, 15 + x * h);
                var points = new[] { new Vector3d(-10, -10, 15), new Vector3d(20, -10, 15), right(50, 90), right(50, 99), new Vector3d(20, 99, 15), new Vector3d(20, 97, 15), new Vector3d(20, 90, 15), new Vector3d(-10, 99, 15) };
                DMesh3 sheet = stitched ? Triangles(points, 0, 1, 6, 0, 6, 7, 7, 6, 5, 7, 5, 4, 6, 2, 3, 6, 3, 4, 4, 5, 6) : Triangles(points, 0, 1, 6, 0, 6, 7, 7, 6, 5, 7, 5, 4, 6, 2, 3, 6, 3, 5, 5, 3, 4);
                var op = new MeshSheetExtension { Sheet = sheet, Workpiece = SheetGeometry.Box(0, 0, 0, 60, 100, 80) };
                Assert.True(op.Diagnose());
                delta.Add(op.Report.Runs.Max(r => r.MaxDelta));
            }
            Assert.True(delta[0] > 0.0501);
            Assert.InRange(delta[1] / delta[0], 0.9, 1.1);
        }

        // the sheet z = 15 up to y = 95 with a row of triangles of this height at the rim, which rises by the slope
        static DMesh3 LowRow(double low, double slope, int columns, Func<Vector3d, Vector3d> place)
        {
            var m = new DMesh3();
            for (int i = 0; i <= columns; ++i) {
                double x = -5 + 70.0 * i / columns;
                foreach (Vector3d p in new[] { new Vector3d(x, -10, 15), new Vector3d(x, 40, 15), new Vector3d(x, 95 - low, 15), new Vector3d(x, 95, 15 + slope * low) })
                    m.AppendVertex(place(p));
            }
            for (int i = 0; i < columns; ++i)
                for (int j = 0; j < 3; ++j) {
                    int a = 4 * i + j;
                    m.AppendTriangle(a, a + 4, a + 5);
                    m.AppendTriangle(a, a + 5, a + 1);
                }
            return m;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(3)]
        public void ARowOfVeryLowTrianglesAtTheRim_DoesNotTiltTheStrip(int columns)
        {
            // at map coordinates the normals of the row are turned by rounding: by any angle at 1e-9, by some 1e-3 at 1e-6. The strip continues the triangles behind it
            var offset = new Vector3d(500000.3, 5000000.7, 100.1);
            int turned = 0;
            foreach (double angle in new double[] { 10, 28, 50, 77, 120, 163 })
                foreach (double low in new[] { 1e-9, 2e-9, 5e-9, 2e-8, 1e-7, 1e-6, 1e-5 }) {
                    var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle);
                    Func<Vector3d, Vector3d> place = p => turn * p + offset;
                    DMesh3 sheet = LowRow(low, 0, columns, place), box = SheetGeometry.Box(0, 0, 0, 60, 100, 40);
                    foreach (int vid in box.VertexIndices().ToList())
                        box.SetVertex(vid, place(box.GetVertex(vid)));
                    foreach (int tid in sheet.TriangleIndices())
                        turned += sheet.GetTriNormal(tid).Dot(turn * Vector3d.AxisZ) < 0.9999 ? 1 : 0;
                    MeshSheetExtension op = AssertCut(sheet, box, 60 * 100 * 25, 1e-7);
                    Assert.InRange(op.Report.Runs.Single().MaxDelta, op.DeltaMin - 1e-6, op.DeltaMin + 1e-3);      // a flat sheet: no curvature
                }
            Assert.True(turned > 0);
        }

        [Fact]
        public void ARowOfVeryLowTrianglesAtTheRim_OfASheetWithARidge_ContinuesTheFaceBehindEachOfThem()
        {
            // the two faces of the sheet rise by 0.05 to the ridge at x = 30
            var offset = new Vector3d(500000.3, 5000000.7, 100.1);
            foreach (double angle in new double[] { 10, 28, 50 })
                foreach (double low in new[] { 1e-9, 1e-8, 1e-7 }) {
                    var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle);
                    Func<Vector3d, Vector3d> place = p => turn * p + offset;
                    DMesh3 sheet = LowRow(low, 0, 2, p => place(p + 0.05 * (35 - Math.Abs(p.x - 30)) * Vector3d.AxisZ)), box = SheetGeometry.Box(0, 0, 0, 60, 100, 40);
                    foreach (int vid in box.VertexIndices().ToList())
                        box.SetVertex(vid, place(box.GetVertex(vid)));
                    AssertCut(sheet, box, 100 * (60 * 25 - 0.05 * (60 * 35 - 30 * 30)), 1e-7);
                }
        }

        [Fact]
        public void TwoRowsOfVeryLowTrianglesAtTheRim_ContinueTheTrianglesBehindBoth()
        {
            var offset = new Vector3d(500000.3, 5000000.7, 100.1);
            foreach (double angle in new double[] { 10, 28, 50 })
                foreach (double low in new[] { 1e-9, 1e-8, 1e-7 }) {
                    var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle);
                    // (the row in the middle moves to twice the height of the last one)
                    DMesh3 sheet = LowRow(low, 0, 2, p => turn * (p.y == 40 ? new Vector3d(p.x, 95 - 2 * low, p.z) : p) + offset), box = SheetGeometry.Box(0, 0, 0, 60, 100, 40);
                    foreach (int vid in box.VertexIndices().ToList())
                        box.SetVertex(vid, turn * box.GetVertex(vid) + offset);
                    AssertCut(sheet, box, 60 * 100 * 25, 1e-7);
                }
        }

        [Fact]
        public void ATriangleWithoutAreaAtTheRim_IsNoReasonToCallTheStripTurned()
        {
            // the point in the middle of the upper rim edge belongs to a triangle of its own
            foreach (double angle in new double[] { 28, 77, 120 }) {
                var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle);
                DMesh3 sheet = new DMesh3(), box = SheetGeometry.Box(0, 0, 0, 60, 100, 40);
                foreach (var p in new[] { new Vector3d(-5, -10, 20), new Vector3d(65, -10, 20), new Vector3d(65, 99, 20), new Vector3d(-5, 99, 20), new Vector3d(30, 99, 20) })
                    sheet.AppendVertex(turn * p);
                foreach (Index3i t in new[] { new Index3i(0, 1, 4), new Index3i(1, 2, 4), new Index3i(3, 0, 4), new Index3i(4, 2, 3) })
                    sheet.AppendTriangle(t);
                foreach (int vid in box.VertexIndices().ToList())
                    box.SetVertex(vid, turn * box.GetVertex(vid));
                AssertCut(sheet, box, 60 * 100 * 20);
            }
        }

        [Fact]
        public void ARowOfVeryLowTrianglesThatRises_IsContinuedAsItRises()
        {
            // (rounding can turn these triangles by 2e-3, a tenth of what they rise by)
            DMesh3 sheet = LowRow(1e-10, 0.02, 2, p => p);
            AssertCut(sheet, SheetGeometry.Box(0, 0, 0, 60, 100, 40), 60 * (100 * 25 - 5 * 5 * 0.02 / 2), 1e-7);
        }

        [Fact]
        public void WhereNothingIsExtended_TheRelativeUncertaintyIsZero()
        {
            var op = new MeshSheetExtension { Sheet = Sheet(-10, 70, -10, 110, 15), Workpiece = SheetGeometry.Box(0, 0, 0, 60, 100, 40) };
            for (int i = 0; i < 2; ++i) {
                Assert.True(op.Compute());
                Assert.False(op.Report.Extended);
                Assert.Equal(0, op.Report.U);
                Assert.Equal(0, op.Report.URelativeToWorkpiece);
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshSheetExtensionStitchedPartsTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshSheetExtensionStitchedPartsTests
            {
                [Fact]
                public void ASheetOfVeryLowTrianglesOnly_IsNotSearchedAsAWholeForEachRimEdge()
                {
                    // some micrometres at map coordinates: every triangle is as low as the rounding, none has a neighbour with a normal
                    const int n = 120;
                    const double size = 1e-6;
                    Func<double, double, double, Vector3d> place = (x, y, z) => size * new Vector3d(x, y, z) + new Vector3d(500000.3, 5000000.7, 100.1);
                    var sheet = new DMesh3();
                    for (int i = 0; i <= n; ++i)
                        for (int j = 0; j <= n; ++j)
                            sheet.AppendVertex(place(-5 + 70.0 * i / n, -10 + 105.0 * j / n, 15));
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            int a = i * (n + 1) + j;
                            sheet.AppendTriangle(a, a + n + 1, a + n + 2);
                            sheet.AppendTriangle(a, a + n + 2, a + 1);
                        }
                    DMesh3 box = SheetGeometry.Box(0, 0, 0, 60, 100, 40);
                    foreach (int vid in box.VertexIndices().ToList()) {
                        Vector3d p = box.GetVertex(vid);
                        box.SetVertex(vid, place(p.x, p.y, p.z));
                    }
                    var watch = System.Diagnostics.Stopwatch.StartNew();
                    new MeshSheetExtension { Sheet = sheet, Workpiece = box }.Compute();
                    Assert.True(watch.Elapsed.TotalSeconds < 5, watch.Elapsed.ToString());      // (a second; 9 with the search)
                }
            }
        }
    }
}
