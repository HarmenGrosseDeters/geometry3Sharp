using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.MeasureFilledSpace (#3733): large open space of the input that the result has filled through an opening that was no hole in the surface
    /// </summary>
    public class MeshRobustRepairFilledSpaceTests
    {
        internal static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        static DMesh3 WithoutBottom(DMesh3 m, double z)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriNormal(t).z < -0.9 && m.GetTriCentroid(t).z < z + 1e-9).ToList())
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        internal static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Boolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations operation)
        {
            var op = new ExactMeshBoolean(a, b, operation);
            Assert.True(op.Compute());
            return op.Result;
        }
        internal static DMesh3 Minus(DMesh3 a, DMesh3 b) => Boolean(a, b, ExactMeshBoolean.Operations.Difference);
        internal static DMesh3 Plus(DMesh3 a, DMesh3 b) => Boolean(a, b, ExactMeshBoolean.Operations.Union);

        static double Share(DMesh3 given, DMesh3 result) => MeshRobustRepairFilledOpenings.Share(given, result, null);

        // a room with thick walls and a door
        static DMesh3 Room() => Minus(Minus(Box(0, 0, 0, 6, 5, 4), Box(.3, .3, .3, 5.7, 4.7, 3.7)), Box(-1, 2, .3, .5, 3, 2.5));
        internal static DMesh3 Cup() => Minus(Box(0, 0, 0, 4, 4, 5), Box(.2, .2, .2, 3.8, 3.8, 6));
        // a roof of single sheets, open below, on thick walls that stand inside its edge: the way in lies between the walls
        internal static DMesh3 Attic() => Join(WithoutBottom(Box(0, 0, 3, 8, 6, 5), 3), Minus(Box(1, 1, 0, 7, 5, 3.2), Box(1.3, 1.3, -1, 6.7, 4.7, 4)));
        internal static DMesh3 FilledAttic() => Plus(Box(0, 0, 3, 8, 6, 5), Minus(Box(1, 1, 0, 7, 5, 3.2), Box(1.3, 1.3, -1, 6.7, 4.7, 4)));

        // a roof of single sheets, open below, over a massive block: the way in is the gap of this width all around. The false floor of a filled one ends at the open edge of the roof outside and
        // in the middle of the block's walls inside: 54 % (gap 0.5) to 63 % (gap 2) of the edges of its rim lie at open edges
        internal static DMesh3 Canopy(double gap) => Join(WithoutBottom(Box(0, 0, 3, 8, 6, 5), 3), Box(gap, gap, 0, 8 - gap, 6 - gap, 3.2));
        internal static DMesh3 FilledCanopy(double gap) => Plus(Box(0, 0, 3, 8, 6, 5), Box(gap, gap, 0, 8 - gap, 6 - gap, 3.2));

        [Theory]
        [InlineData(0.5)] [InlineData(1)] [InlineData(1.5)] [InlineData(2)]
        public void AFloorBetweenOpenEdgesAndTheMiddleOfWalls_ClosesNoHole(double gap)
        {
            Assert.InRange(Share(Canopy(gap), FilledCanopy(gap)), 0.05, 0.9);
            Assert.Equal(0, Share(Canopy(gap), Canopy(gap)));
        }

        // over a post of 2.2 x 0.2: 78 % of the edges of the rim lie at open edges, a hole closed almost from edge to edge
        [Fact]
        public void AFloorWithMostOfItsRimAtOpenEdges_ClosesAHole()
        {
            Assert.Equal(0, Share(Canopy(2.9), FilledCanopy(2.9)));
        }

        // the limit of the rule: a body stored without its underside, on legs, is the same shape as a roof over walls. The file does not say that the body is solid, so its floor counts as false too, although the result is right
        [Fact]
        public void ABodyWithoutUndersideOnLegs_CountsAsFilled()
        {
            DMesh3 legs = Join(Join(Box(0.5, 0.5, 0, 1.3, 1.3, 3.5), Box(6.7, 0.5, 0, 7.5, 1.3, 3.5)), Join(Box(0.5, 4.7, 0, 1.3, 5.5, 3.5), Box(6.7, 4.7, 0, 7.5, 5.5, 3.5)));
            Assert.InRange(Share(Join(WithoutBottom(Box(0, 0, 3, 8, 6, 4), 3), legs), Plus(Box(0, 0, 3, 8, 6, 4), legs)), 0.05, 0.9);
        }

        [Theory]
        [InlineData("room filled", 0.005, 0.05)]
        [InlineData("door closed", 0.003, 0.02)]
        [InlineData("cup with a lid", 0.003, 0.02)]
        [InlineData("cup filled", 0.1, 0.5)]
        [InlineData("attic filled", 0.02, 0.6)]
        [InlineData("slot filled", 0, 0)]
        [InlineData("cup as it is", 0, 0)]
        [InlineData("room as it is", 0, 0)]
        [InlineData("box without bottom closed", 0, 0)]
        [InlineData("overlapping parts united", 0, 0)]
        public void FilledSpace_IsSeen_AndAClosedHoleIsNot(string kind, double low, double high)
        {
            DMesh3 box = Box(0, 0, 0, 4, 3, 2), bar = Box(1, 1, 1, 6, 2, 5), given, result;
            switch (kind) {
                case "room filled": given = Room(); result = Box(0, 0, 0, 6, 5, 4); break;
                case "door closed": given = Room(); result = Minus(Box(0, 0, 0, 6, 5, 4), Box(.3, .3, .3, 5.7, 4.7, 3.7)); break;
                case "cup with a lid": given = Cup(); result = Plus(Cup(), Box(0, 0, 4.9, 4, 4, 5)); break;
                case "cup filled": given = Cup(); result = Box(0, 0, 0, 4, 4, 5); break;
                case "attic filled": given = Attic(); result = FilledAttic(); break;
                // (1 % of the diagonal wide and 4 % deep: narrow gaps do not count, not even at their bottom, from where the way up is long enough)
                case "slot filled": given = Minus(Box(0, 0, 0, 6, 6, 4), Box(2.95, -1, 3.62, 3.05, 7, 5)); result = Box(0, 0, 0, 6, 6, 4); break;
                case "cup as it is": given = result = Cup(); break;
                case "room as it is": given = result = Room(); break;
                case "box without bottom closed": given = WithoutBottom(box, 0); result = box; break;
                default: given = Join(box, bar); result = Plus(box, bar); break;
            }
            Assert.InRange(Share(given, result), low, high);
            // (the triangles of the input may be turned any way, stored twice, or share no corners)
            DMesh3 turned = new DMesh3(given);
            turned.ReverseOrientation();
            Assert.InRange(Share(turned, result), low, high);
            Assert.InRange(Share(Soup(given, true), result), low, high);
            Assert.InRange(Share(Soup(given, false, 2e-7 * given.GetBounds().DiagonalLength), result), low, high);     // (corners of neighbours differ by rounding errors)
        }

        // a lid that touches an open edge at a short stretch of its rim only is no closed hole
        [Fact]
        public void AnOpenEdgeAtAPartOfTheRim_MakesNoClosedHole()
        {
            DMesh3 given = Cup();
            given.AppendTriangle(given.AppendVertex(new Vector3d(1.5, .2, 5)), given.AppendVertex(new Vector3d(2.5, .2, 5)), given.AppendVertex(new Vector3d(2, .2, 4.8)));
            Assert.InRange(Share(given, Plus(Cup(), Box(0, 0, 4.9, 4, 4, 5))), 0.003, 0.02);
        }

        // the surface over gaps so narrow that all of it lies at the input is no new surface: a cup under a fine grating may be filled. The cup with a lid beside it counts as before
        [Fact]
        public void TheWayOutThroughAFineGrating_DoesNotCount()
        {
            DMesh3 grating = new DMesh3(), other = Cup(), lidded = Plus(Cup(), Box(0, 0, 4.9, 4, 4, 5));
            for (double x = .2; x < 3.8; x += .04)
                grating.AppendTriangle(grating.AppendVertex(new Vector3d(x, .1, 5)), grating.AppendVertex(new Vector3d(x + .01, .1, 5)), grating.AppendVertex(new Vector3d(x + .005, 3.9, 5)));
            MeshTransforms.Translate(other, 6 * Vector3d.AxisX);
            MeshTransforms.Translate(lidded, 6 * Vector3d.AxisX);
            Assert.InRange(Share(Join(Cup(), grating, other), Join(Box(0, 0, 0, 4, 4, 5), lidded)), 0.001, 0.01);
        }

        static DMesh3 Soup(DMesh3 m, bool twice, double noise = 0)
        {
            var s = new DMesh3();
            var random = new Random(5);
            Func<Vector3d, Vector3d> moved = p => p + noise * new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5);
            foreach (int t in m.TriangleIndices())
                for (int k = 0; k < (twice ? 2 : 1); ++k)
                    s.AppendTriangle(s.AppendVertex(moved(m.GetTriVertex(t, 0))), s.AppendVertex(moved(m.GetTriVertex(t, 1))), s.AppendVertex(moved(m.GetTriVertex(t, 2))));
            return s;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheShare_IsTheSameInEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 given = Cup(), result = Plus(Cup(), Box(0, 0, 4.9, 4, 4, 5));
            double share = Share(Invariance.Transformed(given, sim), Invariance.Transformed(result, sim));
            Assert.InRange(share, 0.003, 0.02);
            if (sim.IsExact)
                Assert.Equal(Share(given, result), share);
        }

        // in parallel, again, and one after the other in another order
        [Theory]
        [InlineData(0)] [InlineData(-1)] [InlineData(17)]
        public void TheShare_IsTheSameInEveryRun(int order)
        {
            DMesh3 given = Cup(), result = Plus(Cup(), Box(0, 0, 4.9, 4, 4, 5));
            double parallel = Share(given, result);
            Assert.Equal(parallel, Share(given, result));
            gParallel.SerialOnThisThread = true;
            try {
                gParallel.SerialOrderOnThisThread = order;
                Assert.Equal(parallel, Share(given, result));
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }

        // through Apply(): the repair itself fills the attic. The option changes no result, and is asked anew in every run
        [Fact]
        public void Apply_ReportsTheFilledAttic_AndChangesNothing()
        {
            var plain = new MeshRobustRepair(Attic()) { RepairF = m => FilledAttic(), MinVolumeIoU = 0 };
            var r = new MeshRobustRepair(Attic()) { RepairF = m => FilledAttic(), MinVolumeIoU = 0, MeasureFilledSpace = true };
            Assert.Equal(plain.Apply(), r.Apply());
            Assert.True(double.IsNaN(plain.FilledSpaceShare));
            Assert.InRange(r.FilledSpaceShare, 0.02, 0.6);
            Assert.Equal("", Invariance.Difference(plain.Mesh, r.Mesh));
            Assert.Equal(plain.ResultLosses, r.ResultLosses);
            Assert.Equal(plain.ResultReason, r.ResultReason);
            // (again on the result: nothing is left to fill)
            r.RepairF = null;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(0.0, r.FilledSpaceShare);
            Assert.True(r.MeasureFilledSpace);
            r.MeasureFilledSpace = false;
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.FilledSpaceShare));
        }

        // a wrap of the file as given comes from another instance: the option stays on, and the number is that of the wrap
        [Fact]
        public void AResultFromAnotherInstance_IsMeasuredToo()
        {
            var sheet = new DMesh3();       // (two walls that meet, without thickness)
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 0, 3), new Vector3d(0, 0, 3), new Vector3d(4, 5, 0), new Vector3d(4, 5, 3) })
                sheet.AppendVertex(v);
            foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(1, 4, 5), new Index3i(1, 5, 2) })
                sheet.AppendTriangle(t);
            var r = new MeshRobustRepair(sheet) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, MeasureFilledSpace = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.True(r.MeasureFilledSpace);
            Assert.Equal(0.0, r.FilledSpaceShare);
        }

        // a repair that fills the attic and loses a sheet: the wrap that replaces it keeps the attic open, and the number is that of the wrap
        [Fact]
        public void TheWrapOfAReplacedRepair_IsMeasured_NotTheRepair()
        {
            DMesh3 m = Attic();
            int a = m.AppendVertex(new Vector3d(9, 1, 0)), b = m.AppendVertex(new Vector3d(9, 5, 0)), c = m.AppendVertex(new Vector3d(9, 5, 5)), d = m.AppendVertex(new Vector3d(9, 1, 5));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            var off = new MeshRobustRepair(new DMesh3(m)) { RepairF = given => FilledAttic(), MinVolumeIoU = 0, MeasureFilledSpace = true };
            var on = new MeshRobustRepair(new DMesh3(m)) { RepairF = given => FilledAttic(), MinVolumeIoU = 0, MeasureFilledSpace = true,
                WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures, SurfaceWrapAlpha = 0.01, SurfaceWrapOffset = 0.0025 };
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.InRange(off.FilledSpaceShare, 0.02, 0.6);
            Assert.Equal(MeshRobustRepair.InputWrapLostSurface, on.InputWrapReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.Equal(0.0, on.FilledSpaceShare);
        }

        // the result of the second reading comes from another instance too: a box with loose copies of a third of its triangles
        [Fact]
        public void TheOptionStaysOn_WhereTheSecondReadingIsTaken()
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)), EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh(), m = new DMesh3(box);
            foreach (int tid in box.TriangleIndices().Where(t => t % 3 == 2)) {
                Index3i t = box.GetTriangle(tid);
                m.AppendTriangle(m.AppendVertex(box.GetVertex(t.a)), m.AppendVertex(box.GetVertex(t.c)), m.AppendVertex(box.GetVertex(t.b)));
            }
            var r = new MeshRobustRepair(m) { MeasureFilledSpace = true, KeepRepeatsForTests = true, KeepCopiesForTests = true };      // (dropped, they leave nothing to read twice)
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.UsedFullReading);
            Assert.True(r.MeasureFilledSpace);
            Assert.Equal(0.0, r.FilledSpaceShare);
        }

        [Fact]
        public void ACancel_GivesNoNumber()
        {
            Assert.True(double.IsNaN(MeshRobustRepairFilledOpenings.Share(Cup(), Box(0, 0, 0, 4, 4, 5), () => true)));
        }
    }
}
