using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> What a result was made without (SolidBooleanReport.LeftOutParts) and what a repair added (AddedSurfaceShare, ClosedOpeningVolumeShare), and the marks that follow (#1786) </summary>
    public class SolidBooleanPipelineLeftOutTests
    {
        // a frame 1 high, a wall on every side: from hi - 4 to hi - 1 in x its thick one
        static DMesh3 Ring(double lo, double hi)
        {
            var p = new SolidBooleanPipeline(Box(lo - 1, -6, 0.25, hi - 1, 10, 1.25), Box(lo, -5, 0, hi - 4, 9, 2), Ops.Difference);
            Assert.True(p.Compute());
            return p.Result;
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Only(DMesh3 m, Func<Vector3d, bool> keep, int drop = 0)
        {
            foreach (int t in m.TriangleIndices().Where(t => !keep(m.GetTriNormal(t))).ToArray())
                m.RemoveTriangle(t);
            foreach (int t in m.TriangleIndices().Take(drop).ToArray())
                m.RemoveTriangle(t);
            return m;
        }
        static DMesh3 Turned(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(); return m; }
        static DMesh3 BothSides(DMesh3 m) => Join(m, Turned(m));

        static DMesh3 Block() => Box(0, 0, 0, 4, 4, 4);
        // a block with a small hole: one of its triangles of a finer grid is missing
        static DMesh3 Holed(int cells = 16)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4))), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            int nearest = m.TriangleIndices().OrderBy(t => m.GetTriCentroid(t).Distance(new Vector3d(2.1, 2.05, 4))).First();
            m.RemoveTriangle(nearest);
            return m;
        }
        // two walls of a box of this size, stored with both sides: too open for a solid, and they can enclose half of the box
        static DMesh3 Corner(double x, double size) => BothSides(Only(Box(x, 0, 0, x + size, size, size), n => n.x < -0.5 || n.z < -0.5));

        // the same around an edge of the block, 0.1 in front of it: the boxes meet, so the repair does not look at it as a part that may be lost
        static DMesh3 AroundTheEdge(double size) => BothSides(Only(Box(-0.1, 1, -0.1, size - 0.1, 1 + size, size - 0.1), n => n.x < -0.5 || n.z < -0.5));

        // the block without the sheet and without its hole
        static DMesh3 Closed(DMesh3 m)
        {
            // (the triangles of the block: all but the last 8)
            var ids = m.TriangleIndices().ToArray();
            var d = new DMesh3(m);
            foreach (int t in ids.Skip(ids.Length - 8))
                d.RemoveTriangle(t);
            var fill = new MeshBoundaryLoops(d);
            foreach (EdgeLoop loop in fill)
                Assert.True(new SimpleHoleFiller(d, loop).Fill());
            return d;
        }

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, bool strict = true, SolidBooleanRepairCache cache = null, Action<MeshRobustRepair> setup = null)
        {
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = false, RepairOnRefusalRefuseNotConfirmed = strict, RepairOnRefusalCache = cache, RobustRepairSetupForTests = setup };
            p.Compute();
            return p;
        }
        static string Text(SolidBooleanPipeline p) => p.Status + " " + p.Error + " " + string.Join(" | ", p.Report.Route.Select(s => s.Name + ": " + s.Reason + ": " + s.Change));
        static void Near(double expected, double actual) => Assert.InRange(actual, expected * (1 - 1e-6) - 1e-12, expected * (1 + 1e-6) + 1e-12);

        [Theory]
        [InlineData(2.0, true)]        // at most 2.3 of 72
        [InlineData(0.8, false)]       // at most 0.26 of 72
        public void ASheetThatTheRepairLeavesOut_IsReported_AndRefusedWhereItCouldEncloseMoreThanTheLimit(double size, bool marked)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Invariance.Transformed(Join(Holed(), AroundTheEdge(size)), s), b = Invariance.Transformed(Box(1, 1, 2, 3, 3, 6), s);
                // the repair of the test closes the hole and leaves the sheet out (web pair 671)
                Action<MeshRobustRepair> closes = r => { if (r.Mesh.TriangleCount > 1000) { r.RepairF = Closed; r.MinVolumeIoU = 0; } };
                SolidBooleanPipeline p = Run(a, b, Ops.Union, false, null, closes);
                Assert.True(p.Status == PS.Success, Text(p));
                SolidBooleanLeftOutPart part = Assert.Single(p.Report.LeftOutParts);
                Assert.True((0, 8) == (part.Index, part.Triangles), s.Name + " " + part.Triangles + " first " + part.FirstTriangle + " " + p.Report.LeftOutVolumeShare + " " + part.Bounds + " " + Text(p) + " d " + p.Report.DoubledInputs.Count);
                Assert.Equal(16 * 16 * 12 - 1, part.FirstTriangle);
                double area = 4 * size * size;
                Near(area * s.Scale * s.Scale, part.Area);
                Near(area / (96 - 1.0 / 32 + area), part.AreaShare);
                // (its hull, or its area times its distance from the edge of the block)
                double most = Math.Min(size * size * size / 2, area * 0.1 * Math.Sqrt(2)) / 72;
                Assert.InRange(p.Report.LeftOutVolumeShare, 0.999 * most, 1.001 * most);
                Assert.True(marked == p.Report.RepairVolumeNotConfirmed, s.Name + p.Report.RepairLostParts + p.Report.RepairResultError + " " + p.Report.RepairedInputs[0].OpenPartsLost + Text(p));
                Assert.False(p.Report.ClosedOpeningNotConfirmed);

                SolidBooleanPipeline q = Run(a, b, Ops.Union, true, null, closes);
                Assert.True(marked == (q.Status != PS.Success), Text(q));
                Assert.Equal(marked, q.Report.RepairResultRefused);
                if (marked) {
                    Assert.Contains("1 part(s) of the inputs are left out that could enclose up to", Text(q));
                    Assert.Equal(p.Result.TriangleIndices().Select(p.Result.GetTriangle), q.Report.UnconfirmedResult.TriangleIndices().Select(q.Report.UnconfirmedResult.GetTriangle));
                    Assert.Null(q.Result);
                } else {
                    Assert.Single(q.Report.LeftOutParts);
                    Assert.Null(q.Report.UnconfirmedResult);
                }
            }
        }

        static DMesh3 Square(double x0, double y0, double x1, double y1, double z, bool otherDiagonal = false)
        {
            var m = new DMesh3();
            var v = new[] { new Vector3d(x0, y0, z), new Vector3d(x1, y0, z), new Vector3d(x1, y1, z), new Vector3d(x0, y1, z) };
            foreach (Vector3d p in v)
                m.AppendVertex(p);
            int o = otherDiagonal ? 1 : 0;
            m.AppendTriangle(o, o + 1, o + 2);
            m.AppendTriangle(o, o + 2, (o + 3) % 4);
            return m;
        }
        // a block of 2 x 2 x 2 with a pit of 1.4 x 1.4 x 1.8 from above
        static DMesh3 Pit()
        {
            var cut = new ExactMeshBoolean(Box(0, 0, 0, 2, 2, 2), Box(0.3, 0.3, 0.2, 1.7, 1.7, 3), Ops.Difference);
            Assert.True(cut.Compute(), cut.Error);
            return cut.Result;
        }

        // a flat lid has no hull and its corners lie on the surface, but it closes off the pit: 3.528 of 5.472
        [Theory]
        [InlineData(0.3, 2.0, false)]
        [InlineData(0.2, 2.0, true)]
        [InlineData(0.25, 2.02, true)]
        [InlineData(0.3, 2.0, false, true)]
        public void AFlatLidOverAPit_IsWorthThePit(double from, double z, bool bothSides, bool facingThePit = false)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 lid = Square(from, from, 2 - from, 2 - from, z);
                if (facingThePit)
                    lid.ReverseOrientation();
                DMesh3 a = Invariance.Transformed(Join(Pit(), bothSides ? BothSides(lid) : lid), s), b = Invariance.Transformed(Box(20, 0, 0, 21, 1, 1), s);
                SolidBooleanPipeline p = Run(a, b, Ops.Union, false);
                Assert.True(p.Status == PS.Success, s.Name + Text(p));
                Assert.InRange(p.Report.LeftOutVolumeShare, 0.6, 0.9);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                // (one that needs a repair is refused by the strict mode)
                if (bothSides == false)
                    Assert.True(Run(a, b, Ops.Union).Report.RepairResultRefused, s.Name);
            }
        }

        // it counts where only the pit meets the other input: nothing is common, but all of it would be if the lid closed a solid. Beside the pit, in the height of its bottom, it does not
        [Fact]
        public void AFlatLidOverAPit_CountsInTheDepthOfThePit_NotBesideIt()
        {
            DMesh3 a = Join(Pit(), BothSides(Square(0.2, 0.2, 1.8, 1.8, 2)));
            SolidBooleanPipeline p = Run(a, Box(0.5, 0.5, 0.5, 1.5, 1.5, 1), Ops.Intersection, false);
            Assert.True(p.Status == PS.Success, Text(p));
            Assert.Equal(double.PositiveInfinity, p.Report.LeftOutVolumeShare);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            p = Run(a, Box(1.9, 0.5, 0.5, 3, 1.5, 1), Ops.Intersection, false);
            Assert.True(p.Status == PS.Success, Text(p));
            Assert.Equal(0, p.Report.LeftOutVolumeShare);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // a sheet that stands free, far from the surface, closes nothing off
        [Fact]
        public void AFlatSheetApart_IsWorthNothing()
        {
            SolidBooleanPipeline p = Run(Join(Box(0, 0, 0, 2, 2, 2), BothSides(Square(0.5, 0.5, 1.5, 1.5, 4))), Box(20, 0, 0, 21, 1, 1), Ops.Union, false);
            Assert.Single(p.Report.LeftOutParts);
            Assert.Equal(0, p.Report.LeftOutVolumeShare);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // two copies of a sheet the same way round cancel once the boolean has turned one, also where they have other triangles
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ASheetStoredTwiceTheSameWayRound_IsReported_WhereTheBooleanTurnsIt(bool otherTriangles)
        {
            // (turned by an angle, copies with other triangles are no longer flat on each other: that is a refusal, not a loss)
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact || !otherTriangles)) {
                DMesh3 twice = Join(Square(0.2, 0.2, 1.8, 1.8, 2.05), Square(0.2, 0.2, 1.8, 1.8, 2.05, otherTriangles));
                var p = new SolidBooleanPipeline(Invariance.Transformed(Join(Pit(), twice), s), Invariance.Transformed(Box(20, 0, 0, 21, 1, 1), s), Ops.Union) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
                Assert.True(p.Compute(), s.Name + Text(p));
                SolidBooleanLeftOutPart part = Assert.Single(p.Report.LeftOutParts);
                Assert.Equal(4, part.Triangles);
                Assert.True(p.Report.LeftOutVolumeShare > 0.6 && p.Report.RepairVolumeNotConfirmed, s.Name + p.Report.LeftOutVolumeShare);
            }
            // a body with a triangle turned, and a thin real plate, are not such a sheet
            DMesh3 body = Pit(), plate = Box(4, 0, 0, 6, 2, 0.001);
            body.ReverseTriOrientation(body.TriangleIndices().First());
            plate.ReverseTriOrientation(plate.TriangleIndices().First());
            var q = new SolidBooleanPipeline(Join(body, plate), Box(20, 0, 0, 21, 1, 1), Ops.Union) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
            Assert.True(q.Compute(), Text(q));
            Assert.Empty(q.Report.LeftOutParts);
        }

        // each input adds its part
        [Fact]
        public void TheSharesOfTwoInputs_AddUp()
        {
            DMesh3 a = Join(Block(), Corner(9, 0.8)), b = Join(Box(1, 1, 2, 3, 3, 6), Corner(12, 0.7));
            double left(DMesh3 x, DMesh3 y) => Run(x, y, Ops.Union, false).Report.LeftOutVolumeShare;
            double one = left(a, Box(1, 1, 2, 3, 3, 6)), other = left(Block(), b);
            Assert.True(one > 0 && other > 0);
            Near(one + other, left(a, b));
        }

        [Fact]
        public void TheOpeningsOfTwoInputs_AddUp()
        {
            DMesh3 a = Only(Block(), n => n.z < 0.5), b = Only(Box(9, 0, 0, 13, 4, 4), n => n.x < 0.5);
            double closed(DMesh3 x, DMesh3 y) => Run(x, y, Ops.Union).Report.ClosedOpeningVolumeShare;
            double one = closed(a, Box(9, 0, 0, 13, 4, 4)), other = closed(Block(), b);
            Assert.True(one > 0.1 && other > 0.1);
            Near(one + other, closed(a, b));
        }

        [Fact]
        public void WhatIsMissing_IsMeasuredAgainstTheKindOfCopy_AndSolidsAreLeftToTheCheckByPoints()
        {
            // the open side of a box 0.07 beside the copy, a hundredth of the diagonal: a grid or a wrap may put it there, an exact repair not
            DMesh3 given = Only(Block(), n => n.z < 0.5), moved = Box(0, 0, 0, 4, 4, 3.93), side = Join(given, Only(Box(0, 0, 0, 4, 4, 4), n => n.z > 0.5));
            Assert.Empty(SolidBooleanPipeline.CopyDifference.Find(side, moved, true, () => false).Parts);
            Assert.NotEmpty(SolidBooleanPipeline.CopyDifference.Find(side, moved, false, () => false).Parts);
            // a solid of the file that the copy lacks is named, but its worth is not guessed: the check of the result by points sees it. The same surface with both sides is a guess
            SolidBooleanPipeline.CopyDifference d = SolidBooleanPipeline.CopyDifference.Find(Join(Block(), Box(9, 0, 0, 10, 1, 1)), Block(), false, () => false);
            Assert.Single(d.Parts);
            Assert.Equal(0, SolidBooleanPipeline.CopyDifference.VolumeIn(d.LeftOut, null, new List<SolidBooleanPipeline.Space>()));
            d = SolidBooleanPipeline.CopyDifference.Find(Join(Block(), BothSides(Box(9, 0, 0, 10, 1, 1))), Block(), false, () => false);
            Near(1, SolidBooleanPipeline.CopyDifference.VolumeIn(d.LeftOut, null, new List<SolidBooleanPipeline.Space>()));
            // the same for the top of a full block whose copy has a pit there: its rim lies on the copy like that of a lid, but it bounds a solid of the file
            DMesh3 full = Join(Pit(), Square(0.3, 0.3, 1.7, 1.7, 2));
            foreach (int t in full.TriangleIndices().ToList()) {
                Vector3d c = full.GetTriCentroid(t);      // (the walls and the bottom of the pit)
                if (Math.Abs(c.x - 1) < 0.71 && Math.Abs(c.y - 1) < 0.71 && c.z > 0.1 && c.z < 1.99)
                    full.RemoveTriangle(t);
            }
            d = SolidBooleanPipeline.CopyDifference.Find(full, Pit(), false, () => false);
            Assert.Single(d.Parts);
            Assert.Equal(0, SolidBooleanPipeline.CopyDifference.VolumeIn(d.LeftOut, null, new List<SolidBooleanPipeline.Space>()));
        }

        // with flipped triangles the winding number of the other input says "outside" everywhere, although Orientation makes a solid of it
        [Theory]
        [InlineData(0)]
        [InlineData(4)]
        public void InTheSolidOfAnInputWithFlippedTriangles_ALeftOutPartCounts(int flipped)
        {
            DMesh3 big = Box(-10, -10, -10, 20, 14, 14);
            foreach (int t in big.TriangleIndices().Where(t => t % 2 == 0).Take(flipped).ToArray())
                big.ReverseTriOrientation(t);
            var p = new SolidBooleanPipeline(Join(Block(), Corner(9, 3)), big, Ops.Intersection) { Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
            Assert.True(p.Compute(), Text(p));
            Assert.InRange(p.Report.LeftOutVolumeShare, 0.2, 0.22);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a tool of a Difference needs the first input around it, not the other tools
        [Fact]
        public void ALeftOutPartOfASecondTool_CountsOutsideOfTheFirst()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Box(-1, -1, -1, 13, 5, 5), Box(1, 1, 1, 2, 2, 2), Join(Box(4, 1, 1, 5, 2, 2), Corner(9, 3)) }, Ops.Difference);
            Assert.True(p.Compute(), Text(p));
            Assert.Equal(2, Assert.Single(p.Report.LeftOutParts).Index);
            Assert.InRange(p.Report.LeftOutVolumeShare, 0.026, 0.028);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a report that is kept does not keep the copies
        [Fact]
        public void TheReport_HoldsNoCopy()
        {
            SolidBooleanPipeline p = Run(Holed(), Box(1, 1, 2, 3, 3, 6), Ops.Union, false);
            Assert.True(p.Status == PS.Success, Text(p));
            Assert.Null(Assert.Single(p.Report.RepairedInputs).Copy);
        }

        [Fact]
        public void PartsThatCancelInAnInputWithoutARepair_AreReported_AndMarked()
        {
            foreach (bool on in new[] { false, true })
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 Move(DMesh3 m) => Invariance.Transformed(m, s);
                    var p = new SolidBooleanPipeline(Move(Join(Block(), Corner(9, 2))), Move(Box(1, 1, 2, 3, 3, 6)), Ops.Union) { RepairOnRefusal = on, RepairOnRefusalRefuseNotConfirmed = on };
                    Assert.True(p.Compute(), Text(p));
                    Assert.Equal((0, 12, 8), (p.Report.LeftOutParts.Single().Index, p.Report.LeftOutParts[0].FirstTriangle, p.Report.LeftOutParts[0].Triangles));
                    Assert.True(p.Report.RepairVolumeNotConfirmed);
                    // reuse, and an input without such a part
                    p.Inputs[0] = Move(Block());
                    Assert.True(p.Compute());
                    Assert.Empty(p.Report.LeftOutParts);
                    Assert.Equal((0.0, 0.0, false), (p.Report.LeftOutVolumeShare, p.Report.ClosedOpeningVolumeShare, p.Report.RepairVolumeNotConfirmed));
                }
        }

        // a solid stored with both sides whose triangles do not join: no part that DoubledParts could read, and each triangle by itself is flat. Together they could enclose the solid
        [Fact]
        public void ASolidOfLooseTrianglesWithBothSides_IsReportedAndMarked()
        {
            var loose = new DMesh3();
            DMesh3 box = Box(9, 0, 0, 11, 2, 2);
            int k = 0;
            foreach (int t in box.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero, d = 1e-6 * ++k * new Vector3d(1, 2, 3);
                box.GetTriVertices(t, ref a, ref b, ref c);
                loose.AppendTriangle(loose.AppendVertex(a + d), loose.AppendVertex(b + d), loose.AppendVertex(c + d));
            }
            var p = new SolidBooleanPipeline(Box(0, 0, 0, 2, 2, 2), Join(Box(4, 0, 0, 6, 2, 2), BothSides(loose)), Ops.Union);
            Assert.True(p.Compute(), Text(p));
            Assert.Equal(12, p.Report.LeftOutParts.Count);
            Assert.All(p.Report.LeftOutParts, x => Assert.Equal((1, 2), (x.Index, x.Triangles)));
            Assert.InRange(p.Report.LeftOutVolumeShare, 0.499, 0.501);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void WhatIsNotLeftOut_IsNotReported()
        {
            // the wall where two boxes of one file touch cancels, and lies in the solid; a flat sheet is left out, and encloses nothing
            var p = new SolidBooleanPipeline(Join(Block(), Box(4, 0, 0, 8, 4, 4)), Box(1, 1, 2, 3, 3, 6), Ops.Union);
            Assert.True(p.Compute(), Text(p));
            Assert.Empty(p.Report.LeftOutParts);
            DMesh3 flat = BothSides(Only(Box(9, 0, 0, 13, 4, 4), n => n.z > 0.5));
            p.Inputs[0] = Join(Block(), flat);
            Assert.True(p.Compute(), Text(p));
            Assert.Equal(4, Assert.Single(p.Report.LeftOutParts).Triangles);
            Assert.Equal((0.0, false), (p.Report.LeftOutVolumeShare, p.Report.RepairVolumeNotConfirmed));
            // a wall across a hollow space, from edge to edge: reported, no mark (what is on its sides the walls of the space say). One that ends in the space may be what is left of a solid
            // (two rooms, the second the mirror image of the first, so that both have the same triangles in the wall between them)
            DMesh3 room = Turned(Box(1, 1, 1, 2, 3, 3)), mirrored = Turned(room);
            foreach (int v in mirrored.VertexIndices())
                mirrored.SetVertex(v, new Vector3d(4 - mirrored.GetVertex(v).x, mirrored.GetVertex(v).y, mirrored.GetVertex(v).z));
            DMesh3 walls = Join(Block(), room, mirrored);
            p.Inputs[0] = walls;
            Assert.True(p.Compute(), Text(p));
            Assert.Equal((4, 0.0, false), (Assert.Single(p.Report.LeftOutParts).Triangles, p.Report.LeftOutVolumeShare, p.Report.RepairVolumeNotConfirmed));
            p.Inputs[0] = Join(Block(), Turned(Box(0.5, 0.5, 0.5, 3.5, 3.5, 3.5)), BothSides(Only(Box(1, 1, 1, 3, 3, 1.9), n => n.z < -0.5 || n.x > 0.5)));
            p.Inputs[1] = Box(9, 0, 0, 10, 1, 1);
            Assert.True(p.Compute(), Text(p));
            Assert.Single(p.Report.LeftOutParts);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            p.Inputs[1] = Box(1, 1, 2, 3, 3, 6);
            // the same sheet inside the block changes nothing in the solid
            p.Inputs[0] = Join(Block(), BothSides(Only(Box(1, 1, 1, 3, 3, 3), n => n.z > 0.5 || n.x > 0.5)));
            Assert.True(p.Compute(), Text(p));
            Assert.Empty(p.Report.LeftOutParts);
            // a sheet by its role is not left out
            var q = new SolidBooleanPipeline(Block(), BothSides(Only(Box(-1, -1, 2, 5, 5, 3), n => n.z > 0.5)), Ops.Difference) { InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } };
            q.Compute();
            Assert.Empty(q.Report.LeftOutParts);
        }

        // a second skin 0.001 above three faces of the block: its hull is half of the block, but with the block it can enclose no more than 48 * 0.001 (and its other side, stored too)
        [Fact]
        public void ALayerOnTheSurface_CountsByItsDistance()
        {
            DMesh3 skin = BothSides(Only(Box(-0.001, -0.001, -0.001, 4.001, 4.001, 4.001), n => n.x + n.y + n.z > 0.5));
            var p = new SolidBooleanPipeline(Join(Block(), skin), Box(9, 0, 0, 13, 4, 4), Ops.Union);
            Assert.True(p.Compute(), Text(p));
            Assert.Equal(12, Assert.Single(p.Report.LeftOutParts).Triangles);
            Assert.InRange(p.Report.LeftOutVolumeShare, 2 * 48 * 0.001 / 128, 2 * 48.1 * 0.00174 / 128);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            // an Intersection with a box at one end of an edge: of two layers along that edge, whose boxes meet, only the one that lies there counts
            DMesh3 Edge(double x0, double x1) => BothSides(Only(Box(x0, 3, 3, x1, 4.001, 4.001), n => n.y > 0.5 || n.z > 0.5));
            p = new SolidBooleanPipeline(Join(Block(), Edge(0, 2), Edge(2.0005, 4)), Box(-1, 3, 3, 1, 5, 5), Ops.Intersection);
            Assert.True(p.Compute(), Text(p));
            Assert.Equal(2, p.Report.LeftOutParts.Count);
            Assert.InRange(p.Report.LeftOutVolumeShare, 0.0113, 0.0114);        // (2 sides of 2 x 2 x 1.001, 0.001 sqrt(2) away at the corner, of a result of 1)
            // the box ends 0.0003 before the second layer, less than that one is away from the block: what it encloses with the block can reach the box
            p.Inputs[1] = Box(-1, 3, 3, 2.0002, 5, 5);
            Assert.True(p.Compute(), Text(p));
            Assert.InRange(p.Report.LeftOutVolumeShare, 0.0113, 0.0114);
        }

        [Fact]
        public void OnlyWhatTheOperationCanShow_Counts()
        {
            // the corner lies away from the tool, or in it
            foreach (bool away in new[] { true, false }) {
                DMesh3 a = Join(Block(), Corner(9, 2)), b = away ? Box(1, 1, 1, 3, 3, 6) : Box(1, 0, 0, 14, 3, 3);
                foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                    var p = new SolidBooleanPipeline(a, b, op);
                    Assert.True(p.Compute(), Text(p));
                    Assert.Single(p.Report.LeftOutParts);
                    Assert.Equal(op != Ops.Intersection || !away, p.Report.RepairVolumeNotConfirmed);
                    // (as the tool of a Difference it counts where it reaches the first input)
                    p = new SolidBooleanPipeline(b, a, Ops.Difference);
                    Assert.True(p.Compute(), Text(p));
                    Assert.Equal((1, !away), (Assert.Single(p.Report.LeftOutParts).Index, p.Report.RepairVolumeNotConfirmed));
                }
            }
            // the tool reaches 0.02 into the box of the corner: no more than that of its hull can show
            var end = new SolidBooleanPipeline(Join(Block(), Corner(9, 4)), Box(1, 0, 0, 9.02, 4, 4), Ops.Intersection);
            Assert.True(end.Compute(), Text(end));
            Near(0.32 / 48, end.Report.LeftOutVolumeShare);
            // nothing is left of an Intersection in which the corner could be: no share, but a mark
            var none = new SolidBooleanPipeline(Join(Block(), Corner(9, 2)), Box(8, 0, 0, 12, 3, 3), Ops.Intersection);
            Assert.True(none.Compute(), Text(none));
            Assert.True(double.IsPositiveInfinity(none.Report.LeftOutVolumeShare) && none.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void AClosedOpening_IsReported_AndMarkedByWhatItsShapeCouldMean_NotRefused()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 far = Invariance.Transformed(Box(9, 0, 0, 13, 4, 4), s);
                // no top: 16 of 96 are new, and a dome over it could have 16 * 4 / 3 of the 128
                SolidBooleanPipeline p = Run(Invariance.Transformed(Only(Block(), n => n.z < 0.5), s), far, Ops.Union);
                Assert.True(p.Status == PS.Success, Text(p));
                Assert.InRange(Assert.Single(p.Report.RepairedInputs).AddedSurfaceShare, 0.15, 1.0 / 6);
                Assert.True(p.Report.ClosedOpeningNotConfirmed && !p.Report.RepairVolumeNotConfirmed);
                if (s == Similarity.Identity)
                    Assert.InRange(p.Report.ClosedOpeningVolumeShare, 0.166, 0.167);
                Assert.Empty(p.Report.LeftOutParts);
                // a hole of a cell of 1 x 1 : 0.5 of area, with a width of 4 * 0.5 / (2 + sqrt(2))
                p = Run(Invariance.Transformed(Holed(4), s), far, Ops.Union);
                Assert.True(p.Status == PS.Success, Text(p));
                Assert.InRange(Assert.Single(p.Report.RepairedInputs).AddedSurfaceShare, 0.004, 0.5001 / 96);
                Assert.False(p.Report.ClosedOpeningNotConfirmed);
                if (s == Similarity.Identity)
                    Near(0.5 * 2 / (2 + Math.Sqrt(2)) / 3 / 128, p.Report.ClosedOpeningVolumeShare);
            }
        }

        // a corner beside the block in the box of the other input, a ring around it, but not in the ring itself: the piece can't change what the two have in common
        [Fact]
        public void APieceOutsideTheSolidOfTheOtherInput_DoesNotCount()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 ring = Ring(-2, 16);
                foreach (bool inRing in new[] { false, true }) {
                    DMesh3 a = Invariance.Transformed(Join(Block(), Box(12, 3, 0, 15, 5, 2), Corner(inRing ? 13.5 : 7, 1)), s), b = Invariance.Transformed(ring, s);
                    var p = new SolidBooleanPipeline(a, b, Ops.Intersection);
                    Assert.True(p.Compute(), s.Name + Text(p));
                    Assert.Single(p.Report.LeftOutParts);
                    Assert.True(inRing == p.Report.RepairVolumeNotConfirmed, s.Name + p.Report.LeftOutVolumeShare);
                    p = new SolidBooleanPipeline(b, a, Ops.Difference);
                    Assert.True(p.Compute(), s.Name + Text(p));
                    Assert.True(inRing == (p.Report.LeftOutVolumeShare > 0), s.Name + p.Report.LeftOutVolumeShare);
                    // (in a Union it counts wherever it is)
                    p = new SolidBooleanPipeline(a, b, Ops.Union);
                    Assert.True(p.Compute(), s.Name + Text(p));
                    Assert.True(p.Report.LeftOutVolumeShare > 0);
                }
            }
        }

        [Fact]
        public void TheSolidOfAnInput_IsThatOfTheMeshAsGivenAndOfTheCopyInItsPlace()
        {
            AxisAlignedBox3d At(double x, double y, double z) => new AxisAlignedBox3d(new Vector3d(x, y, z), 1);
            // a tub without its lid: only the copy shows that the box meets the solid where the lid belongs (its middle is just above)
            DMesh3 closed = Box(0, 0, 0, 16, 16, 16), tub = Only(Box(0, 0, 0, 16, 16, 16), n => n.z < 0.5);
            Assert.True(new SolidBooleanPipeline.Space(tub, null).IsOutside(At(8, 8, 16.9)));
            Assert.False(new SolidBooleanPipeline.Space(tub, closed).IsOutside(At(8, 8, 16.9)));
            Assert.True(new SolidBooleanPipeline.Space(tub, closed).IsOutside(At(8, 8, 17.1)));
            Assert.False(new SolidBooleanPipeline.Space(null, closed).IsOutside(At(8, 8, 8)));
            // a piece of two layers of which only one can meet the solid
            var two = new SolidBooleanPipeline.CopyDifference.Reach { Box = new AxisAlignedBox3d(new Vector3d(15, 7, 7), new Vector3d(25, 9, 9)), Volume = 10, Layers = new List<SolidBooleanPipeline.CopyDifference.Reach> {
                new SolidBooleanPipeline.CopyDifference.Reach { Box = At(16, 8, 8), Volume = 2 }, new SolidBooleanPipeline.CopyDifference.Reach { Box = At(24, 8, 8), Volume = 3 } } };
            var reaches = new List<SolidBooleanPipeline.CopyDifference.Reach> { two };
            var around = new AxisAlignedBox3d(Vector3d.Zero, 100);
            Assert.Equal(5, SolidBooleanPipeline.CopyDifference.VolumeIn(reaches, around, new List<SolidBooleanPipeline.Space>()));
            Assert.Equal(2, SolidBooleanPipeline.CopyDifference.VolumeIn(reaches, around, new List<SolidBooleanPipeline.Space> { new SolidBooleanPipeline.Space(closed, null) }));
            Assert.Equal(0, SolidBooleanPipeline.CopyDifference.VolumeIn(reaches, around, new List<SolidBooleanPipeline.Space> { new SolidBooleanPipeline.Space(Box(50, 50, 50, 51, 51, 51), null) }));
        }

        // web pair 861: a sheet that is flat but for the last digits of a file with float coordinates, in the solid of the other input, and nothing else in common
        [Fact]
        public void AFlatSheetWithTheDigitsOfAFloat_EnclosesNothing()
        {
            foreach (double off in new[] { 3e-7, 3e-3 }) {
                DMesh3 sheet = Only(Box(9, 0, 0, 13, 4, 4), n => n.z > 0.5);
                sheet.SetVertex(sheet.VertexIndices().First(), sheet.GetVertex(sheet.VertexIndices().First()) + off * Vector3d.AxisZ);
                foreach (Similarity s in Similarity.All()) {
                    var p = new SolidBooleanPipeline(Invariance.Transformed(Join(Block(), BothSides(sheet)), s), Invariance.Transformed(Box(8, -1, 2, 14, 5, 6), s), Ops.Intersection);
                    Assert.True(p.Compute(), s.Name + Text(p));
                    Assert.Single(p.Report.LeftOutParts);
                    Assert.True((off > 1e-5) == double.IsPositiveInfinity(p.Report.LeftOutVolumeShare), s.Name + p.Report.LeftOutVolumeShare);
                    Assert.Equal(off > 1e-5, p.Report.RepairVolumeNotConfirmed);
                }
            }
        }

        // web pair 749: a slit counts by its width, not by its length
        [Fact]
        public void ASlit_CountsByItsWidth()
        {
            // the top in three strips, the middle one of 0.3 x 4 is missing
            DMesh3 Slit() {
                DMesh3 m = Only(Block(), n => n.z < 0.5);
                foreach ((double y0, double y1) in new[] { (0.0, 2.0), (2.3, 4.0) })
                    m = Join(m, Only(Box(0, y0, 3, 4, y1, 4), n => n.z > 0.5));
                return m;
            }
            var p = Run(Slit(), Box(9, 0, 0, 13, 4, 4), Ops.Union, false);
            Assert.True(p.Status == PS.Success, Text(p));
            Assert.InRange(p.Report.ClosedOpeningVolumeShare, 1e-4, 0.3 * 4 * 0.6 / 3 / 128 * 1.01);
            Assert.False(p.Report.ClosedOpeningNotConfirmed);
        }

        [Fact]
        public void TheReport_IsTheSame_WithACache_InEveryOperationAndRun_AndForScalesByPowersOfTwo()
        {
            string Of(SolidBooleanPipeline p) => p.Status + ";" + p.Report.LeftOutVolumeShare.ToString("R") + ";" + p.Report.ClosedOpeningVolumeShare.ToString("R") + ";" + p.Report.RepairVolumeNotConfirmed + ";" + p.Report.ClosedOpeningNotConfirmed
                + ";" + string.Join(",", p.Report.LeftOutParts.Select(x => (x.Index, x.FirstTriangle, x.Triangles, x.AreaShare.ToString("R")))) + ";" + string.Join(",", p.Report.RepairedInputs.Select(r => r.AddedSurfaceShare.ToString("R")));
            DMesh3 A() => Join(Holed(), AroundTheEdge(2));
            DMesh3 B() { DMesh3 m = Join(Holed(), AroundTheEdge(2.5)); MeshTransforms.Translate(m, new Vector3d(1.5, 1.25, -1.5)); return m; }
            var cache = new SolidBooleanRepairCache();
            DMesh3 a = A(), b = B();
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                string plain = Of(Run(A(), B(), op, false));
                Assert.StartsWith("Success", plain);
                Assert.Equal(2, plain.Split(new[] { "), (", "),(" }, StringSplitOptions.None).Length);
                for (int i = 0; i < 2; ++i)
                    Assert.Equal(plain, Of(Run(a, b, op, false, cache)));
                foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                    Assert.Equal(plain, Of(Run(Invariance.Transformed(A(), s), Invariance.Transformed(B(), s), op, false)));
            }
        }

        [Fact]
        public void InputRepair_ReportsTheSame()
        {
            var p = new SolidBooleanPipeline(Only(Block(), n => n.z < 0.5), Box(9, 0, 0, 13, 4, 4), Ops.Union) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair };
            Assert.True(p.Compute(), Text(p));
            Assert.InRange(Assert.Single(p.Report.RepairedInputs).AddedSurfaceShare, 0.15, 1.0 / 6);
            Assert.True(p.Report.ClosedOpeningNotConfirmed);
        }

        // a lid larger than its pit (the middle of each of its two triangles is beside the pit), on the rim or a little above it, or over a pit with pillars. The mark must not depend on that
        [Theory]
        [InlineData(0.0, false)]
        [InlineData(0.002, false)]
        [InlineData(0.0, true)]
        [InlineData(0.002, true)]
        public void ALidLargerThanItsPit_IsMarked_AndRefusedWhereOnlyConfirmedResultsCount(double above, bool pillars)
        {
            DMesh3 body = LidBlock(0, 0, 0, 4, 4, 2);
            if (pillars)
                body = Minus(body, Minus(LidBlock(.2, .2, .2, 3.8, 3.8, 3), LidBlock(2, .8, 0, 3, 1.8, 4), LidBlock(1, 2.2, 0, 2, 3.2, 4)));
            else
                body = Minus(body, LidBlock(2.4, .2, .05, 3.8, 1.3, 3));
            double x = pillars ? 0.2 : 1, y = pillars ? 0.2 : 0.1;
            var lid = new DMesh3();
            foreach (var p in new[] { new Vector2d(x, y), new Vector2d(3.9, y), new Vector2d(3.9, 3.9), new Vector2d(x, 3.9) })
                lid.AppendVertex(new Vector3d(p.x, p.y, 2 + above));
            lid.AppendTriangle(0, 1, 2);
            lid.AppendTriangle(0, 2, 3);
            var single = new DMesh3(body);
            MeshEditor.Append(single, lid);
            var both = new DMesh3(single);
            lid.ReverseOrientation();
            MeshEditor.Append(both, lid);

            var marked = new SolidBooleanPipeline(both, LidBlock(20, 0, 0, 21, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(marked.Compute());
            Assert.True(marked.Report.RepairVolumeNotConfirmed, marked.Report.LeftOutVolumeShare.ToString());
            Assert.InRange(marked.Report.LeftOutVolumeShare, pillars ? 1.2 : 0.09, pillars ? 1.6 : 0.12);

            var strict = new SolidBooleanPipeline(single, LidBlock(20, 0, 0, 21, 1, 1), ExactMeshBoolean.Operations.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = true };
            Assert.False(strict.Compute());
            Assert.True(strict.Report.RepairResultRefused);
        }

        static DMesh3 LidBlock(double x0, double y0, double z0, double x1, double y1, double z1) => DegenerateFamilies.Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        static DMesh3 Minus(DMesh3 a, params DMesh3[] tools)
        {
            foreach (DMesh3 t in tools) {
                var op = new ExactMeshBoolean(a, t, ExactMeshBoolean.Operations.Difference);
                Assert.True(op.Compute());
                a = op.Result;
            }
            return a;
        }

        // a caller who asks for thick sheets does not get a solid without them as a sound result: a fin stored twice on a body, which ThickenOpenSheet refuses
        [Theory]
        [InlineData(SolidBooleanPipeline.InputRepairModes.Refuse, false)]
        [InlineData(SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet, true)]
        public void ASheetThatShouldBeThickened_IsNotLeftOutUnsaid(SolidBooleanPipeline.InputRepairModes repair, bool refused)
        {
            DMesh3 m = Box(0, 0, 0, 2, 2, 2);
            for (int k = 0; k < 2; ++k) {
                int a = m.AppendVertex(new Vector3d(0, 2, 2)), b = m.AppendVertex(new Vector3d(2, 2, 2)), c = m.AppendVertex(new Vector3d(2, 2, 3)), d = m.AppendVertex(new Vector3d(0, 2, 3));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            foreach (bool strict in new[] { true, false }) {
                var p = new SolidBooleanPipeline(m, Box(10, 0, 0, 11, 1, 1), Ops.Union) { InputRepair = repair, RepairOnRefusalRefuseNotConfirmed = strict };
                Assert.Equal(!(refused && strict), p.Compute());
                if (refused && strict) {
                    Assert.True(p.Report.RepairResultRefused);
                    Assert.Contains("lacks 1 open sheet(s) that ThickenOpenSheet asks to thicken", string.Join(" ", p.Report.Route.Select(x => x.Change)));
                    continue;
                }
                Assert.Equal(9, Invariance.Volume(p.Result), 9);
                Assert.Equal(4, Assert.Single(p.Report.LeftOutParts).Triangles);
                Assert.Equal(refused, p.Report.RepairVolumeNotConfirmed);
            }
        }

        // turned by an angle that fits no axis: the corners of a flat sheet are then not quite in one plane, and the repair closes it with a second copy of itself, the other way round
        static DMesh3 Oblique(DMesh3 m)
        {
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37);
            m = new DMesh3(m);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, q * m.GetVertex(v));
            return m;
        }
        static DMesh3 Square(double x0, double x1, double z, bool otherDiagonal = false)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x0, x0, z)), b = m.AppendVertex(new Vector3d(x1, x0, z)), c = m.AppendVertex(new Vector3d(x1, x1, z)), d = m.AppendVertex(new Vector3d(x0, x1, z));
            m.AppendTriangle(a, b, otherDiagonal ? d : c);
            m.AppendTriangle(otherDiagonal ? b : a, c, d);
            return m;
        }

        [Theory]
        [InlineData(0.0, 0.002, 0)] [InlineData(0.1, 0.002, 0)] [InlineData(0.0, 0.02, 0)] [InlineData(1.0, 0.02, 0)]
        [InlineData(0.0, 0.02, 1)] [InlineData(0.1, 0.002, 1)]
        [InlineData(0.0, 0.002, 2)] [InlineData(0.1, 0.02, 2)] [InlineData(1.0, 0.02, 2)]
        public void ALidThatTheRepairClosesWithItsOwnCopy_IsLeftOutAllTheSame(double wider, double above, int stored)
        {
            // (stored: once, twice the same way round, twice with other triangles)
            DMesh3 body = Join(Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), Square(1 - wider, 3 + wider, 2 + above));
            if (stored > 0)
                body = Join(body, Square(1 - wider, 3 + wider, 2 + above, stored == 2));
            DMesh3 far = Oblique(LidBlock(10, 0, 0, 11, 1, 1));
            body = Oblique(body);

            // the pit is worth 6, the solid 26 + 1
            var strict = new SolidBooleanPipeline(body, far, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = false, RepairOnRefusalRefuseNotConfirmed = true };
            Assert.False(strict.Compute());
            var marked = new SolidBooleanPipeline(body, far, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = false, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(marked.Compute(), marked.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(marked.Result));
            Assert.NotEmpty(marked.Report.LeftOutParts);
            Assert.True(marked.Report.RepairVolumeNotConfirmed);
            Assert.InRange(marked.Report.LeftOutVolumeShare, 0.15, 0.4);
        }

        [Theory]
        [InlineData(ExactMeshBoolean.OrientationModes.Refuse, false)] [InlineData(ExactMeshBoolean.OrientationModes.Refuse, true)]
        [InlineData(ExactMeshBoolean.OrientationModes.ByNesting, false)] [InlineData(ExactMeshBoolean.OrientationModes.ByNesting, true)]
        public void AnObliqueFlatSheetStoredTwice_IsNamed_AndWorthNothing(ExactMeshBoolean.OrientationModes orientation, bool otherDiagonal)
        {
            DMesh3 sheet = Oblique(Join(Square(-1, 2, 0), Square(-1, 2, 0, otherDiagonal)));
            MeshTransforms.Translate(sheet, 6, 1, 0);
            DMesh3 body = Join(LidBlock(-.5, -.6, -.7, 1.5, 1.4, 1.3), sheet), other = LidBlock(-1, -1, -1, 1, 1, 1);
            var p = new SolidBooleanPipeline(body, other, Ops.Union) { Orientation = orientation, RepairOnRefusal = true, RepairOnRefusalNewSurface = false, RepairOnRefusalRefuseNotConfirmed = true };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.Equal(4, p.Report.LeftOutParts.Sum(x => x.Triangles));
        }

        [Fact]
        public void ALidStoredTwiceWithOtherTriangles_IsMarked_WithByNesting()
        {
            DMesh3 body = Oblique(Join(Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), Square(1, 3, 2.02), Square(1, 3, 2.02, true)));
            var p = new SolidBooleanPipeline(body, Oblique(LidBlock(10, 0, 0, 11, 1, 1)), Ops.Union) { Orientation = ExactMeshBoolean.OrientationModes.ByNesting };
            Assert.True(p.Compute(), p.Error);
            Assert.NotEmpty(p.Report.LeftOutParts);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a flat lid over the pit (6 of 26): how it is stored, how high it lies and how far it reaches over the rim. It never vanishes without a mark, whether the repair sews it to the solid as a fold, closes it
        // with its own copy or the boolean cancels it
        [Theory]
        [InlineData(ExactMeshBoolean.OrientationModes.Refuse)]
        [InlineData(ExactMeshBoolean.OrientationModes.AreaMajority)]
        [InlineData(ExactMeshBoolean.OrientationModes.ByNesting)]
        public void NoLidOverAPit_IsLostUnsaid(ExactMeshBoolean.OrientationModes orientation)
        {
            DMesh3 pit = Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), far = LidBlock(10, 0, 0, 11, 1, 1);
            int answered = 0;
            foreach (bool oblique in new[] { false, true })
                foreach (double above in new[] { 0, 0.002, 0.02, -0.02 })
                    foreach (double wider in above < 0 ? new[] { 0.0 } : new[] { 0, 0.1, 1 })
                        foreach (string stored in new[] { "once", "both sides", "twice", "twice, other triangles" }) {
                            DMesh3 lid = Square(1 - wider, 3 + wider, 2 + above);
                            DMesh3 m = Join(pit, stored == "both sides" ? BothSides(lid) : lid);
                            if (stored.StartsWith("twice"))
                                m = Join(m, Square(1 - wider, 3 + wider, 2 + above, stored != "twice"));
                            var p = new SolidBooleanPipeline(oblique ? Oblique(m) : m, oblique ? Oblique(far) : far, Ops.Union) { Orientation = orientation };
                            if (p.Compute() == false)
                                continue;
                            ++answered;
                            Assert.True(p.Report.RepairVolumeNotConfirmed && p.Report.LeftOutParts.Count > 0, "oblique " + oblique + ", above " + above + ", wider " + wider + ", stored " + stored);
                        }
            Assert.True(answered > 15, answered.ToString());
        }

        // a lid of n x n squares, each copy with diagonals of its own
        static DMesh3 GridLid(double wider, double z, int n, int seed, bool turned)
        {
            var random = new Random(seed);
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    m.AppendVertex(new Vector3d(1 - wider + (2 + 2 * wider) * i / n, 1 - wider + (2 + 2 * wider) * j / n, z));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * (n + 1) + j, b = a + n + 1, c = b + 1, d = a + 1;
                    bool other = random.Next(2) == 0;
                    m.AppendTriangle(a, b, other ? d : c);
                    m.AppendTriangle(other ? b : a, c, d);
                }
            if (turned)
                m.ReverseOrientation();
            return m;
        }

        [Theory]
        [InlineData("+-", 1, 4, 0.0)] [InlineData("+-", 1, 4, 0.1)] [InlineData("-+", 2, 1, 0.1)] [InlineData("+-", 3, 1, 0.0)]
        [InlineData("++", 2, 1, 0.0)] [InlineData("+-+", 3, 1, 0.1)] [InlineData("+--", 2, 1, 0.0)] [InlineData("-++", 1, 1, 0.1)]
        public void ALidInSeveralCopiesWithOtherTriangles_IsNamedAndMarked(string copies, int n, int seed, double wider)
        {
            DMesh3 given = Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3));
            for (int k = 0; k < copies.Length; ++k)
                given = Join(given, GridLid(wider, 2.01, n, seed + k, copies[k] == '-'));
            foreach (bool oblique in new[] { false, true }) {
                DMesh3 body = oblique ? Oblique(given) : given, far = LidBlock(10, 0, 0, 11, 1, 1);
                var p = new SolidBooleanPipeline(body, oblique ? Oblique(far) : far, Ops.Union);
                if (p.Compute() == false)
                    continue;       // (refused: nothing is lost in silence)
                Assert.InRange(Invariance.Volume(p.Result), 26.99, 27.01);
                Assert.NotEmpty(p.Report.LeftOutParts);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.InRange(p.Report.LeftOutVolumeShare, 0.15, 0.8);
            }
        }

        // the lid as above, stored with both sides, needs no repair: this one never was refused
        [Fact]
        public void ALidWithBothSidesAndOtherTriangles_NeedsNoRepair_AndIsMarked()
        {
            DMesh3 given = Join(Join(Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), Square(.9, 3.1, 2.01)), Square(.9, 3.1, 2.01, true));
            var back = new HashSet<int>(given.TriangleIndices().OrderByDescending(t => t).Take(2));
            foreach (int t in back)
                given.ReverseTriOrientation(t);
            var p = new SolidBooleanPipeline(given, LidBlock(10, 0, 0, 11, 1, 1), Ops.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.Empty(p.Report.RepairedInputs);
            Assert.Equal(4, p.Report.LeftOutParts.Sum(x => x.Triangles));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // the same lid sewn to the rim of the pit
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ALidOnTheRimWithBothSidesAndOtherTriangles_IsMarked(bool oblique)
        {
            DMesh3 lid = Square(1, 3, 2, true);
            lid.ReverseOrientation();
            DMesh3 given = Join(Join(Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), Square(1, 3, 2)), lid), far = LidBlock(10, 0, 0, 11, 1, 1);
            var p = new SolidBooleanPipeline(oblique ? Oblique(given) : given, oblique ? Oblique(far) : far, Ops.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.InRange(Invariance.Volume(p.Result), 26.99, 27.01);
            Assert.Equal(4, p.Report.LeftOutParts.Sum(x => x.Triangles));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a body with sides, however thin, is no lid
        [Theory]
        [InlineData(1e-8)] [InlineData(1e-6)]
        public void AVeryThinSlabOverAPit_GetsNoMark(double thick)
        {
            DMesh3 given = Join(Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), LidBlock(.9, .9, 2.01, 3.1, 3.1, 2.01 + thick));
            var p = new SolidBooleanPipeline(given, LidBlock(10, 0, 0, 11, 1, 1), Ops.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.Empty(p.Report.LeftOutParts);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // (a floor under a roof and a wall beside them, both with a body on the middle of a face)
        static DMesh3 FloorAndWall(double gap) => Join(Box(0, 0, 0, 10, 10, 1), Box(1, 1, 1 + gap, 9, 9, 2), Box(0, 0, 4, 10, 10, 5), Box(10.5, 0, 0, 11.5, 10, 5), Box(11.5 + gap, 1, .5, 12, 9, 4.5));

        // a floor under a roof, and a body on the middle of the floor. The floor bounds the solid beside the body: it was taken for a sheet, and the room under the roof for a pit it closed (web pair 754)
        [Theory]
        [InlineData(0)] [InlineData(1e-7)]
        public void AFaceThatABodyTouchesInItsMiddle_IsNotLeftOut(double gap)
        {
            DMesh3 given = FloorAndWall(gap);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                foreach (bool sameTriangles in new[] { true, false }) {
                    DMesh3 copy = new DMesh3(m);
                    if (sameTriangles == false)
                        foreach (int t in m.TriangleIndices())      // (each split at its centre, as a repair splits them)
                            Assert.Equal(MeshResult.Ok, copy.PokeTriangle(t, out _));
                    SolidBooleanPipeline.CopyDifference d = SolidBooleanPipeline.CopyDifference.Find(m, copy, false, () => false);
                    Assert.True(d.Parts.Count == 0 && d.LeftOut.Count == 0, s.Name + " " + sameTriangles + " " + d.Parts.Count);
                }
            }
        }

        // a repair that keeps such a body: its result was refused for "parts left out that could enclose" a multiple of the solid
        [Theory]
        [InlineData(Ops.Union)] [InlineData(Ops.Intersection)] [InlineData(Ops.Difference)]
        public void ARepairedInputWithABodyOnAFace_IsConfirmed(Ops op)
        {
            DMesh3 given = Join(FloorAndWall(1e-7), Holed()), tool = Box(8, 8, -1, 11, 12, 6);
            MeshTransforms.Translate(given, -20, 0, 0);
            MeshTransforms.Translate(tool, -20, 0, 0);
            SolidBooleanPipeline p = Run(given, tool, op);
            Assert.True(p.Status == PS.Success, Text(p));
            Assert.Empty(p.Report.LeftOutParts);
            Assert.True(p.Result.IsClosed());
        }

        // a lid with a pillar through its middle: solid on both sides there, and nothing around it. It is lost all the same
        [Fact]
        public void ALidWithAPillarThroughItsMiddle_IsLeftOut()
        {
            DMesh3 given = Join(Pit(), Box(0.7, 0.7, 0.1, 1.3, 1.3, 3), BothSides(Square(0.3, 0.3, 1.7, 1.7, 2)));
            SolidBooleanPipeline.CopyDifference d = SolidBooleanPipeline.CopyDifference.Find(given, given, false, () => false);
            Assert.Equal(4, d.Parts.Sum(x => x.Triangles));
            Assert.InRange(d.LeftOut.Sum(x => x.Volume), 1.0, 4.0);
        }

        // a sheet through solid that closes a slit 0.8 wide: 6 x 6 points of its two triangles all miss the slit
        [Fact]
        public void ASheetThroughSolidThatClosesANarrowSlit_IsLeftOut()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(Join(Minus(LidBlock(0, 0, 0, 10, 10, 10), LidBlock(3.1, 2, 1, 3.9, 8, 11)), BothSides(Square(0.5, 0.5, 9.5, 9.5, 9))), s);
                SolidBooleanPipeline.CopyDifference d = SolidBooleanPipeline.CopyDifference.Find(m, m, false, () => false);
                Assert.Equal(4, d.Parts.Sum(x => x.Triangles));
                Assert.InRange(d.LeftOut.Sum(x => x.Volume) / Math.Pow(s.Scale, 3), 0.02 * 957, 0.1 * 957);
            }
            // (as given it cancels in the boolean, and the result says so)
            var p = new SolidBooleanPipeline(Join(Minus(LidBlock(0, 0, 0, 10, 10, 10), LidBlock(3.1, 2, 1, 3.9, 8, 11)), BothSides(Square(0.5, 0.5, 9.5, 9.5, 9))), LidBlock(20, 0, 0, 21, 1, 1), Ops.Union) { RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), Text(p));
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a lid of n x k cells; diagonals: which cells have the first one
        static DMesh3 Grid(double x0, double x1, double z, int n, int k, System.Func<int, bool> first, bool down)
        {
            var m = new DMesh3();
            for (int j = 0; j <= k; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(x0 + (x1 - x0) * i / n, x0 + (x1 - x0) * j / k, z));
            for (int j = 0; j < k; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, d = a + n + 1, c = d + 1;
                    m.AppendTriangle(a, b, first(j * n + i) ? c : d);
                    m.AppendTriangle(first(j * n + i) ? a : b, c, d);
                }
            if (down)
                m.ReverseOrientation();
            return m;
        }

        // a thin plate without sides over a pit: its two rims run along each other, so the repair joins them (#4679), and the plate and the hollow space below are kept
        [Theory]
        [InlineData(ExactMeshBoolean.OrientationModes.Refuse)] [InlineData(ExactMeshBoolean.OrientationModes.AreaMajority)] [InlineData(ExactMeshBoolean.OrientationModes.ByNesting)]
        public void AThinPlateWithoutSides_IsKeptAsAPlate(ExactMeshBoolean.OrientationModes orientation)
        {
            DMesh3 pit = Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), far = LidBlock(10, 0, 0, 11, 1, 1);
            DMesh3 m = Join(pit, Grid(1, 3, 2, 1, 3, i => true, false), Grid(1, 3, 2 + 3e-4, 1, 3, i => false, true));
            var p = new SolidBooleanPipeline(m, far, Ops.Union) { Orientation = orientation, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute());
            Assert.True(p.Result.IsClosed());
            var tree = new DMeshAABBTree3(p.Result, true);
            Assert.True(tree.IsInside(new Vector3d(2.1, 2.05, 2.00015)), "the plate is lost");
            Assert.False(tree.IsInside(new Vector3d(2.1, 2.05, 1.2)), "the pit is filled");
            // (the block without its pit, the far box and the plate)
            Assert.Equal(26 + 1 + 4 * 3e-4, MeshMeasurements.VolumeArea(p.Result, p.Result.TriangleIndices(), p.Result.GetVertex).x, 5);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // lids of several layers: both sides and one more with the other diagonals; three with diagonals of their own; two of different size that are farther apart than a fold, but thinner than the check of the result sees
        [Theory]
        [InlineData("both sides and other diagonals")] [InlineData("three layers")] [InlineData("a thin plate without sides")]
        public void ALidOfSeveralLayers_IsNotLostUnsaid(string layers)
        {
            DMesh3 pit = Minus(LidBlock(0, 0, 0, 4, 4, 2), LidBlock(1, 1, .5, 3, 3, 3)), far = LidBlock(10, 0, 0, 11, 1, 1);
            int answered = 0;
            bool all(int i) => true;
            bool none(int i) => false;
            bool half(int i) => i % 2 == 0;
            foreach (ExactMeshBoolean.OrientationModes orientation in new[] { ExactMeshBoolean.OrientationModes.Refuse, ExactMeshBoolean.OrientationModes.AreaMajority, ExactMeshBoolean.OrientationModes.ByNesting })
                foreach (bool oblique in new[] { false, true }) {
                    DMesh3 m = layers == "three layers" ? Join(pit, Grid(1, 3, 2, 3, 2, all, false), Grid(1, 3, 2, 3, 2, half, true), Grid(1, 3, 2, 3, 2, none, false))
                        : layers == "a thin plate without sides" ? Join(pit, Grid(1, 3, 2, 1, 3, all, false), Grid(1.1, 2.9, 2 + 3e-4, 1, 3, none, true))
                        : Join(pit, Grid(.5, 3.5, 2.0001, 1, 2, all, false), Grid(.5, 3.5, 2.0001, 1, 2, all, true), Grid(.5, 3.5, 2.0001, 1, 2, none, true));
                    var p = new SolidBooleanPipeline(oblique ? Oblique(m) : m, oblique ? Oblique(far) : far, Ops.Union) { Orientation = orientation, RepairOnRefusalRefuseNotConfirmed = false };
                    if (p.Compute() == false)
                        continue;
                    ++answered;
                    Assert.True(p.Report.RepairVolumeNotConfirmed, orientation + " " + oblique);
                    Assert.InRange(p.Report.LeftOutVolumeShare, 0.15, 1.0);
                }
            Assert.True(answered >= 3, answered.ToString());
        }
    }
}
