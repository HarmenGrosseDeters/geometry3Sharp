using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Walls of which the file does not say whether they are those of a hollow space or a body stored inside out (#3930, #3947): across the joint of several bodies, and under a hole of the
    /// body around them. MeshRobustRepair names them, the result had no mark before
    /// </summary>
    public class MeshRobustRepairHollowReadingTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, bool outward = true, int n = 2)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) > 0 != outward) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        // two bodies that touch at x = 0
        static DMesh3 Left() { return Box(new Vector3d(-0.5, 0, 0), new Vector3d(0.5, 1, 1)); }
        static DMesh3 Right(int n = 2) { return Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1), true, n); }

        static MeshRobustRepair Repaired(DMesh3 input, bool lostSurface = true)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48, MarkLostSurface = lostSurface };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.Equal("0 0", r.HollowSpacesFilled + " " + r.UnclearShellsFilled);
            return r;
        }

        /// <summary> a wall in several bodies together can be that of a hollow space or a body inside out, the file does not say which: it is counted, and the result is solid there </summary>
        [Fact]
        public void AWallAcrossSeveralBodies_IsCounted()
        {
            Func<double, DMesh3> wall = y => Box(new Vector3d(0, y, 0), new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 two = Joined(Left(), Right(4), wall(0)), core = Joined(two, Box(new Vector3d(0.02, 0, 0), new Vector3d(0.67, 0.58, 0.58)));
            // each body has a hollow of its own, and a pair more to the right
            DMesh3 pairs = Joined(two, Box(new Vector3d(-0.85, 0, 0), new Vector3d(0.1, 0.1, 0.1), false), MeshTransformed(two, new Vector3d(5, 0, 0)));
            // the box of the wall lies in the box of the first body, but the wall does not lie in that body
            DMesh3 angle = Joined(Box(new Vector3d(-0.5, 0, -1), new Vector3d(0.5, 1, 2)), Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1)), wall(0));
            DMesh3 mirror = new DMesh3(two);
            mirror.ReverseOrientation();
            // in one body, but another one has more than half of it, too (`both`). None: in one body (another one touches it), a part that reaches out, and a body inside out beside others
            DMesh3 one = Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1)), wall(0));
            DMesh3 both = Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Box(new Vector3d(0.6, 0, 0), new Vector3d(1, 1, 1)), wall(0));
            DMesh3 outside = Joined(Left(), Right(), wall(0.5));
            DMesh3 beside = Joined(Left(), Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1), false), Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1)));
            foreach (Similarity sim in Similarity.All()) {
                IEnumerable<int> counts = new[] { two, core, pairs, angle, mirror, one, both, outside, beside }.Select(m => MeshRobustRepairWallsAcross.Count(Invariance.Transformed(m, sim), () => false));
                Assert.Equal(sim.Name + " 1 1 2 1 1 0 1 0 0", sim.Name + " " + string.Join(" ", counts));
                MeshRobustRepair r = Repaired(Invariance.Transformed(two, sim), false);
                Assert.Equal(1, r.WallsAcrossBodies);
                Assert.InRange(Invariance.Volume(r.Mesh) / Math.Pow(sim.Scale, 3), 7.999, 8.001);      // (solid: as before)
            }
            // twice on one instance, the second time with none
            var again = new MeshRobustRepair(new DMesh3(two)) { SolidifyResolution = 48 };
            Assert.True(again.Apply());
            Assert.True(again.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
            again.Mesh = new DMesh3(one);
            Assert.True(again.Apply());
            Assert.Equal(0, again.WallsAcrossBodies);
            Assert.Equal(MeshRobustRepair.Losses.None, again.ResultLosses);
            AssertNoneInACleanFile(again, two);
        }

        /// <summary> without a result there is nothing to mark </summary>
        [Fact]
        public void WithoutAResult_NoWallIsCounted()
        {
            DMesh3 file = Joined(Left(), Right(4), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false));
            Assert.Equal(1, MeshRobustRepairWallsAcross.Count(file, () => false));
            var r = new MeshRobustRepair(file) { RepairF = x => new DMesh3(), ExactResolve = false, NewSurfaceFallback = false, AlphaWrapFallback = false };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.None, r.ResultPath);
            Assert.Equal(0, r.WallsAcrossBodies);
            Assert.False(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
        }

        /// <summary> such a result has a mark of its own: with every option that may replace the result, without the measure of lost surface, and beside another mark. No other result has it </summary>
        [Theory]
        [InlineData("default")]
        [InlineData("no lost surface")]
        [InlineData("repair lost surface")]
        [InlineData("refuse open surfaces")]
        [InlineData("keep exact on loss")]
        [InlineData("plain grid")]
        [InlineData("wrap")]
        public void AWallAcrossSeveralBodies_IsMarkedAsUnclear(string option)
        {
            const MeshRobustRepair.Losses Unclear = MeshRobustRepair.Losses.UnclearHollowSpace;
            DMesh3 wall = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false);
            var r = new MeshRobustRepair(Joined(Left(), Right(4), wall)) { SolidifyResolution = 48 };
            if (option == "no lost surface")
                r.MarkLostSurface = false;
            else if (option == "repair lost surface")
                r.RepairLostSurface = true;
            else if (option == "refuse open surfaces")
                r.RefuseOpenSurfaces = true;
            else if (option == "keep exact on loss")
                r.KeepExactOnLoss = true;
            else if (option == "plain grid")
                r.MinVolumeIoU = 0;
            else if (option == "wrap") {
                r.ExactResolve = false;
                r.SkipSolidifyForTests = true;
            }
            if (option == "wrap" || option == "repair lost surface")
                r.WrapRelativeAlpha = 8;
            r.Apply();
            Assert.Equal(1, r.WallsAcrossBodies);
            Assert.Equal(Unclear, r.ResultLosses & Unclear);
            if (option != "default")
                return;
            MeshRobustRepair none = Repaired(Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1)), wall));
            Assert.Equal(0, none.WallsAcrossBodies);
            Assert.Equal(MeshRobustRepair.Losses.None, none.ResultLosses);
        }

        static DMesh3 MeshTransformed(DMesh3 mesh, Vector3d by)
        {
            var m = new DMesh3(mesh);
            MeshTransforms.Translate(m, by);
            return m;
        }

        [Fact]
        public void PartsThatAreNoWallAcrossSeveralBodies_AreNotCounted()
        {
            DMesh3 file = Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false)), solid = Box(Vector3d.Zero, new Vector3d(1, 1, 1));
            Func<DMesh3, int> count = m => MeshRobustRepairWallsAcross.Count(m, () => false);
            Assert.Equal(1, count(file));
            Assert.Equal(1, count(Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.4), new Vector3d(0.7, 0.6, 0.6), false))));      // (up to the top of the bodies)
            // a part that reaches out of the bodies, one of which a tenth lies in the gap between them, and a thin hollow body inside out with two rooms that bridges a wide gap (the walls of
            // its rooms are not around it)
            Assert.Equal(0, count(Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.7), new Vector3d(0.7, 0.6, 0.6), false))));
            Assert.Equal(0, count(Joined(Left(), Box(new Vector3d(0.7, 0, 0), new Vector3d(0.5, 1, 1)), Box(new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0.6, 0.6), false, 7))));
            DMesh3 apart = Joined(Left(), Box(new Vector3d(1.1, 0, 0), new Vector3d(0.5, 1, 1))), bridge = Box(new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 rooms = Joined(Box(new Vector3d(-0.05, 0, 0), new Vector3d(0.345, 0.595, 0.595)), Box(new Vector3d(0.65, 0, 0), new Vector3d(0.345, 0.595, 0.595)));
            Assert.Equal(0, count(Joined(apart, bridge, rooms)));
            Assert.Equal(0, count(Joined(Left(), Right(), solid)));
            // walls of 12 triangles whose centres all lie in the bodies: a side of the wall reaches out of them beside the centres, or into a thin body that it runs against
            Func<Vector3d, Vector3d, bool, DMesh3> from = (lo, hi, outward) => Box(0.5 * (lo + hi), 0.5 * (hi - lo), outward);
            DMesh3 bodies = Joined(from(new Vector3d(0, 1, 1), new Vector3d(6, 5, 5), true), from(new Vector3d(1, 0, 0), new Vector3d(4, 3, 3), true));
            Assert.Equal(0, count(Joined(bodies, from(new Vector3d(0, 0, 1), new Vector3d(5, 4, 2), false))));
            Assert.Equal(1, count(Joined(bodies, from(new Vector3d(1, 0, 1), new Vector3d(4, 4, 2), false))));
            DMesh3 thin = from(new Vector3d(-0.1, -1, -1), new Vector3d(0.1, 1, 1), true), far = from(new Vector3d(5, 0, 0), new Vector3d(9, 4, 4), true);
            Assert.Equal(1, count(Joined(from(new Vector3d(-2, -1, -1), new Vector3d(-0.1, 1, 1), false), thin, from(new Vector3d(0.1, -1, -1), new Vector3d(2, 1, 1), false), far, from(new Vector3d(-1, -0.5, -0.5), new Vector3d(1, 0.5, 0.5), false))));
            Assert.Equal(0, MeshRobustRepairWallsAcross.Count(file, () => true));
        }

        /// <summary> some of the bodies around the wall are stored inside out themselves: the wall runs against the others </summary>
        [Fact]
        public void AWallAcrossBodiesOfWhichSomeAreInsideOut_IsCounted()
        {
            Func<double, bool, DMesh3> body = (x, outward) => Box(new Vector3d(x, 0, 0), new Vector3d(0.5, 1, 1), outward);
            Func<bool, bool, bool, bool, DMesh3> file = (a, b, c, wall) => Joined(body(-1, a), body(0, b), body(1, c), Box(new Vector3d(0.05, 0, 0), new Vector3d(1.2, 0.6, 0.6), wall));
            Func<DMesh3, int> count = m => MeshRobustRepairWallsAcross.Count(m, () => false);
            // (a wall that runs like all of the bodies is a body like them)
            string counts = "";
            foreach (bool wall in new[] { false, true })
                foreach (var (a, b, c) in new[] { (true, true, true), (false, true, true), (true, false, true), (false, false, true), (false, true, false), (false, false, false) })
                    counts += count(file(a, b, c, wall)) + " ";
            // (the last three files have more volume inside out: there an outward wall can be one, too)
            Assert.Equal("1 1 1 1 1 0 0 0 0 1 1 1 ", counts);
            // (a wall that runs like the two bodies it lies in, and reaches into a third one by a thousandth)
            Assert.Equal(0, count(Joined(body(-1, false), body(0, false), body(1, true), body(2, true), Box(new Vector3d(-0.3995, 0, 0), new Vector3d(0.9005, 0.6, 0.6), false))));
        }

        /// <summary> the centres of some triangles of the wall lie exactly on the joint of two bodies that are inside out and cut finely: there the fast winding number of both is about 0 </summary>
        [Fact]
        public void AWallWhoseTrianglesHaveTheirCentreOnTheJoint_IsCounted()
        {
            Func<int, int, int, int, int, int, bool, bool, DMesh3> squares = (x0, y0, z0, x1, y1, z1, outward, fine) => {
                int[] lo = { x0, y0, z0 }, size = { x1 - x0, y1 - y0, z1 - z0 };
                var m = new DMesh3();
                for (int side = 0; side < 6; ++side) {
                    int k = side / 2, u = (k + 1) % 3, v = (k + 2) % 3, nu = fine ? size[u] : 1, nv = fine ? size[v] : 1;
                    Func<int, int, int> at = (i, j) => {
                        var p = new double[3];
                        p[k] = lo[k] + (side % 2) * size[k];
                        p[u] = lo[u] + i * size[u] / nu;
                        p[v] = lo[v] + j * size[v] / nv;
                        return m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
                    };
                    for (int i = 0; i < nu; ++i)
                        for (int j = 0; j < nv; ++j) {
                            int[] c = { at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1) };
                            if ((side % 2 == 1) != outward)
                                Array.Reverse(c);
                            m.AppendTriangle(c[0], c[1], c[2]);
                            m.AppendTriangle(c[0], c[2], c[3]);
                        }
                }
                var weld = new MergeCoincidentEdges(m);
                Assert.True(weld.Apply() && m.IsClosed());
                return new DMesh3(m, true);
            };
            foreach (bool turned in new[] { true, false }) {
                DMesh3 bodies = Joined(squares(0, 0, 0, 3, 8, 9, !turned, true), squares(3, 0, 0, 7, 8, 9, !turned, true));
                Assert.Equal(492 + 560, bodies.TriangleCount);
                foreach (bool fine in new[] { false, true })
                    foreach (Similarity sim in Similarity.All())
                        Assert.Equal(sim.Name + " 1", sim.Name + " " + MeshRobustRepairWallsAcross.Count(Invariance.Transformed(Joined(bodies, squares(1, 3, 0, 4, 7, 3, turned, fine)), sim), () => false));
            }
        }

        /// <summary> turned in space, a thin body between two others lies in the box of the wall, but not in the wall </summary>
        [Fact]
        public void AThinBodyInTheBoxOfTheWall_IsAroundIt()
        {
            DMesh3 file = Joined(Box(new Vector3d(-1, 0, 0), new Vector3d(0.9, 0.5, 0.5)), Box(Vector3d.Zero, new Vector3d(0.1, 0.5, 0.5)), Box(new Vector3d(1, 0, 0), new Vector3d(0.9, 0.5, 0.5)), Box(Vector3d.Zero, new Vector3d(1.5, 0.4, 0.4), false, 8));
            MeshTransforms.Rotate(file, Vector3d.Zero, new Quaterniond(new Vector3d(-1, 1, 0).Normalized, 45) * new Quaterniond(new Vector3d(0, 0, 1), 45));
            var parts = new MeshConnectedComponents(file);
            parts.FindConnectedT();
            Func<int, AxisAlignedBox3d> box = i => {
                AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                foreach (int t in parts[i].Indices) b.Contain(file.GetTriBounds(t));
                return b;
            };
            Assert.True(box(3).Contains(box(1)));
            Assert.Equal(1, MeshRobustRepairWallsAcross.Count(file, () => false));
        }

        /// <summary> the boolean pipeline names it for the input that it repairs </summary>
        [Fact]
        public void AWallAcrossSeveralBodies_IsNamedByThePipeline()
        {
            DMesh3 open = Box(new Vector3d(5, 0, 0), new Vector3d(0.5, 0.5, 0.5), true, 3);
            open.RemoveTriangle(0);
            DMesh3 input = Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false), open);
            var p = new SolidBooleanPipeline(new List<DMesh3> { input, Box(new Vector3d(0, 5, 0), new Vector3d(1, 1, 1)) }, ExactMeshBoolean.Operations.Union) { RepairOnRefusal = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            Assert.Equal(1, p.Report.RepairedInputs.Single(r => r.Index == 0).WallsAcrossBodies);
            Assert.Contains(p.Report.Route, step => (step.Change ?? "").Contains("walls in several bodies together, of hollow spaces or of bodies inside out: 1"));
        }

        /// <summary> both counts are in the report of each way in which the pipeline repairs an input </summary>
        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void TheReportOfThePipeline_HasBothCounts(bool underAHole, bool beforeTheOperation)
        {
            // (a body in both files that crosses another one the wrong way round: no copy of MeshAutoRepair passes, so MeshRobustRepair repairs the input)
            DMesh3 input = underAHole ? Joined(UnderAHole(0.75, 0.06), Box(new Vector3d(0, -5, 0), new Vector3d(1, 1, 1)), Box(new Vector3d(0.7, -5.3, 0.2), new Vector3d(1, 1, 1), false)) : Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false));
            DMesh3 open = Box(new Vector3d(5, 0, 0), new Vector3d(0.5, 0.5, 0.5), true, 3);
            open.RemoveTriangle(0);
            var p = new SolidBooleanPipeline(new List<DMesh3> { Joined(input, open), Box(new Vector3d(0, 5, 0), new Vector3d(1, 1, 1)) }, ExactMeshBoolean.Operations.Union) {
                InputRepair = beforeTheOperation ? SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust : SolidBooleanPipeline.InputRepairModes.Refuse,
                RepairOnRefusal = beforeTheOperation == false, RepairOnRefusalRefuseNotConfirmed = false
            };
            p.Compute();
            SolidBooleanInputRepair r = p.Report.RepairedInputs.Single(x => x.Index == 0);
            Assert.Equal("MeshRobustRepair", r.Method);
            Assert.Equal(underAHole ? "0 1" : "1 0", r.WallsAcrossBodies + " " + r.WallsUnderAHole);
            Assert.True(r.RepairLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
        }

        // a body with a hole in its top and a hollow space below it. depth: of the hollow's top below the hole
        static DMesh3 UnderAHole(double hole, double depth, bool inward = true)
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1), true, 9);
            foreach (int t in body.TriangleIndices().ToArray()) {
                Vector3d c = body.GetTriCentroid(t);
                if (c.z > 0.99 && Math.Abs(c.x) < hole && Math.Abs(c.y) < hole)
                    body.RemoveTriangle(t);
            }
            return Joined(new DMesh3(body, true), Box(new Vector3d(0, 0, 0.8 - depth), new Vector3d(0.5, 0.5, 0.2), !inward));
        }

        [Theory]
        [InlineData(0.75, 0.06, true)]
        [InlineData(0.75, 0.2, true)]
        [InlineData(0.5, 0.03, false)]
        public void AWallUnderAHole_HasAMark_EitherWay(double hole, double depth, bool solid)
        {
            // (it can be the wall of a hollow space, or a body stored inside out in front of an open surface: the triangles are the same)
            MeshRobustRepair r = Repaired(UnderAHole(hole, depth));
            Assert.Equal(solid, new DMeshAABBTree3(r.Mesh, true).FastWindingNumber(new Vector3d(0, 0, 0.8 - depth)) > 0.5);
            Assert.Equal(1, r.WallsUnderAHole);
            Assert.True(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
            // (used again with a file where the hollow space is clear: under a small hole)
            var again = new MeshRobustRepair(UnderAHole(hole, depth));
            Assert.True(again.Apply(), again.ResultReason);
            again.Mesh = UnderAHole(0.2, 0.4);
            Assert.True(again.Apply(), again.ResultReason);
            Assert.Equal(7.6, Invariance.Volume(again.Mesh), 6);
            Assert.Equal(0, again.WallsUnderAHole);
            Assert.False(again.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
            AssertNoneInACleanFile(again, UnderAHole(hole, depth));
        }

        // after a file with such a wall, one that is clean as it is
        static void AssertNoneInACleanFile(MeshRobustRepair again, DMesh3 unclear)
        {
            again.Mesh = new DMesh3(unclear);
            Assert.True(again.Apply(), again.ResultReason);
            Assert.Equal(1, again.WallsAcrossBodies + again.WallsUnderAHole);
            again.Mesh = Box(Vector3d.Zero, new Vector3d(1, 1, 1));
            Assert.True(again.Apply(), again.ResultReason);
            Assert.Equal(0, again.WallsAcrossBodies + again.WallsUnderAHole);
            Assert.Equal(MeshRobustRepair.Losses.None, again.ResultLosses);
        }

        [Fact]
        public void AWallUnderAHole_IsCounted_IfTheResultHasSolidAroundIt()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), input = UnderAHole(0.75, 0.06), outward = UnderAHole(0.75, 0.06, false);
            // (closed below the wall: a body by itself above a lower one)
            DMesh3 low = Joined(Box(new Vector3d(0, 0, -0.4), new Vector3d(1, 1, 0.6)), Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2)));
            // (closed below the top of the wall: most of the space is solid, but only half of the wall lies in it)
            DMesh3 half = Box(new Vector3d(0, 0, -0.1), new Vector3d(1, 1, 0.9));
            // (closed far below: the wall and what it encloses are gone)
            DMesh3 open = Box(new Vector3d(0, 0, -0.4), new Vector3d(1, 1, 0.6));
            // (three sides of the body are open: less than half of the directions around the wall are the body's, and the file reads it as a body inside out)
            DMesh3 corner = new DMesh3(UnderAHole(1, 0.06));
            foreach (int t in corner.TriangleIndices().Where(t => corner.GetTriCentroid(t).x > 0.99 || corner.GetTriCentroid(t).y > 0.99).ToArray())
                corner.RemoveTriangle(t);
            corner = new DMesh3(corner, true);
            Assert.InRange(new DMeshAABBTree3(corner, true).FastWindingNumber(new Vector3d(0, 0, 0.74)), -0.9, -0.55);
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, string> count = (m, result) => {
                    DMesh3 given = Invariance.Transformed(m, sim);
                    MeshRobustRepairHollows.Counts counts = MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(result, sim));
                    Assert.Equal(0, counts.Filled);
                    return counts.UnderHole + "";
                };
                Assert.Equal(sim.Name + ": 1 1 0 0 0 1 0", sim.Name + ": " + count(input, body) + " " + count(input, Joined(body, Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2), false)))
                    + " " + count(input, low) + " " + count(outward, body) + " " + count(input, half) + " " + count(input, open) + " " + count(corner, body));
            }
        }
    }
}
