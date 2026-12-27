using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Hollow spaces that MeshRobustRepair did not take for one, so that they came back solid without a mark (#3930, #3947): across the joint of several bodies, under a hole of the
    /// body around them, and with the same extent along x as that body
    /// </summary>
    public class MeshRobustRepairHollowReadingTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, bool outward = true, int n = 2)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) > 0 != outward) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Ball(Vector3d center, double radius)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            if (Invariance.Volume(m) > 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Soup(DMesh3 mesh)
        {
            var m = new DMesh3();
            foreach (Index3i t in mesh.Triangles())
                m.AppendTriangle(m.AppendVertex(mesh.GetVertex(t.a)), m.AppendVertex(mesh.GetVertex(t.b)), m.AppendVertex(mesh.GetVertex(t.c)));
            return m;
        }
        static int Flips(DMesh3 m) { return MeshPostRepairCleanup.OrientationFlips(m, null).Count; }

        // two bodies that touch at x = 0
        static DMesh3 Left() { return Box(new Vector3d(-0.5, 0, 0), new Vector3d(0.5, 1, 1)); }
        static DMesh3 Right(int n = 2) { return Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1), true, n); }

        static MeshRobustRepair Repaired(DMesh3 input, double maxLost = 0.1)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48, MaxLostSurfaceShare = maxLost };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.Equal("0 0", r.HollowSpacesFilled + " " + r.UnclearShellsFilled);
            return r;
        }

        [Fact]
        public void AHollowSpaceAcrossTheJointOfTwoBodies_IsKept()
        {
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false), input = Joined(Left(), Right(), hollow);
            foreach (DMesh3 m in new[] { input, Joined(hollow, Right(4), Left()) }) {
                MeshRobustRepair r = Repaired(m);
                Assert.Equal(8 - 1.4 * 1.44, Invariance.Volume(r.Mesh), 6);
            }
            // two bodies that overlap: solid where both are, as the winding number says
            DMesh3 overlap = Joined(Box(new Vector3d(-0.4, 0, 0), new Vector3d(0.6, 1, 1)), Right(), hollow);
            Assert.Equal(8 - 1.2 * 1.44, Invariance.Volume(Repaired(overlap).Mesh), 6);
            // twice on one instance
            var again = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48 };
            Assert.True(again.Apply());
            var first = new DMesh3(again.Mesh);
            again.Mesh = new DMesh3(input);
            Assert.True(again.Apply());
            Assert.Equal("", Invariance.Difference(first, again.Mesh));
        }

        [Fact]
        public void AHollowSpaceAcrossSeveralBodies_IsNoPartInsideOut()
        {
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false, 3), third = Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1));
            DMesh3 two = Joined(hollow, Left(), Right()), three = Joined(Left(), Box(new Vector3d(0.5, 0, 0), new Vector3d(1.3, 0.6, 0.6), false), Right(), third);
            // (a ball in the middle: its triangles at the joint lie in neither body by itself)
            DMesh3 ball = Joined(Left(), Right(), Ball(new Vector3d(0.001, 0, 0), 0.8));
            // it reaches out of the bodies: an inside-out part that crosses them
            DMesh3 outside = Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.5), new Vector3d(0.7, 0.6, 0.6), false, 3));
            // between two bodies with a gap: its middle lies in none
            DMesh3 gap = Joined(Left(), Box(new Vector3d(1.1, 0, 0), new Vector3d(0.5, 1, 1)), Box(new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0.6, 0.6), false, 7));
            // beside them
            DMesh3 free = Joined(Left(), Right(), Box(new Vector3d(5, 0, 0), new Vector3d(0.7, 0.6, 0.6), false));
            foreach (Similarity sim in Similarity.All()) {
                Assert.Equal(sim.Name + " 0 0 0 1 1 1", sim.Name + " " + string.Join(" ", new[] { two, three, ball, outside, gap, free }.Select(m => Flips(Invariance.Transformed(m, sim)))));
                // the mirror: two bodies inside out around an outward shell. Only the bodies are turned with it, or none and it stays their hollow
                DMesh3 mirror = Invariance.Transformed(two, sim);
                mirror.ReverseOrientation();
                Assert.Equal(sim.Name + " 3", sim.Name + " " + Flips(mirror));
            }
        }

        /// <summary> a box inside out of which only a corner lies outside the bodies around it (seen on a web model): it reaches out of them, so it is a body and not their hollow space </summary>
        [Fact]
        public void AWallWithACornerOutOfTheBodies_IsNoHollowSpace()
        {
            // (2 % of its area, and none of the centres of its 12 triangles)
            DMesh3 low = Box(new Vector3d(0.5, 0, -0.25), new Vector3d(0.5, 1, 0.75)), high = Box(new Vector3d(0.5, -0.275, 0.75), new Vector3d(0.5, 0.725, 0.25));
            DMesh3 wall = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false), file = Joined(Left(), low, high, wall);
            foreach (Similarity sim in Similarity.All())
                Assert.Equal(sim.Name + " 1", sim.Name + " " + Flips(Invariance.Transformed(file, sim)));
            MeshRobustRepair r = Repaired(file);
            Assert.Equal(4 + 3 + 0.725 + 0.7 * 0.15 * 0.1, Invariance.Volume(r.Mesh), 6);
            Assert.Equal(0, r.HollowSpacesAcrossBodies);
            // the check of the result does not take it for a filled hollow space either
            Assert.Equal(0, MeshRobustRepairHollows.Count(file, file, Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)))).Filled);
            // with the corner in a body it is a hollow space
            DMesh3 full = Joined(Left(), low, Box(new Vector3d(0.5, 0, 0.75), new Vector3d(0.5, 1, 0.25)), wall);
            Assert.Equal(0, Flips(full));
            // (the faces between the three bodies are gone in the space, 11 % of all surface: by default such a result is refused)
            Assert.Equal(8 - 1.4 * 1.44, Invariance.Volume(Repaired(full, 1).Mesh), 6);
            var refused = new MeshRobustRepair(new DMesh3(full));
            Assert.False(refused.Apply());
            Assert.Equal(MeshRobustRepair.SurfaceLost, refused.ResultReason);
            Assert.InRange(refused.GoneSurfaceShare, 0.1, 0.12);
            Assert.True(refused.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
            // and with less than a hundredth of the wall outside (0.3 %, seen by some points of a finer wall) it still is one
            DMesh3 nearly = Joined(Left(), Box(new Vector3d(0.5, 0, -0.235), new Vector3d(0.5, 1, 0.765)), Box(new Vector3d(0.5, -0.235, 0.75), new Vector3d(0.5, 0.765, 0.25)),
                Box(new Vector3d(0.25, 0.7, 0.75), new Vector3d(0.25, 0.3, 0.25)), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false, 8));
            Assert.Equal(0, Flips(nearly));
            Assert.Equal(1, MeshRobustRepairHollows.Count(nearly, nearly, Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)))).Filled);
        }

        /// <summary> the finer points of a coarse mesh: enough of them, each in its triangle, the same for every order of the corners, and all parts of the same size </summary>
        [Fact]
        public void SpreadPoints_CoverEachTriangleEvenly()
        {
            var m = new DMesh3();
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(3, 0, 0), c = new Vector3d(1, 2, 0);
            foreach (Vector3d[] t in new[] { new[] { a, b, c }, new[] { b, c, a } })
                m.AppendTriangle(m.AppendVertex(t[0]), m.AppendVertex(t[1]), m.AppendVertex(t[2]));
            Func<int, List<Vector3d>> points = t => MeshPostRepairCleanup.spread_points(m, new[] { t }, false, 0.5).Select(x => x.p).OrderBy(p => Math.Round(p.x, 9)).ThenBy(p => p.y).ToList();
            List<Vector3d> first = points(0), second = points(1);
            Assert.Equal(256, first.Count);
            for (int i = 0; i < first.Count; ++i) {
                Assert.True(first[i].Distance(second[i]) < 1e-9);
                Vector3d q = MathUtil.BarycentricCoords(new Vector3d(first[i].x, first[i].y, 0), a, b, c);
                Assert.True(q.x > 0.01 && q.y > 0.01 && q.z > 0.01 && first[i].z == -0.5);
            }
            Assert.True((first.Aggregate(Vector3d.Zero, (s, p) => s + p) / 256).Distance(new Vector3d(4 / 3.0, 2 / 3.0, -0.5)) < 1e-9);
            Assert.True(first.Zip(first.Skip(1), (p, q) => p.Distance(q)).Min() > 0.05);
        }

        /// <summary> a wall in several bodies together can be a hollow space or a body inside out, the file does not say which: the result has the space and counts it </summary>
        [Fact]
        public void AHollowSpaceAcrossSeveralBodies_IsCounted()
        {
            Func<double, DMesh3> hollow = y => Box(new Vector3d(0, y, 0), new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 two = Joined(Left(), Right(4), hollow(0)), core = Joined(two, Box(new Vector3d(0.02, 0, 0), new Vector3d(0.67, 0.58, 0.58)));
            // each body has its own, and a pair more to the right
            DMesh3 pairs = Joined(two, Box(new Vector3d(-0.85, 0, 0), new Vector3d(0.1, 0.1, 0.1), false), MeshTransformed(two, new Vector3d(5, 0, 0)));
            // the box of the wall lies in the box of the first body, but the wall does not lie in that body
            DMesh3 angle = Joined(Box(new Vector3d(-0.5, 0, -1), new Vector3d(0.5, 1, 2)), Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1)), hollow(0));
            DMesh3 mirror = new DMesh3(two);
            mirror.ReverseOrientation();
            // none: in one body (another one touches it, or it lies in both), a part that reaches out, and a body inside out beside others
            DMesh3 one = Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1)), hollow(0));
            DMesh3 both = Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Box(new Vector3d(0.6, 0, 0), new Vector3d(1, 1, 1)), hollow(0));
            DMesh3 outside = Joined(Left(), Right(), hollow(0.5));
            DMesh3 beside = Joined(Left(), Box(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 1), false), Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1)));
            foreach (Similarity sim in Similarity.All()) {
                string counts = string.Join(" ", new[] { two, core, pairs, angle, mirror, one, both, outside, beside }.Select(m => Repaired(Invariance.Transformed(m, sim)).HollowSpacesAcrossBodies));
                Assert.Equal(sim.Name + " 1 1 2 1 1 0 0 0 0", sim.Name + " " + counts);
            }
            // twice on one instance, the second time with none
            var again = new MeshRobustRepair(new DMesh3(two)) { SolidifyResolution = 48 };
            Assert.True(again.Apply());
            Assert.True(again.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
            again.Mesh = new DMesh3(one);
            Assert.True(again.Apply());
            Assert.Equal(0, again.HollowSpacesAcrossBodies);
            Assert.Equal(MeshRobustRepair.Losses.None, again.ResultLosses);
        }

        /// <summary> such a result has a mark of its own: with every option that may replace the result, without the measure of lost surface, and beside another mark. No other result has it </summary>
        [Fact]
        public void AHollowSpaceAcrossSeveralBodies_IsMarkedAsUnclear()
        {
            const MeshRobustRepair.Losses Unclear = MeshRobustRepair.Losses.UnclearHollowSpace;
            DMesh3 wall = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false), two = Joined(Left(), Right(4), wall);
            DMesh3 one = Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Box(new Vector3d(1.5, 0, 0), new Vector3d(0.5, 1, 1)), wall);
            foreach (Action<MeshRobustRepair> set in new Action<MeshRobustRepair>[] { r => { }, r => r.MarkLostSurface = false, r => { r.RepairLostSurface = true; r.WrapRelativeAlpha = 30; }, r => r.RefuseOpenSurfaces = true, r => r.KeepExactOnLoss = true,
                    r => r.MinVolumeIoU = 0 }) {
                foreach (DMesh3 file in new[] { two, one }) {
                    var r = new MeshRobustRepair(new DMesh3(file)) { SolidifyResolution = 48 };
                    set(r);
                    // (with OpenSurface: the faces of the joint in the hollow space are gone, which RefuseOpenSurfaces refuses. The marks are there after a refusal too)
                    Assert.Equal(file == two && r.RefuseOpenSurfaces ? MeshRobustRepair.OpenSurfaceLost : "", r.Apply() ? "" : r.ResultReason);
                    Assert.Equal(file == one ? MeshRobustRepair.Losses.None : r.MarkLostSurface || r.RepairLostSurface ? Unclear | MeshRobustRepair.Losses.OpenSurface : Unclear, r.ResultLosses);
                    Assert.Equal(file == two ? 1 : 0, r.HollowSpacesAcrossBodies);
                }
            }
        }

        static DMesh3 MeshTransformed(DMesh3 mesh, Vector3d by)
        {
            var m = new DMesh3(mesh);
            MeshTransforms.Translate(m, by);
            return m;
        }

        /// <summary> a wall that the result does not have as a hollow space is not counted </summary>
        [Fact]
        public void AWallAcrossSeveralBodies_ThatTheResultFills_IsNotCounted()
        {
            DMesh3 file = Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false)), solid = Box(Vector3d.Zero, new Vector3d(1, 1, 1));
            MeshRobustRepairHollowsAcross walls = MeshRobustRepairHollowsAcross.Find(file, () => false);
            Assert.Equal("0 1", walls.CountKept(solid) + " " + walls.CountKept(Joined(solid, Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false))));
            // a result whose hollow space is smaller than the wall, eg from a grid, and one that has nothing at the place at all
            foreach (double part in new[] { 0.98, 0.8 })
                Assert.Equal(1, walls.CountKept(Joined(solid, Box(Vector3d.Zero, part * new Vector3d(0.7, 0.6, 0.6), false))));
            Assert.Equal(0, walls.CountKept(Box(new Vector3d(5, 0, 0), new Vector3d(1, 1, 1))));
            // no such wall: a part that reaches out of the bodies, one of which a tenth lies in the gap between them, and a thin hollow body inside out with two rooms that bridges a wide gap (the walls of
            // its rooms are not around it)
            Assert.Null(MeshRobustRepairHollowsAcross.Find(Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.7), new Vector3d(0.7, 0.6, 0.6), false)), () => false));
            Assert.Null(MeshRobustRepairHollowsAcross.Find(Joined(Left(), Box(new Vector3d(0.7, 0, 0), new Vector3d(0.5, 1, 1)), Box(new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0.6, 0.6), false, 7)), () => false));
            DMesh3 apart = Joined(Left(), Box(new Vector3d(1.1, 0, 0), new Vector3d(0.5, 1, 1))), bridge = Box(new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 rooms = Joined(Box(new Vector3d(-0.05, 0, 0), new Vector3d(0.345, 0.595, 0.595)), Box(new Vector3d(0.65, 0, 0), new Vector3d(0.345, 0.595, 0.595)));
            Assert.Null(MeshRobustRepairHollowsAcross.Find(Joined(apart, bridge, rooms), () => false));
            Assert.Null(MeshRobustRepairHollowsAcross.Find(file, () => true));
            Assert.Null(MeshRobustRepairHollowsAcross.Find(Joined(Left(), Right(), solid), () => false));
        }

        /// <summary> the boolean pipeline names it for the input that it repairs, and sets no mark for it </summary>
        [Fact]
        public void AHollowSpaceAcrossSeveralBodies_IsNamedByThePipeline()
        {
            DMesh3 open = Box(new Vector3d(5, 0, 0), new Vector3d(0.5, 0.5, 0.5), true, 3);
            open.RemoveTriangle(0);
            DMesh3 input = Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false), open);
            var p = new SolidBooleanPipeline(new List<DMesh3> { input, Box(new Vector3d(0, 5, 0), new Vector3d(1, 1, 1)) }, ExactMeshBoolean.Operations.Union) { RepairOnRefusal = true };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            Assert.Equal(8 - 1.4 * 1.44 + 1 + 8, Invariance.Volume(p.Result), 6);
            Assert.Equal(1, p.Report.RepairedInputs.Single(r => r.Index == 0).HollowSpacesAcrossBodies);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
            Assert.Contains(p.Report.Route, step => (step.Change ?? "").Contains("in several bodies together taken for hollow spaces: 1"));
        }

        /// <summary> a hollow across the joint that lies mostly in one of the two bodies stays, also in a file that is inside out as a whole: there it meets the walls of the joint and was turned with the bodies </summary>
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AHollowMostlyInOneOfTwoBodies_IsKept_AlsoInsideOut(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            foreach (double x in new[] { -0.3, -0.2, 0, 0.3 }) {
                DMesh3 file = Joined(Left(), Right(), Box(new Vector3d(x, 0, 0), new Vector3d(0.4, 0.3, 0.3), false)), mirror = new DMesh3(file);
                mirror.ReverseOrientation();
                foreach (DMesh3 m in new[] { file, mirror }) {
                    MeshRobustRepair r = Repaired(Invariance.Transformed(m, sim));
                    double volume = Math.Pow(sim.Scale, 3) * (8 - 0.8 * 0.6 * 0.6);
                    Assert.InRange(Invariance.Volume(r.Mesh), volume * (1 - 1e-6), volume * (1 + 1e-6));
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
                    Assert.Equal(1, r.HollowSpacesAcrossBodies);
                }
            }
        }

        static void AssertVolumeInEveryFrame(DMesh3 file, double volume)
        {
            DMesh3 mirror = new DMesh3(file);
            mirror.ReverseOrientation();
            foreach (Similarity sim in Similarity.All())
                foreach (DMesh3 m in new[] { file, mirror }) {
                    MeshRobustRepair r = Repaired(Invariance.Transformed(m, sim));
                    double v = Math.Pow(sim.Scale, 3) * volume;
                    Assert.InRange(Invariance.Volume(r.Mesh), v * (1 - 1e-6), v * (1 + 1e-6));
                }
        }

        /// <summary> a body that stands across two hollows side by side, one in each of two bodies, is no hollow: the walls around it are in bodies that run outward like it </summary>
        [Fact]
        public void ABodyAcrossTwoHollows_IsKept()
        {
            // (the core reaches through the wall between the hollows, 0.001 thick)
            DMesh3 file = Joined(Left(), Right(), Box(new Vector3d(-0.4005, 0, 0), new Vector3d(0.4, 0.6, 0.6), false), Box(new Vector3d(0.4005, 0, 0), new Vector3d(0.4, 0.6, 0.6), false),
                Box(Vector3d.Zero, new Vector3d(0.45, 0.2, 0.2)));
            AssertVolumeInEveryFrame(file, 8 - 1.6 * 1.44 + (0.9 - 0.001) * 0.16);
            // (most of it in one of the hollows. As built only: inside out it is read as a hollow, with the mark OuterSurface)
            file = Joined(Left(), Right(), Box(new Vector3d(-0.402, 0, 0), new Vector3d(0.398, 0.6, 0.6), false), Box(new Vector3d(0.402, 0, 0), new Vector3d(0.398, 0.6, 0.6), false),
                Box(new Vector3d(-0.25, 0, 0), new Vector3d(0.45, 0.2, 0.2)));
            Assert.Equal(8 - 1.592 * 1.44 + (0.9 - 0.008) * 0.16, Invariance.Volume(Repaired(file).Mesh), 6);
        }

        /// <summary> a hollow across two bodies of which one runs inward: where the result fills it, it is counted. The winding number of that body is -1, so its part of the wall lies in a body too </summary>
        [Fact]
        public void AFilledHollowAcrossTwoBodies_OneOfThemTurned_IsCounted()
        {
            DMesh3 turned = Right();
            turned.ReverseOrientation();
            DMesh3 file = Joined(Left(), turned, Box(new Vector3d(-0.1, 0, 0), new Vector3d(0.4, 0.3, 0.3), false)), solid = Box(Vector3d.Zero, new Vector3d(1, 1, 1));
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(file, sim);
                MeshRobustRepairHollows.Count(m, m, Invariance.Transformed(solid, sim), out int filled, out _);
                Assert.Equal(sim.Name + " 1", sim.Name + " " + filled);
            }
        }

        /// <summary> two bodies that touch, in a hollow of a third one: a hollow across their joint stays </summary>
        [Fact]
        public void AHollowAcrossTwoBodiesInAHollowOfAThird_IsKept()
        {
            DMesh3 third = Joined(Box(Vector3d.Zero, new Vector3d(3, 2, 2)), Box(Vector3d.Zero, new Vector3d(2.5, 1.5, 1.5), false));
            foreach (double x in new[] { 0, 0.3 })
                AssertVolumeInEveryFrame(Joined(third, Left(), Right(), Box(new Vector3d(x, 0, 0), new Vector3d(0.4, 0.3, 0.3), false)), 96 - 45 + 8 - 0.8 * 0.36);
        }

        /// <summary> what stands in a hollow across several bodies lies in those bodies too: it is not turned, and it stays in the result </summary>
        [Fact]
        public void ABodyInAHollowSpaceAcrossSeveralBodies_IsKept()
        {
            Func<double, bool, DMesh3> inside = (half, outward) => Box(new Vector3d(0.05, 0, 0), half * new Vector3d(1, 1, 1), outward);
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 body = Joined(Left(), Right(), hollow, inside(0.4, true)), withHollow = Joined(inside(0.3, false), inside(0.4, true), hollow, Right(), Left());
            // (a thin room around a core: the wall is turned on the outside and the inside)
            DMesh3 thin = Joined(inside(0.4, false), Right(), inside(0.39, true), Left());
            // most of the hollow lies in one of the bodies, and what stands in it reaches into both
            DMesh3 mostly = Joined(Box(new Vector3d(-0.4, 0, 0), new Vector3d(0.6, 1, 1)), Box(new Vector3d(0.6, 0, 0), new Vector3d(0.4, 1, 1)), Box(new Vector3d(0, 0, 0), new Vector3d(0.7, 0.6, 0.6), false), Box(new Vector3d(0.2, 0, 0), new Vector3d(0.3, 0.4, 0.4)));
            foreach (Similarity sim in Similarity.All())
                Assert.Equal(sim.Name + " 0 0 0 0", sim.Name + " " + string.Join(" ", new[] { body, withHollow, thin, mostly }.Select(m => Flips(Invariance.Transformed(m, sim)))));
            // in the hollow of one body: two that touch with a hollow across them; a shell in the hollow and in a second body that reaches into it; two thin hollow bodies inside out, which are turned
            DMesh3 room = Joined(Box(Vector3d.Zero, new Vector3d(2, 2, 2)), Box(Vector3d.Zero, new Vector3d(1.5, 1.5, 1.5), false));
            DMesh3 joint = Joined(room, Left(), Right(), hollow), twice = Joined(room, Box(new Vector3d(1.25, 0, 0), new Vector3d(1.75, 0.9, 0.9)), inside(0.4, false));
            Func<double, DMesh3> turned = z => Joined(Box(new Vector3d(0, 0, z), new Vector3d(0.5, 0.5, 0.5), false), Box(new Vector3d(0, 0, z), 0.99999 * new Vector3d(0.5, 0.5, 0.5)));
            // three hollows of one body that cross: the third lies in the two others together, and stays a hollow
            Func<double, double, DMesh3> hole = (x, half) => Box(new Vector3d(x, 0, 0), new Vector3d(half, 0.5 + half, 0.5 + half), false);
            DMesh3 crossing = Joined(Box(Vector3d.Zero, new Vector3d(2, 2, 2)), hole(-0.6, 0.62), hole(0.6, 0.62), hole(0, 0.4));
            foreach (Similarity sim in Similarity.All())
                Assert.Equal(sim.Name + " 0 0 0 4", sim.Name + " " + string.Join(" ", new[] { joint, twice, crossing, Joined(room, turned(-0.7), turned(0.7)) }.Select(m => Flips(Invariance.Transformed(m, sim)))));
            // the file inside out: all of it is turned
            foreach (DMesh3 m in new[] { body, withHollow, thin }) {
                var mirror = new DMesh3(m);
                mirror.ReverseOrientation();
                Assert.Equal(Shells(m), Flips(mirror));
            }
            double rest = 8 - 1.4 * 1.44;
            Assert.Equal(rest + 0.512, Invariance.Volume(Repaired(body).Mesh), 6);
            Assert.Equal(rest + 0.512 - 0.216, Invariance.Volume(Repaired(withHollow).Mesh), 6);
            Assert.Equal(8 - 0.512 + 0.78 * 0.78 * 0.78, Invariance.Volume(Repaired(thin).Mesh), 6);
            Assert.Equal(rest + 0.6 * 0.64, Invariance.Volume(Repaired(mostly).Mesh), 6);
        }
        static int Shells(DMesh3 m) { var c = new MeshConnectedComponents(m); c.FindConnectedT(); return c.Count; }

        /// <summary> a hollow body with a thin wall, inside out as a whole, that touches another: its own inner wall is not around it, and both of its walls are turned </summary>
        [Fact]
        public void AThinHollowBodyInsideOut_BesideOneThatTouches_IsTurned()
        {
            foreach (double wall in new[] { 1e-4, 1e-3, 1e-1 }) {
                DMesh3 outer = Box(new Vector3d(-0.5, 0, 0), (1 + wall) * new Vector3d(0.5, 1, 1), false), inner = Left();
                foreach (Similarity sim in Similarity.All())
                    foreach (DMesh3 m in new[] { Joined(inner, outer, Right()), Joined(Right(3), outer, inner) })
                        Assert.Equal(sim.Name + " " + wall + " 2", sim.Name + " " + wall + " " + Flips(Invariance.Transformed(m, sim)));
                MeshRobustRepair r = Repaired(Joined(inner, outer, Right()));
                // (its walls and the other body, less what the wall reaches into that)
                Assert.Equal(4 * (Math.Pow(1 + wall, 3) - 1) + 4 - 2 * wall, Invariance.Volume(r.Mesh), 9);
            }
        }

        [Fact]
        public void AFilledHollowAcrossTwoBodies_IsCounted()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), hollow = Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6), false);
            DMesh3 input = Joined(Left(), Right(), hollow), outside = Joined(Left(), Right(), Box(new Vector3d(0, 0, 0.46), new Vector3d(0.7, 0.6, 0.6), false));
            DMesh3 beside = Box(new Vector3d(0, 0, 1.55), new Vector3d(1, 1, 0.55));
            DMesh3 left = Box(new Vector3d(-0.5, 0, 0), new Vector3d(0.5, 1, 1), true, 5), right = Right(5);
            foreach (DMesh3 part in new[] { left, right })
                part.RemoveTriangle(part.TriangleIndices().First(t => part.GetTriCentroid(t).z > 0.99));
            DMesh3 open = Joined(left, right, hollow);
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, string> count = (m, result) => {
                    DMesh3 given = Invariance.Transformed(m, sim);
                    MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(result, sim), out int filled, out int unclear);
                    return filled + " " + unclear;
                };
                Assert.Equal(sim.Name + ": 1 0", sim.Name + ": " + count(input, body));
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(input, Joined(body, hollow)));
                // a part that reaches out of the two a little, also where a third part makes the box around them larger: it crosses them
                // open bodies are not around it (seen on a web model with small parts between open sheets): the winding number alone does not make them solid
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(open, body));
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(outside, body));
                Assert.Equal(sim.Name + ": 0 0", sim.Name + ": " + count(Joined(outside, Box(new Vector3d(0, 0, 1.55), new Vector3d(0.01, 0.01, 0.5))), body));
            }
            Assert.True(MeshRobustRepairHollows.HasInnerShell(input));
            Assert.False(MeshRobustRepairHollows.HasInnerShell(Joined(Left(), Right(), Box(Vector3d.Zero, new Vector3d(0.7, 0.6, 0.6)))));      // (it runs outward)
            Assert.False(MeshRobustRepairHollows.HasInnerShell(outside));
        }

        /// <summary> three bodies side by side, inside out, with a hollow for the most part in the middle one: that body is no hollow around it, so the hollow counts </summary>
        [Fact]
        public void AFilledHollow_InAFileInsideOut_IsCounted()
        {
            Func<double, DMesh3> body = x => Box(new Vector3d(x, 0, 0), new Vector3d(0.5, 1, 1), false);
            DMesh3 file = Joined(body(-1), body(0), body(1), Box(new Vector3d(0.1, 0, 0), new Vector3d(0.3, 0.3, 0.3))), solid = Box(Vector3d.Zero, new Vector3d(1.5, 1, 1));
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 given = Invariance.Transformed(file, sim);
                Assert.Equal(sim.Name + " 1", sim.Name + " " + MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(solid, sim)).Filled);
            }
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
        [InlineData(0.75, 0.06)]
        [InlineData(0.75, 0.2)]
        [InlineData(0.5, 0.03)]
        public void AHollowSpaceUnderAHole_IsKept(double hole, double depth)
        {
            MeshRobustRepair r = Repaired(UnderAHole(hole, depth));
            Assert.Equal(7.6, Invariance.Volume(r.Mesh), 6);
        }

        [Fact]
        public void AWallUnderAHole_IsAHollowSpace_IfTheResultHasItInItsSolid()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), input = UnderAHole(0.75, 0.06), outward = UnderAHole(0.75, 0.06, false);
            // (closed below the wall: a body by itself above a lower one)
            DMesh3 low = Joined(Box(new Vector3d(0, 0, -0.4), new Vector3d(1, 1, 0.6)), Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2)));
            // (closed below the top of the wall, through the space: most of it is solid, so it is lost)
            DMesh3 half = Box(new Vector3d(0, 0, -0.1), new Vector3d(1, 1, 0.9));
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, string> count = (m, result) => {
                    DMesh3 given = Invariance.Transformed(m, sim);
                    return MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(result, sim)).Filled + "";
                };
                Assert.Equal(sim.Name + ": 1 0 0 0 1", sim.Name + ": " + count(input, body) + " " + count(input, Joined(body, Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2), false)))
                    + " " + count(input, low) + " " + count(outward, body) + " " + count(input, half));
            }
        }

        /// <summary> beside two missing sides the winding number of the body falls below 1/2 as well: a closed wall in the solid of the result is a hollow space all the same, and one that runs outward is not </summary>
        [Fact]
        public void AWallBesideTwoMissingSides_IsAHollowSpace()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), open = Box(Vector3d.Zero, new Vector3d(1, 1, 1), true, 9);
            foreach (int t in open.TriangleIndices().ToArray())
                if (open.GetTriCentroid(t).z > 0.99 || open.GetTriCentroid(t).x > 0.99)
                    open.RemoveTriangle(t);
            foreach (Similarity sim in Similarity.All()) {
                Func<bool, int> count = (inward) => {
                    DMesh3 given = Invariance.Transformed(Joined(new DMesh3(open, true), Box(new Vector3d(0.6, 0, 0.6), new Vector3d(0.3, 0.3, 0.3), !inward)), sim);
                    return MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(body, sim)).Filled;
                };
                Assert.Equal(sim.Name + ": 1 0", sim.Name + ": " + count(true) + " " + count(false));
            }
        }

        /// <summary> a wall that is open itself and lies only half in the solid is a scrap beside the hole: it does not refuse the result (Thingi10K 78533). Wholly in the solid it counts </summary>
        [Fact]
        public void AnOpenWallUnderAHole_IsAHollowSpace_OnlyIfAllOfItLiesInTheSolid()
        {
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), half = Box(new Vector3d(0, 0, -0.1), new Vector3d(1, 1, 0.9));
            DMesh3 around = new DMesh3(UnderAHole(0.75, 0.06)), wall = Box(new Vector3d(0, 0, 0.74), new Vector3d(0.5, 0.5, 0.2), false, 9);
            foreach (int t in around.TriangleIndices().ToArray()) {
                Vector3d c = around.GetTriCentroid(t);
                if (Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z))) < 0.99)
                    around.RemoveTriangle(t);       // (the closed wall)
            }
            DMesh3 open = new DMesh3(wall);
            open.RemoveTriangle(open.TriangleIndices().First(t => open.GetTriCentroid(t).z < 0.55));
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, string> count = (w, result) => {
                    DMesh3 given = Invariance.Transformed(Joined(new DMesh3(around, true), new DMesh3(w, true)), sim);
                    return MeshRobustRepairHollows.Count(given, given, Invariance.Transformed(result, sim)).Filled + "";
                };
                Assert.Equal(sim.Name + ": 1 1 1 0", sim.Name + ": " + count(wall, body) + " " + count(wall, half) + " " + count(open, body) + " " + count(open, half));
            }
        }

        /// <summary> the box of the body around it was looked for along x only: with the same extent there the order in the file decided </summary>
        [Fact]
        public void AWallAsWideAsTheBody_IsFound_WhateverTheOrder()
        {
            for (int axis = 0; axis < 3; ++axis)
                foreach (double other in new[] { 0.3, 1.0 }) {
                    var half = new Vector3d(0.3, 0.3, 0.3);
                    half[axis] = 1;
                    half[(axis + 1) % 3] = other;
                    DMesh3 body = Box(Vector3d.Zero, new Vector3d(1, 1, 1)), wall = Box(Vector3d.Zero, half, false);
                    foreach (DMesh3 m in new[] { Joined(body, wall), Joined(wall, body) }) {
                        Assert.True(MeshRobustRepairHollows.HasInnerShell(m), axis + " " + other);
                        MeshRobustRepairHollows.Count(m, m, body, out int filled, out _);
                        Assert.Equal(axis + " " + other + ": 1", axis + " " + other + ": " + filled);
                    }
                }
        }
    }
}
