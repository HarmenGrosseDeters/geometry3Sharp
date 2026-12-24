using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair reads loose triangles as the solid they bound (#3248): the welded copy keeps every triangle, also where three or more meet at an edge, and
    /// a triangle that the file stores more than once counts once (MeshRobustRepairRepeats)
    /// </summary>
    public class MeshRobustRepairWeldedReadingTests
    {
        static DMesh3 Box(Vector3d center, double half, int n)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, new Vector3d(half, half, half)), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        // tid of m as a loose triangle of to
        static void Add(DMesh3 to, DMesh3 m, int tid, bool reversed)
        {
            Index3i t = m.GetTriangle(tid);
            int a = to.AppendVertex(m.GetVertex(t.a)), b = to.AppendVertex(m.GetVertex(t.b)), c = to.AppendVertex(m.GetVertex(t.c));
            to.AppendTriangle(a, reversed ? c : b, reversed ? b : c);
        }
        // the triangles of m as a soup, the ones of copies stored twice, the second one right after the first or (seed) anywhere
        static DMesh3 Soup(DMesh3 m, Func<int, bool> copies, bool reversed, int seed = 0)
        {
            var order = new List<(int Tid, bool Reversed)>();
            foreach (int tid in m.TriangleIndices()) {
                order.Add((tid, false));
                if (copies(tid)) order.Add((tid, reversed));
            }
            if (seed != 0) {
                var rnd = new Random(seed);
                order = order.OrderBy(_ => rnd.Next()).ToList();
            }
            var soup = new DMesh3();
            foreach (var t in order) Add(soup, m, t.Tid, t.Reversed);
            return soup;
        }
        static MeshRobustRepair Repaired(DMesh3 input, double volume, double tolerance = 1e-9)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { FullReading = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.InRange(Invariance.Volume(r.Mesh), volume * (1 - tolerance), volume * (1 + tolerance));
            return r;
        }

        // before: the solidify's 62.94 (one copy) and 59.08 (every third) of 64, with Apply() true
        [Theory]
        [InlineData(false, false, 0)]
        [InlineData(false, true, 0)]
        [InlineData(true, false, 0)]
        [InlineData(true, true, 0)]
        [InlineData(true, false, 3)]
        [InlineData(true, true, 3)]
        public void ATriangleStoredTwice_CountsOnce(bool everyThird, bool reversed, int seed)
        {
            DMesh3 box = Box(Vector3d.Zero, 2, 2);
            DMesh3 soup = Soup(box, t => everyThird ? t % 3 == 1 : t == 24, reversed, seed);
            MeshRobustRepair r = Repaired(soup, 64);
            Assert.Equal(everyThird ? 16 : 1, r.RepeatedTrianglesDropped);
            Assert.Equal(48, r.Mesh.TriangleCount);
            Assert.True(r.ResultPath == MeshRobustRepair.ResultPaths.Repair || r.ResultPath == MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath.ToString());
        }

        // the copies are loose, the box is not: the box's own triangles stay
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LooseCopiesOnAClosedBody_Go(bool reversed)
        {
            DMesh3 box = Box(Vector3d.Zero, 2, 2), input = new DMesh3();
            foreach (int t in box.TriangleIndices())
                if (t % 3 == 1) Add(input, box, t, reversed);
            MeshEditor.Append(input, box);
            MeshRobustRepair r = Repaired(input, 64);
            Assert.Equal(16, r.RepeatedTrianglesDropped);
            Assert.Equal(MeshRobustRepair.ResultPaths.PassThrough, r.ResultPath);
            Assert.Equal(48, r.Mesh.TriangleCount);

            // three copies: two loose ones that face both ways, then the box's own
            input = new DMesh3();
            Add(input, box, 5, !reversed);
            Add(input, box, 5, reversed);
            MeshEditor.Append(input, box);
            r = Repaired(input, 64);
            Assert.Equal(2, r.RepeatedTrianglesDropped);
            Assert.Equal(MeshRobustRepair.ResultPaths.PassThrough, r.ResultPath);
        }

        [Fact]
        public void AHollowBodyStoredTwice_KeepsItsHollowSpace()
        {
            DMesh3 cavity = Box(new Vector3d(0.1, 0.2, 0.1), 1, 2);
            cavity.ReverseOrientation();
            DMesh3 body = Joined(Box(Vector3d.Zero, 2, 2), cavity);
            Assert.Equal(96, Repaired(Joined(body, Soup(body, t => false, false)), 56).RepeatedTrianglesDropped);
        }

        // copies that face both ways where the surface does not need exactly one of them
        [Fact]
        public void ASheetWithoutThickness_AndTheFaceBetweenTwoSolids_AreNoCopies()
        {
            DMesh3 a = Box(Vector3d.Zero, 2, 2), b = Box(Vector3d.Zero, 2, 2);
            foreach (int v in b.VertexIndices()) {
                Vector3d p = b.GetVertex(v);
                b.SetVertex(v, new Vector3d(4 - p.x, p.y, p.z));      // (the mirror: the triangles of the common face are the same)
            }
            b.ReverseOrientation();
            DMesh3 touching = Soup(Joined(a, b), t => false, false);
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(touching));
            Repaired(touching, 128);
            DMesh3 sheet = new TrivialRectGenerator() { Width = 3, Height = 2 }.Generate().MakeDMesh();
            DMesh3 both = Soup(sheet, t => true, true);
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(both));
            Assert.Equal(4, both.TriangleCount);
            // (a closed body and its mirror in one place: nothing says which one is meant)
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(Soup(a, t => true, true)));
            Assert.Equal(48, MeshRobustRepairRepeats.Drop(Soup(a, t => true, false)));
        }

        [Fact]
        public void MinusZeroIsZero_AndAMeshWithoutCopiesIsNotTouched()
        {
            var m = new DMesh3();
            foreach (double z in new[] { 0.0, -0.0 })
                m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, z)), m.AppendVertex(new Vector3d(1, 0, z)), m.AppendVertex(new Vector3d(0, 1, z)));
            Assert.Equal(1, MeshRobustRepairRepeats.Drop(m));
            for (int i = 0; i < 2; ++i)      // (without area: not looked at)
                m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(Vector3d.Zero), m.AppendVertex(new Vector3d(0, 1, 0)));
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(m));
            DMesh3 box = Box(Vector3d.Zero, 2, 2);
            int stamp = box.ShapeTimestamp;
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(box));
            Assert.Equal(stamp, box.ShapeTimestamp);
        }

        // two boxes that share a face, as loose triangles: four meet at each edge of the face. Before: 111.9 and 122.7 of 128, with Apply() true
        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        [InlineData(4)]
        public void TouchingBoxesAsLooseTriangles_KeepTheirVolume(int seed)
        {
            DMesh3 soup = Soup(Joined(Box(Vector3d.Zero, 2, 2), Box(new Vector3d(4, 0, 0), 2, 2)), t => false, false, seed);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, Repaired(soup, 128).ResultPath);
        }

        // boxes that touch along an edge, and copies a rounding apart
        [Theory]
        [InlineData(0)]
        [InlineData(3)]
        public void TheWeldedCopy_KeepsEveryTriangle(int seed)
        {
            DMesh3 a = Box(Vector3d.Zero, 2, 2), b = Box(new Vector3d(4, 4, 0), 2, 2);
            DMesh3 r = MeshRobustRepair.OrientedReference(Soup(Joined(a, b), t => false, false, seed), true);
            Assert.Equal(96, r.TriangleCount);
            Assert.Equal(128, Invariance.Volume(r), 9);
            var tree = new DMeshAABBTree3(r, true);
            Assert.Equal(1, tree.WindingNumber(new Vector3d(0.3, 0.2, 0.1)), 9);
            Assert.Equal(1, tree.WindingNumber(new Vector3d(4.3, 4.2, 0.1)), 9);
            Assert.Equal(0, tree.WindingNumber(new Vector3d(4.3, 0.2, 0.1)), 9);

            DMesh3 soup = Soup(a, t => false, false, seed), apart = new DMesh3(a);
            MeshTransforms.Scale(apart, 1 + 1e-12);
            Add(soup, apart, 5, false);
            r = MeshRobustRepair.OrientedReference(soup, true);
            Assert.Equal(48, r.TriangleCount);
            Assert.True(r.IsClosed());
        }

        // solids that touch, their triangles in 40 orders: the winding number is 1 in both and 0 beside them, also with a triangle the wrong way round elsewhere
        [Theory]
        [InlineData(false, -1)]
        [InlineData(true, -1)]
        [InlineData(false, 0)]
        [InlineData(true, 0)]
        public void TheWeldedCopyOfTouchingSolids_IsTheSolid_InEveryOrder(bool alongAnEdge, int reversed)
        {
            DMesh3 both = Joined(Box(Vector3d.Zero, 2, 2), Box(new Vector3d(4, alongAnEdge ? 4 : 0, 0), 2, 2));
            if (reversed >= 0) {
                // (the one farthest from the other box)
                int far = both.TriangleIndices().OrderBy(t => both.GetTriCentroid(t).x).First();
                both.ReverseTriOrientation(far);
            }
            for (int seed = 1; seed <= 40; ++seed) {
                DMesh3 r = MeshRobustRepair.OrientedReference(Soup(both, t => false, false, seed), true);
                Assert.Equal(96, r.TriangleCount);
                Assert.Equal(128, Invariance.Volume(r), 9);
                var tree = new DMeshAABBTree3(r, true);
                Assert.Equal(1, tree.WindingNumber(new Vector3d(0.3, 0.2, 0.1)), 9);
                Assert.Equal(1, tree.WindingNumber(new Vector3d(4.3, alongAnEdge ? 4.2 : 0.2, 0.1)), 9);
                Assert.Equal(0, tree.WindingNumber(new Vector3d(4.3, 5 - (alongAnEdge ? 4.8 : 0), 0.1)), 9);
            }
        }

        // three triangles at an edge: two of them share it only if they agree, so no triangle is turned
        [Fact]
        public void ThreeTrianglesAtAnEdge_NoneIsTurned()
        {
            DMesh3 both = Joined(Box(Vector3d.Zero, 2, 2), Box(new Vector3d(4, 0, 0), 2, 2));
            // (a wall triangle of the first box at the common face)
            both.RemoveTriangle(both.TriangleIndices().First(t => {
                Vector3d n = both.GetTriNormal(t), c = both.GetTriCentroid(t);
                return Math.Abs(n.y) > 0.9 && c.x > 0 && c.x < 2 && Enumerable.Range(0, 3).Count(j => both.GetTriVertex(t, j).x == 2) == 2;
            }));
            double volume = Invariance.Volume(both);
            for (int seed = 1; seed <= 40; ++seed) {
                DMesh3 r = MeshRobustRepair.OrientedReference(Soup(both, t => false, false, seed), true);
                Assert.Equal(95, r.TriangleCount);
                Assert.Equal(volume, Invariance.Volume(r), 9);
            }
        }

        // a sixth of the triangles the wrong way round, in 40 draws: the border of the surface tells which
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TouchingSolidsWithTrianglesTheWrongWayRound_AreOriented(bool alongAnEdge)
        {
            DMesh3 good = Joined(Box(Vector3d.Zero, 2, 3), Box(new Vector3d(4, alongAnEdge ? 4 : 0, 0), 2, 3));
            for (int seed = 1; seed <= 40; ++seed) {
                var both = new DMesh3(good);
                var rnd = new Random(seed);
                foreach (int t in both.TriangleIndices().ToArray())
                    if (rnd.Next(6) == 0) both.ReverseTriOrientation(t);
                DMesh3 r = MeshRobustRepair.OrientedReference(Soup(both, t => false, false, seed), true);
                Assert.Equal(216, r.TriangleCount);
                Assert.Equal(128, Invariance.Volume(r), 9);
            }
        }

        // an open box, stored inside out, that shares a face with a closed one: turning it costs no border and saves none, but as it is it has the winding number -1 inside.
        // (with a face of many triangles, stored twice, it is not found)
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AnOpenBoxInsideOut_BesideAClosedOne_IsTurned(bool reversed)
        {
            foreach (int hole in new[] { -1, 0, 1 })
                for (int seed = 0; seed < 6; ++seed) {
                    DMesh3 open = Box(new Vector3d(4, 0, 0), 2, 1), input = Box(Vector3d.Zero, 2, 1);
                    if (reversed) open.ReverseOrientation();
                    int[] far = open.TriangleIndices().Where(t => open.GetTriCentroid(t).x > 5.99).ToArray();
                    if (hole >= 0) open.RemoveTriangle(far[hole]);
                    DMesh3 r = MeshRobustRepair.OrientedReference(Soup(Joined(new DMesh3(open, true), input), t => false, false, seed), true);
                    var tree = new DMeshAABBTree3(r, true);
                    Assert.InRange(tree.WindingNumber(new Vector3d(0.1, 0.2, 0.3)), 0.9, 1.1);
                    Assert.InRange(tree.WindingNumber(new Vector3d(4.1, 0.2, 0.3)), 0.8, 1.1);
                }
        }

        // a closed one is oriented by its volume: here it stays as it is, only an open one is turned
        [Fact]
        public void AClosedBoxInsideOut_IsNotTurned_AnOpenOneIs()
        {
            foreach (bool hole in new[] { false, true }) {
                DMesh3 other = Box(new Vector3d(3, 0.5, 0.25), 2, 3);
                other.ReverseOrientation();
                if (hole) other.RemoveTriangle(other.TriangleIndices().First(t => other.GetTriCentroid(t).x > 4.99));
                DMesh3 m = new DMesh3(Joined(Box(Vector3d.Zero, 2, 3), other), true);
                Assert.Equal(hole ? other.TriangleCount : 0, MeshRobustRepairPatches.TurnOpenInsideOut(m, () => false));
            }
        }

        // the distance at which the winding number is read follows the size of the input
        [Theory]
        [InlineData(-24)]
        [InlineData(-3)]
        [InlineData(20)]
        public void AnOpenBoxInsideOut_IsTurnedTheSameAtEveryScale(int power)
        {
            DMesh3 open = Box(new Vector3d(4, 0, 0), 2, 1), box = Box(Vector3d.Zero, 2, 1);
            open.ReverseOrientation();
            DMesh3 input = Soup(Joined(open, box), t => false, false, 1), scaled = new DMesh3(input);
            double f = Math.Pow(2, power);
            MeshTransforms.Scale(scaled, f);
            DMesh3 a = MeshRobustRepair.OrientedReference(input, true), b = MeshRobustRepair.OrientedReference(scaled, true);
            Assert.InRange(new DMeshAABBTree3(a, true).WindingNumber(new Vector3d(4.1, 0.2, 0.3)), 0.8, 1.1);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int t in a.TriangleIndices())
                Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
            foreach (int v in a.VertexIndices())
                Assert.Equal(f * a.GetVertex(v), b.GetVertex(v));
        }

        // the caller's mesh keeps its copies, also as Mesh after a call that found no result: a repair stage that throws, and a cancel
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AFailedCall_LeavesTheInputAsGiven(bool cancel)
        {
            DMesh3 input = Soup(Box(Vector3d.Zero, 2, 3), t => t < 10, false), given = new DMesh3(input);
            var r = new MeshRobustRepair(input) { FullReading = true };
            if (cancel) {
                r.CancelF = () => true;
                Assert.False(r.Apply());
            } else {
                r.RepairF = m => throw new InvalidOperationException("no repair");
                Assert.Throws<InvalidOperationException>(() => r.Apply());
                Assert.Same(input, r.Mesh);
            }
            Assert.Equal(10, r.RepeatedTrianglesDropped);
            Assert.Equal("", Invariance.Difference(given, input));
        }

        // three triangles missing and a copy: nothing meets at an edge of three once the copy is gone, and the box is open, so no volume says that it is inside out
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void AnOpenBoxInsideOut_ThatCrossesAnother_IsKept(int seed)
        {
            DMesh3 open = Box(new Vector3d(2.5, 0.3, 0.2), 1.5, 5);
            open.ReverseOrientation();
            foreach (int t in new[] { 7, 80, 200 })
                open.RemoveTriangle(t);
            DMesh3 input = Soup(Joined(Box(Vector3d.Zero, 2, 3), new DMesh3(open, true)), t => t < 4, false, seed);
            var r = new MeshRobustRepair(input) { FullReading = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.InRange(Invariance.Volume(r.Mesh), 0.98 * (64 + 27 - 9), 1.02 * (64 + 27 - 9));
        }

        // a closed surface of which one half is inside out (two boxes, a tube from the top of one to the top of the other) cannot be turned. Where a cube shares a face with it, the stages refuse it
        [Fact]
        public void AHalfThatIsInsideOutAndLost_IsRefused()
        {
            DMesh3 m = TwoBoxesWithATube();
            Assert.True(m.IsClosed());
            m = Soup(Joined(m, Box(new Vector3d(4.5, 0.5, 0.5), 0.5, 1)), t => false, false);
            var r = new MeshRobustRepair(new DMesh3(m)) { NoClosedRimsForTests = true };
            Assert.False(r.Apply());
            Assert.Contains(MeshRobustRepair.InsideOutPartLost, r.ResultReason);
            Assert.True(r.Mesh.TriangleCount > 0);
            // the last attempt takes what the winding number of the file says: the boxes (16 each), the cube, the tube between the boxes (0.2), and its way through the upper box empty (1)
            r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.UsedClosedRims);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(32.2, Invariance.Volume(r.Mesh), 1e-3);
        }

        [Fact]
        public void WhatIsInsideOutAndNotInTheResult_IsSeen()
        {
            DMesh3 box = Box(Vector3d.Zero, 2, 2), other = Box(new Vector3d(5, 0, 0), 1, 2), inward = new DMesh3(other);
            inward.ReverseOrientation();
            DMesh3 reading = Joined(box, inward);
            Assert.True(MeshRobustRepairPatches.LacksInsideOut(reading, box, 0.01));
            Assert.False(MeshRobustRepairPatches.LacksInsideOut(reading, box, 0.15));       // (8 of 72)
            Assert.False(MeshRobustRepairPatches.LacksInsideOut(reading, Joined(box, other), 0.01));
            Assert.False(MeshRobustRepairPatches.LacksInsideOut(Joined(box, other), box, 0.01));        // (lost, but not inside out: the other checks)
        }

        [Fact]
        public void ManyTouchingBoxes_TheSame_InParallelAndSerial()
        {
            var parts = new List<DMesh3>();
            var rnd = new Random(4);
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    for (int k = 0; k < 6; ++k)
                        if ((i + j + k) % 2 == 0) {
                            DMesh3 b = Box(new Vector3d(i, j, k), 0.5, 1);
                            if (rnd.Next(3) == 0) b.ReverseOrientation();
                            b.RemoveTriangle(rnd.Next(12));
                            parts.Add(new DMesh3(b, true));
                        }
            DMesh3 m = Joined(parts.ToArray());
            var ids = new Dictionary<Vector3d, int>();
            int[] rep = m.VertexIndices().Select(v => ids.TryGetValue(m.GetVertex(v), out int first) ? first : ids[m.GetVertex(v)] = v).ToArray();
            var runs = new List<List<Index3i>>();
            foreach (bool parallel in new[] { false, true, true }) {
                List<Index3i> tris = m.TriangleIndices().Select(t => m.GetTriangle(t)).Select(t => new Index3i(rep[t.a], rep[t.b], rep[t.c])).ToList();
                var edges = new Dictionary<Index2i, int>();
                foreach (Index3i t in tris)
                    for (int e = 0; e < 3; ++e)
                        edges[MeshRobustRepairPatches.Edge(t, e)] = edges.TryGetValue(MeshRobustRepairPatches.Edge(t, e), out int n) ? n + 1 : 1;
                MeshRobustRepairPatches.Orient(m, tris, edges, null, parallel);
                runs.Add(tris);
            }
            Assert.Equal(runs[0], runs[1]);
            Assert.Equal(runs[0], runs[2]);
            Assert.NotEqual(runs[0], m.TriangleIndices().Select(t => m.GetTriangle(t)).Select(t => new Index3i(rep[t.a], rep[t.b], rep[t.c])).ToList());
        }

        // boxes of 4 x 4 x 1 above each other, the upper one inside out, and a tube from the open top of the lower one to that of the upper one: one closed surface that agrees with itself
        internal static DMesh3 TwoBoxesWithATube()
        {
            var m = new DMesh3();
            var ids = new Dictionary<Vector3d, int>();
            Func<double, double, double, int> at = (x, y, z) => ids.TryGetValue(new Vector3d(x, y, z), out int v) ? v : ids[new Vector3d(x, y, z)] = m.AppendVertex(new Vector3d(x, y, z));
            Action<int, int, int, int, bool> quad = (a, b, c, d, inward) => {
                m.AppendTriangle(a, inward ? c : b, inward ? b : c);
                m.AppendTriangle(a, inward ? d : c, inward ? c : d);
            };
            foreach (double z in new[] { 0.0, 1.2 }) {
                bool inward = z > 0;
                for (int i = 0; i < 4; ++i) {
                    for (int j = 0; j < 4; ++j) {
                        quad(at(i, j, z), at(i, j + 1, z), at(i + 1, j + 1, z), at(i + 1, j, z), inward);
                        if (i != 1 || j != 1)
                            quad(at(i, j, z + 1), at(i + 1, j, z + 1), at(i + 1, j + 1, z + 1), at(i, j + 1, z + 1), inward);
                    }
                    quad(at(i, 0, z), at(i + 1, 0, z), at(i + 1, 0, z + 1), at(i, 0, z + 1), inward);
                    quad(at(i + 1, 4, z), at(i, 4, z), at(i, 4, z + 1), at(i + 1, 4, z + 1), inward);
                    quad(at(0, i + 1, z), at(0, i, z), at(0, i, z + 1), at(0, i + 1, z + 1), inward);
                    quad(at(4, i, z), at(4, i + 1, z), at(4, i + 1, z + 1), at(4, i, z + 1), inward);
                }
            }
            var corners = new[] { (1, 1), (2, 1), (2, 2), (1, 2) };
            for (int k = 0; k < 4; ++k) {
                (int x, int y) p = corners[k], q = corners[(k + 1) % 4];
                quad(at(p.x, p.y, 1), at(q.x, q.y, 1), at(q.x, q.y, 2.2), at(p.x, p.y, 2.2), false);
            }
            return m;
        }

        // the wall of a hollow space has the solid behind it: it is not inside out, also where it touches the outside along an edge
        [Fact]
        public void AHollowSpaceThatMeetsTheFace_IsNotTurned()
        {
            DMesh3 wall = Box(new Vector3d(1, 1, 0), 1, 3);
            wall.ReverseOrientation();
            DMesh3 r = MeshRobustRepair.OrientedReference(Soup(Joined(Box(Vector3d.Zero, 2, 3), wall), t => false, false, 3), true);
            var tree = new DMeshAABBTree3(r, true);
            Assert.InRange(tree.WindingNumber(new Vector3d(1.1, 0.9, 0.2)), -0.1, 0.1);
            Assert.InRange(tree.WindingNumber(new Vector3d(-1.1, -0.9, 0.2)), 0.9, 1.1);
        }

        // two rectangles of width 1 that disagree along their common edge: the smaller one turns, unless it is large for that edge
        [Theory]
        [InlineData(0.5, 9, 0)]
        [InlineData(9, 0.5, 1)]
        [InlineData(0.9, 0.8, 1)]
        [InlineData(5, 9, -1)]
        public void AShortSeam_TurnsOnlyASmallPiece(double lengthA, double lengthB, int turns)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(0, 1, 0));
            int a0 = m.AppendVertex(new Vector3d(-lengthA, 0, 0)), a1 = m.AppendVertex(new Vector3d(-lengthA, 1, 0));
            int b0 = m.AppendVertex(new Vector3d(lengthB, 0, 0)), b1 = m.AppendVertex(new Vector3d(lengthB, 1, 0));
            var given = new List<Index3i> { new Index3i(a0, a, b), new Index3i(a0, b, a1), new Index3i(b0, a, b), new Index3i(b0, b, b1) };
            var edges = new Dictionary<Index2i, int>();
            foreach (Index3i t in given)
                for (int j = 0; j < 3; ++j) {
                    edges.TryGetValue(MeshRobustRepairPatches.Edge(t, j), out int n);
                    edges[MeshRobustRepairPatches.Edge(t, j)] = n + 1;
                }
            var tris = new List<Index3i>(given);
            MeshRobustRepairPatches.Orient(m, tris, edges);
            for (int i = 0; i < 4; ++i)
                Assert.Equal(i / 2 == turns ? new Index3i(given[i].a, given[i].c, given[i].b) : given[i], tris[i]);
        }

        // every frame: the same path, count and volume; the 2^k scales bit for bit; and a second Apply() of one instance
        [Fact]
        public void InEveryFrame_AndReused_TheSameResult()
        {
            DMesh3 input = Soup(Joined(Box(Vector3d.Zero, 2, 2), Box(new Vector3d(4, 0, 0), 2, 2)), t => t == 5 || t == 60, false, 3);
            foreach (int t in new[] { 11, 12, 40, 77 }) input.ReverseTriOrientation(t);
            DMesh3 first = null;
            var reused = new MeshRobustRepair(new DMesh3());
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(input, sim);
                reused.Mesh = new DMesh3(m);
                Assert.True(reused.Apply(), sim.Name + " " + reused.ResultReason);
                Assert.Equal(2, reused.RepeatedTrianglesDropped);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(reused.Mesh));
                DMesh3 back = Invariance.MappedBack(reused.Mesh, sim);
                Assert.InRange(Invariance.Volume(back), 128 * (1 - 1e-6), 128 * (1 + 1e-6));
                if (sim.IsExact) {
                    first ??= back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
            reused.Mesh = Box(Vector3d.Zero, 2, 2);
            Assert.True(reused.Apply());
            Assert.Equal(0, reused.RepeatedTrianglesDropped);
        }
    }
}
