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
            var r = new MeshRobustRepair(new DMesh3(input));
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
            DMesh3 r = MeshRobustRepair.OrientedReference(Soup(Joined(a, b), t => false, false, seed));
            Assert.Equal(96, r.TriangleCount);
            Assert.Equal(128, Invariance.Volume(r), 9);
            var tree = new DMeshAABBTree3(r, true);
            Assert.Equal(1, tree.WindingNumber(new Vector3d(0.3, 0.2, 0.1)), 9);
            Assert.Equal(1, tree.WindingNumber(new Vector3d(4.3, 4.2, 0.1)), 9);
            Assert.Equal(0, tree.WindingNumber(new Vector3d(4.3, 0.2, 0.1)), 9);

            DMesh3 soup = Soup(a, t => false, false, seed), apart = new DMesh3(a);
            MeshTransforms.Scale(apart, 1 + 1e-12);
            Add(soup, apart, 5, false);
            r = MeshRobustRepair.OrientedReference(soup);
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
                DMesh3 r = MeshRobustRepair.OrientedReference(Soup(both, t => false, false, seed));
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
                DMesh3 r = MeshRobustRepair.OrientedReference(Soup(both, t => false, false, seed));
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
                DMesh3 r = MeshRobustRepair.OrientedReference(Soup(both, t => false, false, seed));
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
                    DMesh3 r = MeshRobustRepair.OrientedReference(Soup(Joined(new DMesh3(open, true), input), t => false, false, seed));
                    var tree = new DMeshAABBTree3(r, true);
                    Assert.InRange(tree.WindingNumber(new Vector3d(0.1, 0.2, 0.3)), 0.9, 1.1);
                    Assert.InRange(tree.WindingNumber(new Vector3d(4.1, 0.2, 0.3)), 0.8, 1.1);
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
            DMesh3 a = MeshRobustRepair.OrientedReference(input), b = MeshRobustRepair.OrientedReference(scaled);
            Assert.InRange(new DMeshAABBTree3(a, true).WindingNumber(new Vector3d(4.1, 0.2, 0.3)), 0.8, 1.1);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int t in a.TriangleIndices())
                Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
            foreach (int v in a.VertexIndices())
                Assert.Equal(f * a.GetVertex(v), b.GetVertex(v));
        }

        // the wall of a hollow space has the solid behind it: it is not inside out, also where it touches the outside along an edge
        [Fact]
        public void AHollowSpaceThatMeetsTheFace_IsNotTurned()
        {
            DMesh3 wall = Box(new Vector3d(1, 1, 0), 1, 3);
            wall.ReverseOrientation();
            DMesh3 r = MeshRobustRepair.OrientedReference(Soup(Joined(Box(Vector3d.Zero, 2, 3), wall), t => false, false, 3));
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
