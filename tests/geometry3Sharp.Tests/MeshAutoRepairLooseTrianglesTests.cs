using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3930: MeshAutoRepair returned true with most of the model gone if its triangles are not joined and face different ways: the cracks were closed between triangles that do not agree </summary>
    public class MeshAutoRepairLooseTrianglesTests
    {
        static DMesh3 Body(string name)
        {
            DMesh3 m = name == "ball" ? new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 7 }.Generate().MakeDMesh()
                : new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 5 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        // every triangle for which loose says so with corners of its own, the others joined to each other; turned: the triangles that face the other way
        static DMesh3 Loose(DMesh3 m, Func<int, bool> turned, Func<int, bool> loose)
        {
            var r = new DMesh3(false, false, false, false);
            var joined = new Dictionary<int, int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                var c = new int[3];
                for (int k = 0; k < 3; ++k) {
                    if (loose(t))
                        c[k] = r.AppendVertex(m.GetVertex(v[k]));
                    else if (joined.TryGetValue(v[k], out c[k]) == false)
                        joined[v[k]] = c[k] = r.AppendVertex(m.GetVertex(v[k]));
                }
                Assert.True((turned(t) ? r.AppendTriangle(c[0], c[2], c[1]) : r.AppendTriangle(c[0], c[1], c[2])) >= 0);
            }
            return r;
        }

        static void IsBody(DMesh3 body, DMesh3 m, double scale, string what)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(body.TriangleCount, m.TriangleCount);
            double v = Invariance.Volume(body);
            Assert.True(Math.Abs(Invariance.Volume(m) / Math.Pow(scale, 3) - v) < 1e-6 * v, what);
        }

        [Theory]
        [InlineData("ball", 2)]
        [InlineData("ball", 3)]
        [InlineData("ball", 5)]
        [InlineData("box", 2)]
        [InlineData("box", 3)]
        [InlineData("box", 5)]
        public void ABodyOfLooseTrianglesThatFaceDifferentWaysStaysWhole(string name, int every)
        {
            DMesh3 body = Body(name), given = Loose(body, t => t % every == 0, t => true), first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m).Apply(), s.Name);
                IsBody(body, m, s.Scale, s.Name);
                first = first ?? m;
                if (s.IsExact)
                    Assert.True(first.IsSameMesh(Invariance.MappedBack(m, s), true, Epsilon: 0), s.Name);
            }
        }

        // everything loose, the upper half turned: only the sides around the half count for how far the halves meet, not those between its own triangles
        [Theory]
        [InlineData("ball")]
        [InlineData("box")]
        public void ATurnedHalfOfALooseBodyFollowsTheRest(string name)
        {
            DMesh3 body = Body(name), given = Loose(body, t => body.GetTriCentroid(t).z > 0.1, t => true);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m).Apply(), s.Name);
                IsBody(body, m, s.Scale, s.Name);
            }
        }

        // the same with a missing triangle at four of the 16 places where the halves meet: they agree although they do not meet all the way round
        [Fact]
        public void ATurnedHalfWithMissingTrianglesFollowsTheRest()
        {
            DMesh3 body = Body("box"), holed = new DMesh3(body);
            var missing = body.TriangleIndices().Where(t => body.GetTriCentroid(t) is Vector3d c && Math.Abs(c.x) > 0.999 && c.z > 0.1 && c.z < 0.2 && ((c.y + 1) % 1) < 0.5).ToList();
            Assert.Equal(4, missing.Count);
            foreach (int t in missing) holed.RemoveTriangle(t);
            DMesh3 given = Loose(holed, t => holed.GetTriCentroid(t).z > 0.1, t => true);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m).Apply(), s.Name);
                IsBody(body, m, s.Scale, s.Name);
            }
        }

        // what lies inside is told by the direction of the triangles, so they agree before it is removed: with a smaller body inside, only the outer one is left
        [Theory]
        [InlineData("ball", MeshAutoRepair.RemoveModes.Interior)]
        [InlineData("ball", MeshAutoRepair.RemoveModes.Occluded)]
        [InlineData("box", MeshAutoRepair.RemoveModes.Interior)]
        [InlineData("box", MeshAutoRepair.RemoveModes.Occluded)]
        public void LooseTrianglesAgreeBeforeTheInsideIsRemoved(string name, MeshAutoRepair.RemoveModes mode)
        {
            DMesh3 body = Body(name), given = Loose(body, t => t % 5 == 0, t => true), small = Body(name);
            MeshTransforms.Scale(small, 0.4);
            MeshEditor.Append(given, Loose(small, t => t % 5 == 0, t => true));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m) { RemoveMode = mode }.Apply(), s.Name);
                IsBody(body, m, s.Scale, s.Name);
            }
        }

        // the upper half loose and turned, the lower half joined
        [Theory]
        [InlineData("ball")]
        [InlineData("box")]
        public void AHalfOfLooseTrianglesFollowsTheRest(string name)
        {
            DMesh3 body = Body(name);
            Func<int, bool> upper = t => body.GetTriCentroid(t).z > 0.1;
            DMesh3 m = Loose(body, upper, upper);
            Assert.True(new MeshAutoRepair(m).Apply());
            IsBody(body, m, 1, name);
        }

        [Fact]
        public void TriangleIdsWithGaps()
        {
            DMesh3 body = Body("ball"), other = Body("box"), m = Loose(other, t => false, t => true);
            MeshTransforms.Translate(m, new Vector3d(5, 0, 0));
            MeshEditor.Append(m, Loose(body, t => t % 2 == 0, t => true));
            foreach (int t in Enumerable.Range(0, other.TriangleCount))
                m.RemoveTriangle(t);
            Assert.False(m.IsCompact);
            Assert.True(new MeshAutoRepair(m).Apply());
            IsBody(body, m, 1, "gaps");
        }

        // unit boxes in a grid that share whole faces, joined by position in a random order: where three and more triangles meet the open ones run in the same direction, but nothing
        // says which belong together, and no two that would be joined disagree. Turning them as the joined ones ask left a box out
        [Theory]
        [InlineData(58)]
        [InlineData(61)]
        [InlineData(293)]
        [InlineData(317)]
        public void BoxesThatShareFacesStayAsTheyAre(int seed)
        {
            var random = new Random(seed * 7919 + 13);
            int count = random.Next(2, 6), vertices = random.Next(2, 4);
            var cells = new List<Vector3i>();
            while (cells.Count < count) {
                var cell = new Vector3i(random.Next(3), random.Next(3), random.Next(3));
                if (cells.Contains(cell) == false) cells.Add(cell);
            }
            var boxes = new List<DMesh3>();
            foreach (Vector3i cell in cells) {
                DMesh3 box = new GridBox3Generator() { Box = new Box3d(new Vector3d(cell.x, cell.y, cell.z), 0.5 * Vector3d.One), EdgeVertices = vertices }.Generate().MakeDMesh();
                new MergeCoincidentEdges(box).Apply();
                boxes.Add(new DMesh3(new DMesh3(box, true), false, MeshComponents.None));
            }
            bool rotated = random.Next(2) == 0;
            var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, random.NextDouble() * 360);
            foreach (Vector3i cell in cells) random.Next(2);
            var order = new List<Index2i>();
            for (int b = 0; b < count; ++b)
                foreach (int t in boxes[b].TriangleIndices()) order.Add(new Index2i(b, t));
            var m = new DMesh3(false, false, false, false);
            var at = new Dictionary<Vector3d, int>();
            foreach (Index2i bt in order.OrderBy(_ => random.Next()).ToArray()) {
                Index3i t = boxes[bt.a].GetTriangle(bt.b);
                var c = new int[3];
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = boxes[bt.a].GetVertex(t[k]);
                    if (at.TryGetValue(p, out c[k]) == false)
                        at[p] = c[k] = m.AppendVertex(rotated ? turn * p : p);
                }
                if (m.AppendTriangle(c[0], c[1], c[2]) < 0)
                    m.AppendTriangle(m.AppendVertex(m.GetVertex(c[0])), m.AppendVertex(m.GetVertex(c[1])), m.AppendVertex(m.GetVertex(c[2])));
            }
            Assert.True(new MeshAutoRepair(m).Apply());
            Assert.True(m.IsClosed());
            Assert.Equal(count, Invariance.Volume(m), 6);
        }

        // two boxes on a common edge that is cut in pieces, each without the fan of triangles from a far corner to these pieces: most sides of a hole lie on the edge, but by their length they are
        // less than half of its rim, so the boxes are two bodies. Nothing is turned (the faces of the two boxes that lie in one plane cross after the fill, on every version)
        [Theory]
        [InlineData(4, false)]
        [InlineData(4, true)]
        [InlineData(8, false)]
        [InlineData(8, true)]
        public void MostOfTheRimIsMeasuredByLength(int pieces, bool otherFaces)
        {
            var m = new DMesh3(false, false, false, false);
            foreach (int side in new[] { 1, -1 }) {
                // (the box around (1,1,0) * (1 - side), its corner line towards the other one at x = y = 1)
                Vector3d center = (1 - side) * new Vector3d(1, 1, 0);
                Vector3d at(double x, double y, double z) { return center + new Vector3d(side * x, side * y, z); }
                void add(Vector3d a, Vector3d b, Vector3d c)
                {
                    if ((b - a).Cross(c - a).Dot((a + b + c) / 3 - center) < 0)
                        (b, c) = (c, b);
                    m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                }
                void quad(Vector3d a, Vector3d b, Vector3d c, Vector3d d) { add(a, b, c); add(a, c, d); }
                quad(at(-1, -1, -1), at(-1, 1, -1), at(-1, 1, 1), at(-1, -1, 1));
                quad(at(-1, -1, -1), at(1, -1, -1), at(1, -1, 1), at(-1, -1, 1));
                foreach (int z in new[] { -1, 1 })
                    quad(at(-1, -1, z), at(1, -1, z), at(1, 1, z), at(-1, 1, z));
                // the two faces at the edge
                foreach (bool x in new[] { true, false }) {
                    Vector3d far = x ? at(1, -1, -1) : at(-1, 1, -1), top = x ? at(1, -1, 1) : at(-1, 1, 1);
                    add(far, at(1, 1, 1), top);
                    for (int i = 0; i < pieces && x == otherFaces; ++i)
                        add(far, at(1, 1, -1 + 2.0 * i / pieces), at(1, 1, -1 + 2.0 * (i + 1) / pieces));
                }
            }
            foreach (Similarity s in Similarity.All()) {
                DMesh3 r = Invariance.Transformed(m, s);
                Assert.True(new MeshAutoRepair(r).Apply(), s.Name);
                Assert.True(r.IsClosed(), s.Name);
                Assert.InRange(Invariance.Volume(r) / Math.Pow(s.Scale, 3), 16 - 1e-5, 16 + 1e-5);
            }
        }

        // two to four boxes of a grid, some without a triangle or two, everything loose and every fifth triangle turned. A turned triangle meets the others all around it, they do not meet it all
        // around them: one of the two is enough,
        // whichever comes first. (83, 1487: with triangles that disagree in one patch a triangle more is turned)
        [Theory]
        [InlineData(26)]
        [InlineData(137)]
        [InlineData(202)]
        [InlineData(581)]
        [InlineData(638)]
        [InlineData(401)]
        [InlineData(516)]
        [InlineData(83)]
        [InlineData(1487)]
        public void BoxesWithTurnedTriangles_ComeOutRight(int seed)
        {
            var random = new Random(seed);
            int count = random.Next(2, 5), vertices = random.Next(2, 4);
            var cells = new List<Vector3i>();
            while (cells.Count < count) {
                var cell = new Vector3i(random.Next(3), random.Next(3), random.Next(2));
                if (cells.Contains(cell) == false) cells.Add(cell);
            }
            var m = new DMesh3(false, false, false, false);
            foreach (Vector3i cell in cells) {
                DMesh3 box = new GridBox3Generator { Box = new Box3d(new Vector3d(cell.x, cell.y, cell.z), 0.5 * Vector3d.One), EdgeVertices = vertices, NoSharedVertices = false }.Generate().MakeDMesh();
                var missing = new HashSet<int>();
                for (int i = random.Next(0, 3); i > 0; --i) missing.Add(random.Next(box.TriangleCount));
                foreach (int t in box.TriangleIndices().Where(t => missing.Contains(t) == false)) {
                    Index3i c = box.GetTriangle(t);
                    if (m.TriangleCount % 5 == 4) c = new Index3i(c.a, c.c, c.b);
                    m.AppendTriangle(m.AppendVertex(box.GetVertex(c.a)), m.AppendVertex(box.GetVertex(c.b)), m.AppendVertex(box.GetVertex(c.c)));
                }
            }
            foreach (Similarity s in Similarity.All()) {
                DMesh3 r = Invariance.Transformed(m, s);
                Assert.True(new MeshAutoRepair(r).Apply(), s.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
                Assert.InRange(Invariance.Volume(r) / Math.Pow(s.Scale, 3), count - 1e-5, count + 1e-5);
            }
        }

        // boxes that share faces, joined by position in a random order: some triangles that face different ways are joined to each other. Which of them are right is not told by a loose box far away
        // with turned triangles. Before, such a box had triangles of the others turned too (in a web model a small knob did that to a part 60 times larger, which then grew into the one beside it)
        [Theory]
        [InlineData(105)]
        [InlineData(423)]
        [InlineData(429)]
        public void ALooseBoxFarAway_ChangesNothingInTheOthers(int seed)
        {
            DMesh3 scene(bool turned)
            {
                var random = new Random(seed);
                int count = random.Next(1, 5), vertices = random.Next(2, 4);
                var cells = new List<Vector3i>();
                while (cells.Count < count) {
                    var cell = new Vector3i(random.Next(3), random.Next(3), random.Next(2));
                    if (cells.Contains(cell) == false) cells.Add(cell);
                }
                DMesh3 box(Vector3d center) { return new GridBox3Generator { Box = new Box3d(center, 0.5 * Vector3d.One), EdgeVertices = vertices, NoSharedVertices = false }.Generate().MakeDMesh(); }
                var triangles = new List<Vector3d[]>();
                foreach (Vector3i cell in cells) {
                    DMesh3 b = box(new Vector3d(cell.x, cell.y, cell.z));
                    triangles.AddRange(b.TriangleIndices().Select(t => new[] { b.GetTriVertex(t, 0), b.GetTriVertex(t, 1), b.GetTriVertex(t, 2) }));
                }
                var m = new DMesh3(false, false, false, false);
                // (taken away again below: the numbers of the triangles have gaps)
                for (int k = 0; k < 300; ++k)
                    m.AppendTriangle(m.AppendVertex(new Vector3d(k, 0, -5)), m.AppendVertex(new Vector3d(k, 1, -5)), m.AppendVertex(new Vector3d(k, 0, -6)));
                var at = new Dictionary<Vector3d, int>();
                foreach (Vector3d[] t in triangles.OrderBy(_ => random.Next()).ToArray()) {
                    var c = new int[3];
                    for (int k = 0; k < 3; ++k)
                        if (at.TryGetValue(t[k], out c[k]) == false)
                            at[t[k]] = c[k] = m.AppendVertex(t[k]);
                    if (m.AppendTriangle(c[0], c[1], c[2]) < 0)
                        m.AppendTriangle(m.AppendVertex(t[0]), m.AppendVertex(t[1]), m.AppendVertex(t[2]));
                }
                DMesh3 far = box(new Vector3d(9, 0, 0));
                foreach (int t in far.TriangleIndices()) {
                    int j = turned && t % 5 == 4 ? 2 : 1;
                    m.AppendTriangle(m.AppendVertex(far.GetTriVertex(t, 0)), m.AppendVertex(far.GetTriVertex(t, j)), m.AppendVertex(far.GetTriVertex(t, 3 - j)));
                }
                for (int t = 0; t < 300; ++t)
                    m.RemoveTriangle(t);
                return m;
            }
            foreach (Similarity s in Similarity.All()) {
                double[] volumes = { 0, 0 };
                foreach (bool turned in new[] { false, true }) {
                    DMesh3 r = Invariance.Transformed(scene(turned), s);
                    Assert.False(r.IsTriangle(0));
                    Assert.True(new MeshAutoRepair(r).Apply(), s.Name);
                    volumes[turned ? 1 : 0] = Invariance.Volume(r) / Math.Pow(s.Scale, 3);
                }
                Assert.InRange(volumes[1], volumes[0] - 1e-6, volumes[0] + 1e-6);
            }
        }

        // a whole body, and loose copies of two of its neighbouring triangles, one of them turned: the open sides of the copies are at the same place, but their triangles do not belong together
        [Theory]
        [InlineData("ball", false)]
        [InlineData("ball", true)]
        [InlineData("box", false)]
        [InlineData("box", true)]
        public void CopiesOfNeighboursTurnNothing(string name, bool first)
        {
            DMesh3 body = Body(name);
            for (int t = 0; t < body.TriangleCount; t += 17) {
                var m = new DMesh3(body);
                foreach (int k in new[] { t, body.GetTriNeighbourTris(t).b }) {
                    Index3i c = body.GetTriangle(k);
                    int a = m.AppendVertex(body.GetVertex(c.a)), b = m.AppendVertex(body.GetVertex(c.b)), d = m.AppendVertex(body.GetVertex(c.c));
                    m.AppendTriangle(first == (k == t) ? new Index3i(a, d, b) : new Index3i(a, b, d));
                }
                Assert.True(new MeshAutoRepair(m).Apply());
                IsBody(body, m, 1, name + " " + t);
            }
        }

        // loose copies of the triangles at the rim of a hole: a triangle and its copy have the only two open sides there, but they are no neighbours that have to agree
        [Theory]
        [InlineData("ball")]
        [InlineData("box")]
        public void CopiesAtTheRimOfAHoleTurnNothing(string name)
        {
            DMesh3 body = Body(name);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(body, s);
                int hole = m.TriangleIndices().First();
                Index3i sides = m.GetTriNeighbourTris(hole);
                m.RemoveTriangle(hole);
                for (int k = 0; k < 3; ++k) {
                    Index3i t = m.GetTriangle(sides[k]);
                    m.AppendTriangle(m.AppendVertex(m.GetVertex(t.a)), m.AppendVertex(m.GetVertex(t.b)), m.AppendVertex(m.GetVertex(t.c)));
                }
                Assert.True(new MeshAutoRepair(m).Apply(), s.Name);
                Assert.Equal(body.TriangleCount, m.TriangleCount);
                IsBody(body, m, s.Scale, s.Name);
            }
        }

        [Fact]
        public void TheSameObjectTwice()
        {
            DMesh3 body = Body("ball"), given = Loose(body, t => t % 2 == 0, t => true);
            DMesh3 a = new DMesh3(given), b = new DMesh3(given);
            var repair = new MeshAutoRepair(a);
            Assert.True(repair.Apply());
            repair.Mesh = b;
            Assert.True(repair.Apply());
            Assert.True(a.IsSameMesh(b, true, Epsilon: 0));
        }

        // Two boxes that touch along an edge or at a side, each without one triangle at the same piece of the common edge: only two open sides are left there, one of each box, and they run the
        // same way as both boxes are right. They don't belong together: one box was turned inside out
        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void TouchingBoxesWithAHoleAtTheSamePlaceStayAsTheyAre(bool side, bool loose)
        {
            int worked = 0;
            foreach (int vertices in new[] { 3, 5 })
                foreach (Similarity s in Similarity.All()) {
                    var given = new DMesh3();
                    foreach (Vector3d center in new[] { Vector3d.Zero, side ? new Vector3d(2, 0, 0) : new Vector3d(2, 2, 0) }) {
                        DMesh3 box = new GridBox3Generator() { Box = new Box3d(center, Vector3d.One), EdgeVertices = vertices, NoSharedVertices = false }.Generate().MakeDMesh();
                        // (the triangle on the upper side y = 1 of the first box and on the side below or above the edge x = y = 1 of the other)
                        int first = box.EdgeIndices().First(e => {
                            Vector3d a = box.GetVertex(box.GetEdgeV(e).a), b = box.GetVertex(box.GetEdgeV(e).b);
                            return a.x == 1 && a.y == 1 && b.x == 1 && b.y == 1 && Math.Min(a.z, b.z) == -1;
                        });
                        Index2i beside = box.GetEdgeT(first);
                        box.RemoveTriangle(Math.Abs(box.GetTriNormal(beside.a).y) > 0.5 ? beside.a : beside.b);
                        foreach (int t in box.TriangleIndices().ToArray())
                            if (loose) {
                                Index3i c = box.GetTriangle(t);
                                given.AppendTriangle(given.AppendVertex(box.GetVertex(c.a)), given.AppendVertex(box.GetVertex(c.b)), given.AppendVertex(box.GetVertex(c.c)));
                            }
                        if (loose == false) MeshEditor.Append(given, box);
                    }
                    DMesh3 m = Invariance.Transformed(given, s);
                    Assert.True(new MeshAutoRepair(m).Apply());
                    Assert.True(m.IsClosed(), s.Name);
                    // (master closes a few of them another way: those are not turned either)
                    double volume = Invariance.Volume(m) / Math.Pow(s.Scale, 3);
                    Assert.True(volume > 15.5, vertices + " " + s.Name + ": volume " + volume);
                    ++worked;
                }
            Assert.True(worked > 10);
        }
    }
}
