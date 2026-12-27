using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Triangles that a file stores more than once, some of the copies facing the other way (#4098): if they are its only fault, the repair gives the surface back as it is.
    /// Before, one such copy kept all copies in the file, and the welded copies took the edges of the real neighbours: folds, chords, a hollow space that is not there, reported as clean.
    /// The same direction only: MeshRobustRepairRepeatsFirstReadingTests
    /// </summary>
    public class MeshRobustRepairTurnedCopiesTests
    {
        static DMesh3 Torus(int slices, int stacks)
        {
            var m = new DMesh3();
            for (int i = 0; i < slices; ++i)
                for (int j = 0; j < stacks; ++j) {
                    double u = 2 * Math.PI * i / slices, v = 2 * Math.PI * j / stacks, r = 10 + 3 * Math.Cos(v);
                    m.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), 3 * Math.Sin(v)));
                }
            int id(int i, int j) { return (i % slices) * stacks + j % stacks; }
            for (int i = 0; i < slices; ++i)
                for (int j = 0; j < stacks; ++j) {
                    m.AppendTriangle(id(i, j), id(i + 1, j), id(i + 1, j + 1));
                    m.AppendTriangle(id(i, j), id(i + 1, j + 1), id(i, j + 1));
                }
            return m;
        }

        static DMesh3 Box(double low, double high, int cells = 3)
        {
            return new GridBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-1, -1, low), new Vector3d(1, 1, high))), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        // two boxes, one on the other, with the same triangles in the common face z = 1
        static DMesh3 TwoBoxes()
        {
            DMesh3 lower = Box(-1, 1), upper = Turned(lower);
            foreach (int v in upper.VertexIndices()) {
                Vector3d p = upper.GetVertex(v);
                upper.SetVertex(v, new Vector3d(p.x, p.y, 2 - p.z));
            }
            return Joined(lower, upper);
        }

        static DMesh3 Turned(DMesh3 m)
        {
            var t = new DMesh3(m);
            t.ReverseOrientation();
            return t;
        }

        static void Copy(DMesh3 to, DMesh3 from, int t, bool turned, int start = 0)
        {
            int a = to.AppendVertex(from.GetTriVertex(t, start)), b = to.AppendVertex(from.GetTriVertex(t, (start + 1) % 3)), c = to.AppendVertex(from.GetTriVertex(t, (start + 2) % 3));
            to.AppendTriangle(a, turned ? c : b, turned ? b : c);
        }

        // count triangles: a connected patch of them, or any
        static List<int> Some(DMesh3 m, int count, bool patch, Random rnd)
        {
            int[] ids = m.TriangleIndices().OrderBy(_ => rnd.Next()).ToArray();
            if (patch == false)
                return ids.Take(count).ToList();
            var found = new List<int>() { ids[0] };
            for (int k = 0; k < found.Count && found.Count < count; ++k) {
                Index3i n = m.GetTriNeighbourTris(found[k]);
                foreach (int t in new[] { n.a, n.b, n.c })
                    if (t >= 0 && found.Contains(t) == false)
                        found.Add(t);
            }
            return found.Take(count).ToList();
        }

        // the triangles in any order with vertices of their own, each of them starting anywhere
        static DMesh3 Shuffled(DMesh3 m, Random rnd)
        {
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices().OrderBy(_ => rnd.Next()))
                Copy(s, m, t, false, rnd.Next(3));
            return s;
        }

        static List<string> Surface(DMesh3 m)
        {
            return m.TriangleIndices().Select(t => {
                string[] p = Enumerable.Range(0, 3).Select(k => m.GetTriVertex(t, k).ToString("R")).ToArray();
                int s = Array.IndexOf(p, p.OrderBy(x => x, StringComparer.Ordinal).First());
                return p[s] + " | " + p[(s + 1) % 3] + " | " + p[(s + 2) % 3];
            }).OrderBy(s => s, StringComparer.Ordinal).ToList();
        }

        /// <summary> scattered and connected copies, both directions or only the wrong one, up to four of one triangle, in the file's order or as a soup </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ASurfaceWithCopiesOfBothDirections_ComesBackBitForBit(string frame)
        {
            var rnd = new Random(7);
            for (int k = 0; k < 12; ++k) {
                DMesh3 good = Invariance.Transformed(k % 3 == 0 ? Box(-1, 1, 4) : Torus(16, 10), Similarity.ByName(frame)), input = new DMesh3(good);
                int copies = 0;
                foreach (int t in Some(good, k < 2 ? 1 : k < 6 ? 12 : 60, k % 2 == 1, rnd))
                    for (int n = rnd.Next(5) == 0 ? 3 : 1; n > 0; --n, ++copies)
                        Copy(input, good, t, k % 4 == 0 || rnd.Next(2) == 0, rnd.Next(3));
                if (k % 4 >= 2)
                    input = Shuffled(input, rnd);

                var dropped = new DMesh3(input);
                Assert.Equal(copies, MeshRobustRepairRepeats.DropMistakes(dropped));
                Assert.Equal(Surface(good), Surface(dropped));
                Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(dropped));

                MeshRobustRepair robust = new MeshRobustRepair(input);
                MeshAutoRepair auto = new MeshAutoRepair(input);
                // (twice on one instance)
                for (int run = 0; run < 2; ++run) {
                    robust.Mesh = new DMesh3(input);
                    Assert.True(robust.Apply(), robust.ResultReason);
                    Assert.Equal(copies, robust.RepeatedTrianglesDropped);
                    Assert.Equal(MeshRobustRepair.Losses.None, robust.ResultLosses);
                    Assert.Equal(Surface(good), Surface(robust.Mesh));
                    auto.Mesh = new DMesh3(input);
                    Assert.True(auto.Apply());
                    Assert.Equal(Surface(good), Surface(auto.Mesh));
                }
            }
        }

        /// <summary> the copies keep the direction of the file around them, also where the file is inside out: the reading of such a file is another step's matter </summary>
        [Fact]
        public void AFileInsideOut_KeepsItsDirection()
        {
            DMesh3 inside = Turned(Torus(16, 10)), m = new DMesh3(inside);
            var rnd = new Random(3);
            foreach (int t in Some(inside, 40, true, rnd))
                Copy(m, inside, t, rnd.Next(2) == 0);
            DMesh3 soup = Shuffled(m, rnd);
            Assert.Equal(40, MeshRobustRepairRepeats.DropMistakes(soup));
            Assert.Equal(Surface(inside), Surface(soup));
        }

        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Sheet(double x, double z)
        {
            // (a square of two triangles with two sides, from the edge line x of a box outward)
            var m = new DMesh3();
            Vector3d a = new Vector3d(x, -1, z), b = new Vector3d(x + 1, -1, z), c = new Vector3d(x + 1, 1, z), d = new Vector3d(x, 1, z);
            foreach (Vector3d[] t in new[] { new[] { a, b, c }, new[] { a, c, d }, new[] { a, c, b }, new[] { a, d, c } })
                m.AppendTriangle(m.AppendVertex(t[0]), m.AppendVertex(t[1]), m.AppendVertex(t[2]));
            return m;
        }

        /// <summary> two sides that the file has on purpose stay: nothing is dropped, and the repair gives the same as before </summary>
        [Theory]
        [InlineData("both sides of a body")]
        [InlineData("both sides of a body, most of them")]
        [InlineData("a common face")]
        [InlineData("a filled hollow")]
                [InlineData("a loose sheet")]
        [InlineData("a sheet on an edge")]
        public void TwoSidesOnPurpose_Stay(string what)
        {
            DMesh3 box = Box(-1, 1), m = null;
            if (what == "both sides of a body")
                m = Joined(box, Turned(box));
            else if (what == "both sides of a body, most of them") {
                m = Joined(box, Turned(box));
                for (int t = 0; t < 40; ++t)
                    m.RemoveTriangle(box.MaxTriangleID + t);
            } else if (what == "a common face")
                m = TwoBoxes();
            else if (what == "a filled hollow") {
                DMesh3 core = Box(-1, 1);
                MeshTransforms.Scale(core, 0.5);
                m = Joined(box, Turned(core), core);
            } else
                m = Joined(box, Sheet(what == "a loose sheet" ? 1.5 : 1, 1));

            var given = new DMesh3(m);
            Assert.True(MeshRobustRepairRepeats.HasRepeats(m));
            Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(m));
            Assert.Equal("", Invariance.Difference(given, m));
            MeshRobustRepair r = new MeshRobustRepair(new DMesh3(given)), old = new MeshRobustRepair(new DMesh3(given)) { KeepRepeatsForTests = true };
            Assert.Equal(old.Apply(), r.Apply());
            Assert.Equal(old.ResultReason + old.ResultPath + old.ResultLosses + old.RepeatedTrianglesDropped, r.ResultReason + r.ResultPath + r.ResultLosses + r.RepeatedTrianglesDropped);
            Assert.Equal("", Invariance.Difference(old.Mesh, r.Mesh));

            // (a copy too many beside them goes, and only that one)
            if (what.StartsWith("both sides") == false) {
                Copy(m, given, 0, true);
                Copy(m, given, 1, false);
                // (beside a whole surface with both sides the one that faces the other way stays, too)
                bool whole = what == "a filled hollow";
                Assert.Equal(whole ? 0 : 2, MeshRobustRepairRepeats.DropMistakes(m));
                if (whole == false)
                    Assert.Equal(Surface(given), Surface(m));
            }
        }

        /// <summary> a hollow box of which one wall is stored with both sides all over and the other one has some copies: without those the file would be half cleaned, and read worse than as given </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AWholeWallWithBothSides_KeepsTheCopiesOnTheOtherOne(bool outer)
        {
            DMesh3 box = Box(-1, 1), wall = Turned(Box(-1, 1));
            MeshTransforms.Scale(wall, 0.5);
            DMesh3 whole = outer ? box : wall, some = outer ? wall : box, m = Joined(box, wall, Turned(whole));
            var clean = new DMesh3(m);
            for (int t = 0; t < some.TriangleCount; t += 3)
                Copy(m, some, t, true);
            DMesh3 given = new DMesh3(m);
            Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(m));
            Assert.Equal("", Invariance.Difference(given, m));
            // (the reading that takes every surface with both sides as one, for the exact step, still drops them, and leaves the whole wall)
            Assert.Equal(some.TriangleCount / 3, MeshRobustRepairRepeats.Drop(m));
            // copies of the same direction still go, as they do without any other
            var same = new DMesh3(clean);
            for (int t = 0; t < some.TriangleCount; t += 3)
                Copy(same, some, t, false);
            Assert.Equal(some.TriangleCount / 3 + (some.TriangleCount % 3 > 0 ? 1 : 0), MeshRobustRepairRepeats.DropMistakes(same));
            Assert.Equal(Surface(clean), Surface(same));
        }

        /// <summary> with another fault the copies stay </summary>
        [Theory]
        [InlineData("missing")]
        [InlineData("turned")]
        public void WithAnotherFault_TheCopiesStay(string fault)
        {
            DMesh3 good = Torus(16, 10), m = new DMesh3(good);
            Copy(m, good, 0, true);
            Copy(m, good, 100, false);
            Assert.Equal(2, MeshRobustRepairRepeats.DropMistakes(new DMesh3(m)));
            if (fault == "missing")
                m.RemoveTriangle(50);
            else
                m.ReverseTriOrientation(50);
            Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(m));
        }
    }
}
