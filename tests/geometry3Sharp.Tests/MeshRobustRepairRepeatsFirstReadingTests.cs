using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A triangle that a file stores twice, bit for bit and facing the same way, adds nothing: the repair gives the surface back as it is (#3654). Before, the
    /// welded copies took the edges of the real neighbours, a square of the surface fell out and came back with its other diagonal
    /// </summary>
    public class MeshRobustRepairRepeatsFirstReadingTests
    {
        // a block with a grid of steps of 0.01 on top; its height rises by slope per cell
        static DMesh3 Block(int n, double slope, Random rnd)
        {
            var m = new DMesh3();
            int[,] top = new int[n + 1, n + 1], bottom = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) {
                    top[i, j] = m.AppendVertex(new Vector3d(i, j, 10 + Math.Round(100 * (slope * j + 0.03 * rnd.Next(3))) / 100));
                    bottom[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
                }
            void quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    quad(top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1]);
                    quad(bottom[i, j], bottom[i, j + 1], bottom[i + 1, j + 1], bottom[i + 1, j]);
                }
            for (int i = 0; i < n; ++i) {
                quad(bottom[i, 0], bottom[i + 1, 0], top[i + 1, 0], top[i, 0]);
                quad(bottom[i, n], top[i, n], top[i + 1, n], bottom[i + 1, n]);
                quad(bottom[0, i], top[0, i], top[0, i + 1], bottom[0, i + 1]);
                quad(bottom[n, i], bottom[n, i + 1], top[n, i + 1], top[n, i]);
            }
            return m;
        }

        // some triangles again with vertices of their own, one of them twice; both triangles of a square of the top are always among them
        static DMesh3 WithCopies(DMesh3 m, int count, Random rnd)
        {
            var with = new DMesh3(m);
            int[] ids = m.TriangleIndices().ToArray();
            var copied = new List<int>() { 0, 1, 1 };
            for (int k = 0; k < count; ++k)
                copied.Add(ids[rnd.Next(ids.Length)]);
            foreach (int t in copied) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                int x = with.AppendVertex(a), y = with.AppendVertex(b), z = with.AppendVertex(c);
                int s = rnd.Next(3);    // (the copy can start at another corner)
                with.AppendTriangle(s == 0 ? x : s == 1 ? y : z, s == 0 ? y : s == 1 ? z : x, s == 0 ? z : s == 1 ? x : y);
            }
            return with;
        }

        // the triangles as sorted corners
        static List<string> Surface(DMesh3 m)
        {
            return m.TriangleIndices().Select(t => {
                Index3i v = m.GetTriangle(t);
                string[] p = { m.GetVertex(v.a).ToString("R"), m.GetVertex(v.b).ToString("R"), m.GetVertex(v.c).ToString("R") };
                int s = Array.IndexOf(p, p.OrderBy(x => x, StringComparer.Ordinal).First());
                return p[s] + " | " + p[(s + 1) % 3] + " | " + p[(s + 2) % 3];
            }).OrderBy(s => s, StringComparer.Ordinal).ToList();
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ASurfaceWithDoubledTriangles_ComesBackBitForBit(string frame)
        {
            foreach (double slope in new[] { 0.5, 0.0 })
                foreach (int seed in new[] { 4, 11 }) {
                    var rnd = new Random(seed);
                    DMesh3 good = Invariance.Transformed(Block(6, slope, rnd), Similarity.ByName(frame)), input = WithCopies(good, 8, rnd), given = new DMesh3(input);
                    var repair = new MeshRobustRepair(input);
                    // (twice on one instance)
                    for (int k = 0; k < 2; ++k) {
                        repair.Mesh = new DMesh3(given);
                        Assert.True(repair.Apply(), repair.ResultReason);
                        Assert.False(repair.UsedFullReading);
                        Assert.True(repair.RepeatedTrianglesDropped >= 3);
                        Assert.Equal(Surface(good), Surface(repair.Mesh));
                    }
                }
        }

        /// <summary> the same in MeshAutoRepair, and where a Boolean closes its input with it </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ASurfaceWithDoubledTriangles_ComesBackBitForBit_FromMeshAutoRepair(string frame)
        {
            foreach (double slope in new[] { 0.5, 0.0 })
                foreach (int seed in new[] { 4, 11 }) {
                    var rnd = new Random(seed);
                    DMesh3 good = Invariance.Transformed(Block(6, slope, rnd), Similarity.ByName(frame)), input = WithCopies(good, 8, rnd);
                    var pipeline = new SolidBooleanPipeline(new[] { input }, ExactMeshBoolean.Operations.Union) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair };
                    Assert.True(pipeline.Compute(), pipeline.Error);
                    Assert.Equal("MeshAutoRepair", Assert.Single(pipeline.Report.RepairedInputs).Method);
                    Assert.True(Farthest(good, pipeline.Result) <= 1e-7 * good.GetBounds().DiagonalLength);     // (the distance query itself is good to about 1e-8)
                    // (twice on one instance)
                    var repair = new MeshAutoRepair(new DMesh3(input));
                    for (int k = 0; k < 2; ++k) {
                        Assert.True(repair.Apply());
                        Assert.Equal(Surface(good), Surface(repair.Mesh));
                        repair.Mesh = new DMesh3(input);
                    }
                }
        }

        // the largest distance of a corner or a middle of a triangle of a from b
        static double Farthest(DMesh3 a, DMesh3 b)
        {
            var tree = new DMeshAABBTree3(b, true);
            double far = 0;
            foreach (int t in a.TriangleIndices()) {
                Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
                a.GetTriVertices(t, ref p, ref q, ref r);
                foreach (Vector3d x in new[] { p, 0.5 * (p + q), 0.5 * (q + r), 0.5 * (r + p), (p + q + r) / 3 })
                    far = Math.Max(far, Math.Sqrt(MeshQueries.TriangleDistance(b, tree.FindNearestTriangle(x), x).GetSquared()));
            }
            return far;
        }

        /// <summary> two boxes that share a face, both with its triangles, and a gap beside it: MeshAutoRepair leaves the face to both, so each closes with its own </summary>
        [Fact]
        public void ACommonFaceBesideAGap_StaysInMeshAutoRepair()
        {
            for (int gap = 0; gap < 12; ++gap) {
                DMesh3 m = BoxesWithOneCommonFace(3, -1, -3);
                m.RemoveTriangle(m.TriangleIndices().Where(t => m.GetTriCentroid(t).x == 1).ElementAt(gap));
                var repair = new MeshAutoRepair(m);
                Assert.True(repair.Apply());
                Assert.True(repair.Mesh.IsClosed());
                Assert.Equal(24.0, Invariance.Volume(repair.Mesh), 6);
            }
        }

        // boxes from (-1, -1, low) to (1, 1, 1): all have the face z = 1
        static DMesh3 BoxesWithOneCommonFace(int cells, params double[] low)
        {
            var m = new DMesh3();
            foreach (double z in low) {
                DMesh3 box = new GridBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-1, -1, z), new Vector3d(1, 1, 1))), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
                MeshEditor.Append(m, box);
            }
            return m;
        }

        /// <summary> solids with a common face store its triangles as often, and each needs its own: nothing is dropped, and none of them loses solid </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SolidsWithACommonFace_KeepTheirTriangles(string frame)
        {
            foreach (int cells in new[] { 1, 3 }) {
                DMesh3 boxes = BoxesWithOneCommonFace(cells, -1, -3, -2), m = Invariance.Transformed(boxes, Similarity.ByName(frame));
                double size = Invariance.Volume(m) / Invariance.Volume(boxes);
                Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(new DMesh3(m)));
                var repair = new MeshRobustRepair(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal(0, repair.RepeatedTrianglesDropped);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
                Assert.Equal(16.0, Invariance.Volume(repair.Mesh) / size, 6);
            }
        }

        // the triangles of m again, with vertices of their own
        static void Copy(DMesh3 m, IEnumerable<int> triangles, bool turned = false)
        {
            foreach (int t in triangles.ToArray()) {
                int a = m.AppendVertex(m.GetTriVertex(t, 0)), b = m.AppendVertex(m.GetTriVertex(t, 1)), c = m.AppendVertex(m.GetTriVertex(t, 2));
                m.AppendTriangle(turned ? b : a, turned ? a : b, c);
            }
        }

        // nothing is dropped, and the repair gives the same as before
        static void AssertAsBefore(DMesh3 input)
        {
            var m = new DMesh3(input);
            Assert.True(MeshRobustRepairRepeats.HasRepeats(m));
            Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(m));
            Assert.Equal("", Invariance.Difference(input, m));
            MeshRobustRepair r = new MeshRobustRepair(new DMesh3(input)), old = new MeshRobustRepair(new DMesh3(input)) { KeepRepeatsForTests = true };
            Assert.Equal(old.Apply(), r.Apply());
            Assert.Equal(old.ResultReason + old.ResultPath + old.ResultLosses + old.RepeatedTrianglesDropped, r.ResultReason + r.ResultPath + r.ResultLosses + r.RepeatedTrianglesDropped);
            Assert.Equal("", Invariance.Difference(old.Mesh, r.Mesh));
        }

        /// <summary> of every triangle one is left, however often it is stored, and the one with the most neighbours stays </summary>
        [Fact]
        public void OneOfEachIsLeft()
        {
            DMesh3 box = BoxesWithOneCommonFace(6, -1), m = new DMesh3(box);
            int[] top = box.TriangleIndices().Where(t => box.GetTriCentroid(t).z == 1).ToArray();
            Copy(m, top);
            Copy(m, top.Take(5));
            Assert.Equal(top.Length + 5, MeshRobustRepairRepeats.DropMistakes(m));
            Assert.Equal(box.TriangleIndices(), m.TriangleIndices());
            Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(m));
        }

        /// <summary> with any other fault the copies stay: a triangle next to a gap or a turned one can be needed by another solid </summary>
        [Theory]
        [InlineData("missing")]
        [InlineData("turned")]
        [InlineData("turned copy")]
        public void WithAnotherFault_TheCopiesStay(string fault)
        {
            DMesh3 m = BoxesWithOneCommonFace(4, -1);
            Copy(m, Enumerable.Range(0, 3));
            Assert.Equal(3, MeshRobustRepairRepeats.DropMistakes(new DMesh3(m)));
            if (fault == "missing")
                m.RemoveTriangle(20);
            else if (fault == "turned")
                m.ReverseTriOrientation(20);
            else
                Copy(m, new[] { 20 }, true);
            AssertAsBefore(m);
        }

        /// <summary> copies in a face that two solids share, or beside one: the file does not say which copy is one too many </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void SolidsWithACommonFaceAndCopies_AreRepairedAsBefore(bool missing)
        {
            DMesh3 m = BoxesWithOneCommonFace(3, -1, -3);
            Copy(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t).z == 1).Take(4));
            if (missing)
                foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).x == 1).Take(3).ToArray())
                    m.RemoveTriangle(t);
            AssertAsBefore(m);
        }

        /// <summary> a body that is stored twice as a whole stays twice, also if one of the two has a hole: a hollow space in it depends on how often the body counts </summary>
        [Theory]
        [InlineData(0, false)]
        [InlineData(5, false)]
        [InlineData(53, false)]
        [InlineData(54, false)]
        [InlineData(0, true)]
        [InlineData(5, true)]
        [InlineData(53, true)]
        public void ABodyStoredTwice_StaysTwice(int missing, bool besideALargerOne)
        {
            // (108 triangles: with 54 again it is half, and those go)
            DMesh3 box = BoxesWithOneCommonFace(3, -1), m = new DMesh3(box);
            Assert.Equal(108, box.TriangleCount);
            Copy(m, box.TriangleIndices().Skip(missing));
            if (besideALargerOne) {
                DMesh3 large = BoxesWithOneCommonFace(9, -1);
                MeshTransforms.Translate(large, 5, 0, 0);
                MeshEditor.Append(m, large);
            }
            Assert.Equal(missing == 54 ? 54 : 0, MeshRobustRepairRepeats.DropMistakes(m));
        }

        /// <summary> a body stored twice that touches a larger one along edges is no surface of its own, but the edges are in balance with it: no mistake </summary>
        [Fact]
        public void ABodyStoredTwice_OnALargerOne_StaysTwice()
        {
            DMesh3 m = BoxesWithOneCommonFace(6, -1);
            var small = new DMesh3();
            var ids = new Dictionary<Vector3d, int>();
            int corner(double x, double y, double z) {
                var p = new Vector3d(x, y, z);
                return ids.TryGetValue(p, out int id) ? id : ids[p] = small.AppendVertex(p);
            }
            // (a tetrahedron on an edge of the box)
            Vector3d[] e = m.EdgeIndices().Select(i => m.GetEdgeV(i)).Where(v => m.GetVertex(v.a).z == 1 && m.GetVertex(v.b).z == 1).Take(1).SelectMany(v => new[] { m.GetVertex(v.a), m.GetVertex(v.b) }).ToArray();
            int a = corner(e[0].x, e[0].y, e[0].z), b = corner(e[1].x, e[1].y, e[1].z), c = corner(0.1, 0.2, 3), d = corner(-0.3, 0.1, 3);
            small.AppendTriangle(a, b, c);
            small.AppendTriangle(b, a, d);
            small.AppendTriangle(c, b, d);
            small.AppendTriangle(a, c, d);
            Assert.True(small.IsClosed());
            MeshEditor.Append(m, small);
            MeshEditor.Append(m, small);
            Assert.Equal(0, MeshRobustRepairRepeats.DropMistakes(m));
        }

        /// <summary> hollow boxes with copies: the hollow space stays, also where a wall is stored twice </summary>
        [Fact]
        public void AHollowBoxWithCopies_StaysHollow()
        {
            foreach (int every in new[] { 1, 2, 3, 5 })
                foreach (double h in new[] { 0.4, 0.5, 0.8 }) {
                    DMesh3 m = BoxesWithOneCommonFace(3, -1), hollow = BoxesWithOneCommonFace(2, -1);
                    MeshTransforms.Scale(hollow, h);
                    hollow.ReverseOrientation();
                    MeshEditor.Append(m, hollow);
                    Copy(m, m.TriangleIndices().Where(t => t % every == 0));
                    var r = new MeshRobustRepair(m);
                    Assert.True(r.Apply(), r.ResultReason);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                    double error = Math.Abs(Invariance.Volume(r.Mesh) - 8 * (1 - h * h * h));
                    Assert.True(error < (every == 1 ? 0.1 : 1e-9), every + " " + h + ": " + error);
                }
        }

        /// <summary> the caller's mesh stays as given where the repair refuses it </summary>
        [Fact]
        public void ARefusedInput_KeepsItsCopies()
        {
            // a flat sheet with two sides, and one triangle again
            var m = new DMesh3();
            for (int k = 0; k < 6; ++k)
                m.AppendVertex(new Vector3d(k / 2, k % 2, 0));
            for (int side = 0; side < 2; ++side) {
                int[] v = Enumerable.Range(0, 6).Select(k => side == 0 ? k : m.AppendVertex(m.GetVertex(k))).ToArray();
                for (int k = 0; k < 4; ++k)
                    m.AppendTriangle(v[(k + side) % 2 == 0 ? k : k + 1], v[(k + side) % 2 == 0 ? k + 1 : k], v[k + 2]);
            }
            Copy(m, new[] { 0 });
            Assert.Equal(1, MeshRobustRepairRepeats.DropMistakes(new DMesh3(m)));
            var given = new DMesh3(m);
            var repair = new MeshRobustRepair(m) { SkipSolidifyForTests = true, AlphaWrapFallback = false };
            Assert.False(repair.Apply());
            Assert.Equal("", Invariance.Difference(given, m));
            // (in Mesh is what the repair made of the input without the copy, as for a file that never had it)
            var without = new DMesh3(m);
            MeshRobustRepairRepeats.DropMistakes(without);
            var plain = new MeshRobustRepair(new DMesh3(without)) { SkipSolidifyForTests = true, AlphaWrapFallback = false };
            Assert.False(plain.Apply());
            Assert.NotEqual("", Invariance.Difference(without, plain.Mesh));
            Assert.Equal("", Invariance.Difference(plain.Mesh, repair.Mesh));
        }

        /// <summary> cancelled: false, with the caller's mesh as it was (near the end the result can be complete already) </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Cancelled_TheMeshStaysAsGiven(bool touching)
        {
            // (a body that crosses another one, so that there is work to cancel, or one that shares an edge with it, so that the result is compared with the input)
            DMesh3 both = touching ? BoxesWithOneCommonFace(3, -1) : Block(6, 0.5, new Random(4)), other = BoxesWithOneCommonFace(touching ? 3 : 2, -1);
            MeshTransforms.Translate(other, touching ? new Vector3d(2, 2, 0) : new Vector3d(0.3, 2.6, 4.7));
            MeshEditor.Append(both, other);
            if (touching) {
                // (and one inside out that crosses the first)
                DMesh3 crossing = BoxesWithOneCommonFace(3, -1);
                crossing.ReverseOrientation();
                MeshTransforms.Translate(crossing, -1, -1, -1);
                MeshEditor.Append(both, crossing);
            }
            DMesh3 input = WithCopies(both, 8, new Random(4)), m = new DMesh3(input);
            Assert.True(MeshRobustRepairRepeats.DropMistakes(new DMesh3(input)) > 0);
            int questions = 0;
            var whole = new MeshRobustRepair(new DMesh3(input)) { CancelF = () => ++questions < 0 };
            Assert.True(whole.Apply(), whole.ResultReason);
            Assert.True(questions > 1);
            int cancelled = 0;
            for (int stop = 0; stop < questions; stop += touching ? 1 : 1 + questions / 20) {
                int asked = 0;
                var r = new MeshRobustRepair(m) { CancelF = () => ++asked > stop };
                if (r.Apply())
                    continue;
                ++cancelled;
                Assert.Same(m, r.Mesh);
                Assert.Equal("", Invariance.Difference(input, m));
            }
            Assert.True(cancelled > 0);
        }
    }
}
