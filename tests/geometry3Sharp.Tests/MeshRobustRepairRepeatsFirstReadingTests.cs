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

        /// <summary> copies that face the other way can be a sheet without thickness: the first reading leaves them to the second one, as before </summary>
        [Fact]
        public void CopiesThatFaceTheOtherWay_StayInTheFirstReading()
        {
            var sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(0, 0, 0)), b = sheet.AppendVertex(new Vector3d(1, 0, 0)), c = sheet.AppendVertex(new Vector3d(1, 1, 0)), d = sheet.AppendVertex(new Vector3d(0, 1, 0));
            sheet.AppendTriangle(a, b, c);
            sheet.AppendTriangle(a, c, d);
            var m = new DMesh3(sheet);
            // (more of the sheet, stored once)
            int[] far = { m.AppendVertex(new Vector3d(2, 0, 0)), m.AppendVertex(new Vector3d(2, 1, 0)) };
            m.AppendTriangle(b, far[0], far[1]);
            m.AppendTriangle(b, far[1], c);
            foreach (int t in sheet.TriangleIndices()) {
                Index3i v = sheet.GetTriangle(t);
                foreach (bool turned in new[] { true, false, false }) {
                    int x = m.AppendVertex(sheet.GetVertex(v.a)), y = m.AppendVertex(sheet.GetVertex(v.b)), z = m.AppendVertex(sheet.GetVertex(v.c));
                    m.AppendTriangle(turned ? y : x, turned ? x : y, z);
                }
            }
            Assert.Equal(10, m.TriangleCount);
            Assert.Equal(4, MeshRobustRepairRepeats.Drop(m, true));
            Assert.Equal(6, m.TriangleCount);
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(m, true));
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
                Assert.Equal(0, MeshRobustRepairRepeats.Drop(new DMesh3(m), true));
                var repair = new MeshRobustRepair(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal(0, repair.RepeatedTrianglesDropped);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
                Assert.Equal(16.0, Invariance.Volume(repair.Mesh) / size, 6);
            }
        }

        /// <summary> two boxes with a common face of 32 triangles, some copies more by mistake: only those go, also in the common face, and copies that face the other way stay </summary>
        [Theory]
        [InlineData(1, 0)]
        [InlineData(2, 0)]
        [InlineData(1, 1)]
        public void CopiesByMistake_GoFromTheCommonFaceToo(int more, int turned)
        {
            DMesh3 boxes = BoxesWithOneCommonFace(4, -1, -3), m = new DMesh3(boxes);
            var top = boxes.TriangleIndices().Where(t => boxes.GetTriCentroid(t).z == 1).Take(32).ToList();
            var side = boxes.TriangleIndices().Where(t => boxes.GetTriCentroid(t).x == 1).ToList();
            Assert.Equal(32, top.Count);
            // (a block of triangles side by side, one alone, and some of a side that is no common face)
            var copied = top.Take(9).Concat(top.Skip(20).Take(1)).Concat(side.Take(3)).ToList();
            foreach (int t in copied)
                for (int k = 0; k < more + turned; ++k) {
                    int a = m.AppendVertex(boxes.GetTriVertex(t, 0)), b = m.AppendVertex(boxes.GetTriVertex(t, 1)), c = m.AppendVertex(boxes.GetTriVertex(t, 2));
                    m.AppendTriangle(k < more ? a : b, k < more ? b : a, c);
                }
            Assert.Equal(more * copied.Count, MeshRobustRepairRepeats.Drop(m, true));
            Assert.Equal(boxes.TriangleCount + turned * copied.Count, m.TriangleCount);
        }

        /// <summary> an area stored twice, some of it three times and some once: the copies next to a triangle with one more look needed until that one is gone </summary>
        [Fact]
        public void AnAreaStoredTwice_SomeOfItThreeTimes_OneOfEachIsLeft()
        {
            DMesh3 box = BoxesWithOneCommonFace(6, -1), m = new DMesh3(box);
            var rnd = new Random(3);
            foreach (int t in box.TriangleIndices().Where(t => box.GetTriCentroid(t).z == 1 || box.GetTriCentroid(t).x == 1))
                for (int k = rnd.Next(100) < 8 ? 0 : rnd.Next(5) == 0 ? 2 : 1; k > 0; --k)
                    m.AppendTriangle(m.AppendVertex(box.GetTriVertex(t, 0)), m.AppendVertex(box.GetTriVertex(t, 1)), m.AppendVertex(box.GetTriVertex(t, 2)));
            int extra = m.TriangleCount - box.TriangleCount;
            Assert.Equal(extra, MeshRobustRepairRepeats.Drop(m, true));
            Assert.Equal(box.TriangleCount, m.TriangleCount);
        }

        /// <summary> a body that is stored twice as a whole stays twice, also if one of the two has a hole: a hollow space in it depends on how often the body counts </summary>
        [Theory]
        [InlineData(0)]
        [InlineData(5)]
        public void ABodyStoredTwice_StaysTwice(int missing)
        {
            DMesh3 box = BoxesWithOneCommonFace(3, -1), m = new DMesh3(box), other = new DMesh3(box);
            foreach (int t in other.TriangleIndices().Take(missing).ToArray())
                other.RemoveTriangle(t);
            MeshEditor.Append(m, other);
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(m, true));
            Assert.Equal(2 * box.TriangleCount - missing, m.TriangleCount);
        }

        /// <summary> also beside a larger body </summary>
        [Fact]
        public void ABodyStoredTwice_BesideALargerOne_StaysTwice()
        {
            DMesh3 box = BoxesWithOneCommonFace(3, -1), m = new DMesh3(box), other = new DMesh3(box), large = BoxesWithOneCommonFace(9, -1);
            other.RemoveTriangle(0);
            MeshEditor.Append(m, other);
            MeshTransforms.Translate(large, 5, 0, 0);
            MeshEditor.Append(m, large);
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(m, true));
        }

        /// <summary> a second square on a box, and walls on some of its sides: with two of four it is as much the foot of a damaged body as a mistake, and stays </summary>
        [Theory]
        [InlineData(1, 2)]
        [InlineData(2, 0)]
        [InlineData(3, 0)]
        public void ASquareWithWalls_GoesOnlyIfMostSidesHaveNone(int walls, int dropped)
        {
            var m = BoxesWithOneCommonFace(3, -1);
            double r = 1 / 3.0;
            var top = m.TriangleIndices().Where(t => m.GetTriCentroid(t).z == 1 && Math.Abs(m.GetTriCentroid(t).x) < r && Math.Abs(m.GetTriCentroid(t).y) < r).ToList();
            Assert.Equal(2, top.Count);
            var sides = new List<Index2i>();
            foreach (int t in top) {
                Index3i v = m.GetTriangle(t);
                m.AppendTriangle(m.AppendVertex(m.GetVertex(v.a)), m.AppendVertex(m.GetVertex(v.b)), m.AppendVertex(m.GetVertex(v.c)));
                for (int j = 0; j < 3; ++j) {
                    Vector3d a = m.GetVertex(v[j]), b = m.GetVertex(v[(j + 1) % 3]);
                    if (Math.Abs(a.x - b.x) < 0.1 || Math.Abs(a.y - b.y) < 0.1)
                        sides.Add(new Index2i(v[j], v[(j + 1) % 3]));
                }
            }
            Assert.Equal(4, sides.Count);
            foreach (Index2i s in sides.Take(walls))
                m.AppendTriangle(m.AppendVertex(m.GetVertex(s.b)), m.AppendVertex(m.GetVertex(s.a)), m.AppendVertex(new Vector3d(0, 0, 3)));
            Assert.Equal(dropped, MeshRobustRepairRepeats.Drop(m, true));
        }

        // a strip of four triangles, and the first one again
        static DMesh3 Strip()
        {
            var m = new DMesh3();
            for (int k = 0; k < 6; ++k)
                m.AppendVertex(new Vector3d(k / 2, k % 2, 0));
            for (int k = 0; k < 4; ++k)
                m.AppendTriangle(k % 2 == 0 ? k : k + 1, k % 2 == 0 ? k + 2 : k, k % 2 == 0 ? k + 1 : k + 2);
            m.AppendTriangle(m.AppendVertex(m.GetTriVertex(0, 0)), m.AppendVertex(m.GetTriVertex(0, 1)), m.AppendVertex(m.GetTriVertex(0, 2)));
            return m;
        }

        // the repair as it is and without the reading that leaves the copies out: the same result, status and reason; returns it
        static MeshRobustRepair AssertAsBefore(DMesh3 input, Action<MeshRobustRepair> set)
        {
            Assert.True(MeshRobustRepairRepeats.Drop(new DMesh3(input), true) > 0);
            MeshRobustRepair r = new MeshRobustRepair(new DMesh3(input)), old = new MeshRobustRepair(new DMesh3(input)) { KeepRepeatsForTests = true };
            set(r);
            set(old);
            Assert.Equal(old.Apply(), r.Apply());
            Assert.Equal(0, r.RepeatedTrianglesDropped);
            Assert.Equal(old.ResultReason + old.ResultPath + old.ResultLosses + old.UsedFullReading, r.ResultReason + r.ResultPath + r.ResultLosses + r.UsedFullReading);
            Assert.Equal("", Invariance.Difference(old.Mesh, r.Mesh));
            // (it stopped before the grid, which would take as long again)
            Assert.Contains("no_copies_loss", r.PhaseMilliseconds.Keys);
            Assert.DoesNotContain("no_copies_solidify", r.PhaseMilliseconds.Keys);
            return r;
        }

        /// <summary> refused without the copies: the repair goes on as if it had not left them out </summary>
        [Fact]
        public void ARefusedInput_IsRepairedWithItsCopies()
        {
            MeshRobustRepair r = AssertAsBefore(Strip(), (x) => { x.SkipSolidifyForTests = true; x.AlphaWrapFallback = false; });
            Assert.NotEqual("", r.ResultReason);
        }

        /// <summary> a result that lacks surface of the input does not count either, whether the caller asks for the mark or not </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AResultThatWouldLackSurface_IsRepairedWithItsCopies(bool mark)
        {
            // (a sheet beside the block, that no solid keeps)
            DMesh3 m = WithCopies(Block(6, 0.5, new Random(4)), 8, new Random(4));
            var at = new Vector3d(2, 2, 10);
            m.AppendTriangle(m.AppendVertex(at), m.AppendVertex(at + new Vector3d(2, 0, 9)), m.AppendVertex(at + new Vector3d(0, 2, 9)));
            MeshRobustRepair r = AssertAsBefore(m, (x) => x.MarkLostSurface = mark);
            Assert.Equal(mark, r.ResultLosses != MeshRobustRepair.Losses.None);
        }

        /// <summary> cancelled in the reading without the copies: false, with the caller's mesh as it was </summary>
        [Fact]
        public void Cancelled_TheMeshStaysAsGiven()
        {
            DMesh3 input = WithCopies(Block(6, 0.5, new Random(4)), 8, new Random(4)), m = new DMesh3(input);
            int questions = 0;
            Assert.True(new MeshRobustRepair(new DMesh3(input)) { CancelF = () => ++questions < 0 }.Apply());
            Assert.True(questions > 1);
            for (int stop = 0; stop < questions; ++stop) {
                int asked = 0;
                var r = new MeshRobustRepair(m) { CancelF = () => ++asked > stop };
                Assert.False(r.Apply());
                Assert.Same(m, r.Mesh);
                Assert.Equal("", Invariance.Difference(input, m));
            }
        }
    }
}
