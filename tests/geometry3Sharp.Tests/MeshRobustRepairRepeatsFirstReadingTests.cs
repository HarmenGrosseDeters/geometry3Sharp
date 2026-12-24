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
            foreach (int t in sheet.TriangleIndices()) {
                Index3i v = sheet.GetTriangle(t);
                foreach (bool turned in new[] { true, true, false }) {
                    int x = m.AppendVertex(sheet.GetVertex(v.a)), y = m.AppendVertex(sheet.GetVertex(v.b)), z = m.AppendVertex(sheet.GetVertex(v.c));
                    m.AppendTriangle(turned ? y : x, turned ? x : y, z);
                }
            }
            Assert.Equal(8, m.TriangleCount);
            Assert.Equal(4, MeshRobustRepairRepeats.Drop(m, true));
            Assert.Equal(4, m.TriangleCount);
            Assert.Equal(0, MeshRobustRepairRepeats.Drop(m, true));
        }

        /// <summary> the caller's mesh stays as given where the repair refuses it </summary>
        [Fact]
        public void ARefusedInput_KeepsItsCopies()
        {
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, 0)), m.AppendVertex(new Vector3d(1, 0, 0)), m.AppendVertex(new Vector3d(0, 1, 0)));
            var repair = new MeshRobustRepair(m) { SkipSolidifyForTests = true, AlphaWrapFallback = false };
            Assert.False(repair.Apply());
            Assert.Equal(2, m.TriangleCount);
        }
    }
}
