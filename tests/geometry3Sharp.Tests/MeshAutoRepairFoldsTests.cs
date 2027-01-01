using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4098, a door frame of a real model: the front of a frame is missing around its opening. The hole is long and narrow and runs around the opening, and its fill covered the opening
    // twice, there and back
    public class MeshAutoRepairFoldsTests
    {
        // a frame of 10 x 10, width w and depth 1; without: how many of the four sides of its front are missing, all in one hole. bend: how far the front of the inner edge lies back
        internal static DMesh3 Frame(double w, int without, double bend)
        {
            var m = new DMesh3();
            var at = new int[4, 4];
            for (int i = 0; i < 4; ++i) {
                double x = i == 1 || i == 2 ? 1 : 0, y = i >= 2 ? 1 : 0;
                double u = w + (10 - 2 * w) * x, v = w + (10 - 2 * w) * y;
                at[0, i] = m.AppendVertex(new Vector3d(10 * x, 10 * y, 0));
                at[1, i] = m.AppendVertex(new Vector3d(u, v, bend));
                at[2, i] = m.AppendVertex(new Vector3d(u, v, 1));
                at[3, i] = m.AppendVertex(new Vector3d(10 * x, 10 * y, 1));
            }
            for (int r = 0; r < 4; ++r)
                for (int i = 0; i < 4; ++i) {
                    if (r == 0 && i < without)
                        continue;
                    int a = at[r, i], b = at[r, (i + 1) % 4], c = at[(r + 1) % 4, (i + 1) % 4], d = at[(r + 1) % 4, i];
                    m.AppendTriangle(a, c, b);
                    m.AppendTriangle(a, d, c);
                }
            return m;
        }

        // #4785, the thread of a screw jar: a tube whose inner wall has a narrow slit that climbs around it like a thread. One hole with a rim of about 2 n turns edges; a slit of width 0 is no slit
        internal static DMesh3 ThreadSlit(int n, int rows, double turns, double width)
        {
            const double Outer = 1.2, Height = 1.5;
            var m = new DMesh3();
            int add(double q, int i, double z) => m.AppendVertex(new Vector3d(q * Math.Cos(2 * Math.PI * i / n), q * Math.Sin(2 * Math.PI * i / n), z));
            double z_of(int i, int j) => j == 0 ? 0 : j == rows ? Height : Height * (j + i / (double)n) / rows;
            int[] bottom = Enumerable.Range(0, n).Select(i => add(Outer, i, 0)).ToArray(), top = Enumerable.Range(0, n).Select(i => add(Outer, i, Height)).ToArray();
            int[][] wall = Enumerable.Range(0, rows + 1).Select(j => Enumerable.Range(0, n).Select(i => add(1, i, z_of(i, j))).ToArray()).ToArray();
            for (int i = 0; i < n; ++i) {
                int k = (i + 1) % n;
                m.AppendTriangle(bottom[i], bottom[k], top[k]); m.AppendTriangle(bottom[i], top[k], top[i]);
                m.AppendTriangle(top[i], top[k], wall[rows][k]); m.AppendTriangle(top[i], wall[rows][k], wall[rows][i]);
                m.AppendTriangle(bottom[k], bottom[i], wall[0][i]); m.AppendTriangle(bottom[k], wall[0][i], wall[0][k]);
            }
            // (the upper side of the slit has corners of its own, but for its two ends)
            int first = Math.Max(1, rows / 2 - (int)(turns / 2)) * n, last = first + (int)Math.Round(turns * n);
            var above = new Dictionary<int, int>();
            int upper(int i, int j)
            {
                int s = j * n + i;
                if (width == 0 || s <= first || s >= last)
                    return wall[j][i];
                if (above.TryGetValue(s, out int v) == false)
                    above[s] = v = add(1, i, z_of(i, j) + width * Height / rows);
                return v;
            }
            void face(params int[] q) { for (int i = 2; i < q.Length; ++i) m.AppendTriangle(q[0], q[i], q[i - 1]); }
            for (int i = 0; i + 1 < n; ++i)
                for (int j = 0; j < rows; ++j)
                    face(upper(i, j), upper(i + 1, j), wall[j + 1][i + 1], wall[j + 1][i]);
            int e = n - 1;
            face(wall[1][e], wall[0][e], wall[0][0], upper(0, 1), wall[2][0]);
            for (int j = 1; j < rows - 1; ++j)
                face(upper(e, j), upper(0, j + 1), wall[j + 2][0], wall[j + 1][e]);
            face(upper(e, rows - 1), wall[rows][0], wall[rows][e]);
            return m;
        }

        // the first fill goes across the bore, there and back (#4785). A rim above the old limit of 500 corners was not asked: a sheet stayed in the bore (1.28, 1.58 and 1.65 times the area)
        [Theory]
        [InlineData(64, 12, 5.0)] [InlineData(48, 14, 9.0)] [InlineData(96, 10, 6.5)]
        public void ALongSlitAroundABore_IsFilledWithoutCoveringTheBore(int n, int rows, double turns)
        {
            DMesh3 slit = ThreadSlit(n, rows, turns, 0.1), clean = ThreadSlit(n, rows, turns, 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(clean, true));
            Assert.InRange(new MeshBoundaryLoops(slit).Single().VertexCount, 501, 2000);
            var repair = new MeshAutoRepair(slit);
            Assert.True(repair.Apply());
            Vector2d c = VolumeArea(clean), r = VolumeArea(repair.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));
            Assert.True(repair.FoldedFillsForTests > 0);
            Assert.InRange(r.x / c.x, 0.999, 1.001);
            Assert.InRange(r.y / c.y, 0.999, 1.001);
        }

        // a progress source that says yes only once, at any of its calls: the repair stops, whichever step asked (a rim of 2,000 corners is searched for seconds, so the search asks, too)
        [Fact]
        public void ACancelThatIsSaidOnce_StopsTheRepair()
        {
            int calls = 0, yesAt = -1;
            Func<MeshAutoRepair> repair = () => new MeshAutoRepair(Frame(0.5, 2, 0.05)) { Progress = new ProgressCancel(() => ++calls == yesAt) };
            MeshAutoRepair whole = repair();
            Assert.True(whole.Apply());
            Assert.Equal(1, whole.FoldedFillsForTests);
            int all = calls;
            for (yesAt = 1; yesAt <= all; ++yesAt) {
                calls = 0;
                Assert.False(repair().Apply(), "yes at call " + yesAt + " of " + all);
                Assert.Equal(yesAt, calls);
            }
        }

        [Fact]
        public void TheSearchForTheLeastArea_AsksForACancelInEveryRound()
        {
            const int N = 40;
            Vector3d[] p = Enumerable.Range(0, N).Select(i => new Vector3d(Math.Cos(2 * Math.PI * i / N), Math.Sin(2 * Math.PI * i / N), 0)).ToArray();
            int calls = 0, yesAt = 0;
            var repair = new MeshAutoRepair(new DMesh3()) { Progress = new ProgressCancel(() => ++calls == yesAt) };
            foreach (Vector3d q in p)
                repair.Mesh.AppendVertex(q);
            int[] loop = Enumerable.Range(0, N).ToArray();
            Assert.Equal(N - 2, repair.least_area_fill(loop, p, new HashSet<int>(), out _).Count);
            Assert.Equal(N - 2, calls);
            yesAt = N + 5;
            Assert.Null(repair.least_area_fill(loop, p, new HashSet<int>(), out _));
            Assert.Equal(yesAt, calls);
        }

        static Vector2d VolumeArea(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex);

        public static IEnumerable<object[]> Frames()
        {
            foreach (double w in new[] { 0.1, 0.5, 1.5 })
                foreach (int without in new[] { 1, 2, 3 })
                    foreach (double bend in new[] { 0, 0.05, 0.3 })
                        yield return new object[] { w, without, bend };
        }

        static void AssertFrame(DMesh3 clean, DMesh3 result)
        {
            Vector2d c = VolumeArea(clean), r = VolumeArea(result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
            Assert.InRange(r.x / c.x, 1 - 1e-6, 1 + 1e-6);
            Assert.InRange(r.y / c.y, 1 - 1e-6, 1 + 1e-6);
        }

        // (on the old code the frames of width 0.5 with two sides missing and a bend had 1.8 times the area)
        [Theory]
        [MemberData(nameof(Frames))]
        public void AHoleAroundAnOpening_IsFilledWithoutCoveringIt(double w, int without, double bend)
        {
            var repair = new MeshAutoRepair(Frame(w, without, bend));
            Assert.True(repair.Apply());
            AssertFrame(Frame(w, 0, bend), repair.Mesh);
        }

        [Fact]
        public void AHoleAroundAnOpening_IsFilledTheSameInEveryFrame()
        {
            DMesh3 reference = null;
            foreach (Similarity s in Similarity.All()) {
                var repair = new MeshAutoRepair(Invariance.Transformed(Frame(0.5, 2, 0.3), s));
                Assert.True(repair.Apply());
                Assert.True(repair.FoldedFillsForTests > 0 || s.IsExact == false);      // (in a turned frame the first fill can be another one)
                AssertFrame(Invariance.Transformed(Frame(0.5, 0, 0.3), s), repair.Mesh);
                reference = reference ?? repair.Mesh;
                Assert.Equal(reference.TriangleCount, repair.Mesh.TriangleCount);
                if (s.IsExact)
                    foreach (int t in reference.TriangleIndices())
                        Assert.Equal(reference.GetTriangle(t), repair.Mesh.GetTriangle(t));
            }
        }

        // a tube whose ends are slits: the way along three sides of a rectangle of 100 x width and back beside it. A narrow one covers no opening, and its fill stays as it is: with the
        // smallest fill of such slits a real model got gaps without a volume inside its solids
        [Theory]
        [InlineData(1.0, 0.01, 0)]
        [InlineData(40.0, 0.01, 2)]
        [InlineData(40.0, 10.0, 2)]      // (a flat hole whose fill has four times its area)
        public void OnlyAWideOpening_CountsAsCovered(double width, double g, int replaced)
        {
            var p = new[] { new Vector2d(0, 0), new Vector2d(width, 0), new Vector2d(width, 100), new Vector2d(0, 100), new Vector2d(0, 100 - g), new Vector2d(width - g, 100 - g),
                new Vector2d(width - g, g), new Vector2d(0, g) };
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                foreach (Vector2d q in p)
                    m.AppendVertex(new Vector3d(q.x, q.y, 5 * k));
            for (int i = 0; i < p.Length; ++i) {
                int j = (i + 1) % p.Length;
                m.AppendTriangle(i, j, p.Length + j);
                m.AppendTriangle(i, p.Length + j, p.Length + i);
            }
            var repair = new MeshAutoRepair(m) { KeepIntersectingFills = true };      // (as in MeshRobustRepair; else the fill of LiepaHoleFill is taken first)
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.Equal(replaced, repair.FoldedFillsForTests);
        }

        // three corners in a row on a straight edge cost no area, but the triangle between them has none: it would make a clean result unclean
        [Fact]
        public void CornersOnAStraightEdge_GiveNoTriangleWithoutArea()
        {
            var rnd = new Random(3);
            for (int round = 0; round < 50; ++round) {
                var c = new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 3, 0), new Vector3d(0, 3, 0) };
                var p = new List<Vector3d>();
                for (int side = 0; side < 4; ++side)
                    for (int k = 0, n = rnd.Next(1, 5); k < n; ++k)
                        p.Add(Vector3d.Lerp(c[side], c[(side + 1) % 4], k / (double)n));
                var m = new DMesh3();
                foreach (Vector3d q in p)
                    m.AppendVertex(q);
                List<Index3i> fill = new MeshAutoRepair(m).least_area_fill(Enumerable.Range(0, p.Count).ToArray(), p.ToArray(), new HashSet<int>(), out double least);
                if (p.Count == 4)
                    continue;
                Assert.Equal(p.Count - 2, fill.Count);
                Assert.Equal(12, least, 9);
                Assert.True(fill.TrueForAll(t => MathUtil.Area(p[t.a], p[t.b], p[t.c]) > 0.01));
            }
        }

        // two slits that meet at a corner need such triangles: another way would span the opening between them
        [Fact]
        public void Slits_AreClosedWithTrianglesWithoutArea()
        {
            var p = new[] { new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(20, 0, 0), new Vector3d(20, 10, 0), new Vector3d(20, 0, 0), new Vector3d(10, 0, 0) };
            var m = new DMesh3();
            foreach (Vector3d q in p)
                m.AppendVertex(q);
            List<Index3i> fill = new MeshAutoRepair(m).least_area_fill(new[] { 0, 1, 2, 3, 4, 5 }, p, new HashSet<int>(), out double least);
            Assert.Equal(4, fill.Count);
            Assert.Equal(0, least);
        }

        // a fill of several times the least area whose layers lie apart: it encloses something, and stays
        [Fact]
        public void AFillThatEnclosesSomething_IsNoFold()
        {
            var p = new[] { new Vector3d(0.135, 0.244, 0.938), new Vector3d(1.893, -0.388, 1.091), new Vector3d(0, 0, 0), new Vector3d(-0.027, 0.154, 0.948), new Vector3d(0.531, 2.052, 0.654),
                new Vector3d(2.370, 1.466, 0.803), new Vector3d(0.619, 1.894, 0.684) };
            // (mirrored, the space lies on the other side of the fill)
            foreach (double mirror in new[] { 1.0, -1.0 })
            foreach (int turn in new[] { 0, 1 }) {
                var m = new DMesh3();
                foreach (double f in new[] { 1.0, 1.5 })
                    foreach (Vector3d q in p)
                        m.AppendVertex(new Vector3d(mirror, 1, 1) * (new Vector3d(1, 0.8, 0.8) + f * (q - new Vector3d(1, 0.8, 0.8))));
                for (int i = 0; i < p.Length; ++i) {
                    int j = (i + 1) % p.Length;
                    m.AppendTriangle(turn == 0 ? new Index3i(i, j, p.Length + j) : new Index3i(j, i, p.Length + j));
                    m.AppendTriangle(turn == 0 ? new Index3i(i, p.Length + j, p.Length + i) : new Index3i(p.Length + j, i, p.Length + i));
                }
                var repair = new MeshAutoRepair(m) { KeepIntersectingFills = true };
                repair.Apply();
                Assert.Equal(0, repair.FoldedFillsForTests);
            }
        }

        // something small stands where the least fill would run, beside the folded one, which stays
        [Fact]
        public void AFillThatMeetsTheMesh_DoesNotReplaceOneThatDoesNot()
        {
            foreach (double z in new[] { 0.0124, -3 }) {
                DMesh3 m = Frame(0.5, 2, 0.05);
                var c = new Vector3d(6.4246, 0.2864, z);
                int a = m.AppendVertex(c), b = m.AppendVertex(c + 0.02 * Vector3d.AxisX), d = m.AppendVertex(c + 0.02 * Vector3d.AxisY), e = m.AppendVertex(c + 0.02 * Vector3d.AxisZ);
                m.AppendTriangle(a, d, b);
                m.AppendTriangle(a, b, e);
                m.AppendTriangle(b, d, e);
                m.AppendTriangle(d, a, e);
                var repair = new MeshAutoRepair(m) { RemoveMode = MeshAutoRepair.RemoveModes.None };
                Assert.True(repair.Apply());
                Assert.Equal(z > 0 ? 0 : 1, repair.FoldedFillsForTests);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));
            }
        }

        // the hole is a slit around the opening, and its fill touches something small: in the exact pipelines, which resolve that, it still replaces the sheets over the opening. On its own MeshAutoRepair
        // keeps the fill that meets nothing, and so do the pipelines where the hole is no slit
        [Theory]
        [InlineData(0.02, true, 1)]
        [InlineData(0.02, false, 0)]
        [InlineData(0.5, true, 0)]
        public void TheFillOfASlitThatTouchesTheMesh_StaysInTheExactPipelines(double w, bool exact, int replaced)
        {
            foreach (Similarity s in Similarity.All()) {
                if (s.IsExact == false)
                    continue;
                DMesh3 m = Frame(w, 2, 0);
                var c = new Vector3d(6.4246, 0.57 * w, -0.015);
                double d = 0.04 * w;
                int a = m.AppendVertex(c), b = m.AppendVertex(c + d * Vector3d.AxisX), e = m.AppendVertex(c + d * Vector3d.AxisY), f = m.AppendVertex(c + 0.03 * Vector3d.AxisZ);
                m.AppendTriangle(a, e, b);
                m.AppendTriangle(a, b, f);
                m.AppendTriangle(b, e, f);
                m.AppendTriangle(e, a, f);
                var repair = new MeshAutoRepair(Invariance.Transformed(m, s)) { RemoveMode = MeshAutoRepair.RemoveModes.None, KeepIntersectingFills = exact };
                Assert.True(repair.Apply());
                Assert.Equal(replaced, repair.FoldedFillsForTests);
            }
        }

        // the smallest triangulation of a dented square runs from the dent to the opposite corner; where the mesh has that edge already it takes another way
        [Fact]
        public void AnEdgeThatTheMeshHas_IsNoChordOfTheFill()
        {
            var p = new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 4, 0), new Vector3d(1, 1, 0.5) };
            var loop = new[] { 0, 1, 2, 3 };
            foreach (string edge in new[] { "none", "of the old fill", "of the mesh" }) {
                var m = new DMesh3();
                foreach (Vector3d q in p)
                    m.AppendVertex(q);
                int side = m.AppendVertex(new Vector3d(2, 0, -3));
                var own = new HashSet<int>();
                if (edge != "none") {
                    int t = m.AppendTriangle(1, 3, side);
                    if (edge == "of the old fill")
                        own.Add(t);
                }
                List<Index3i> fill = new MeshAutoRepair(m).least_area_fill(loop, p, own, out _);
                Assert.Equal(2, fill.Count);
                Assert.Equal(edge != "of the mesh", fill.TrueForAll(t => t.array.Contains(1) && t.array.Contains(3)));
            }
        }
    }
}
