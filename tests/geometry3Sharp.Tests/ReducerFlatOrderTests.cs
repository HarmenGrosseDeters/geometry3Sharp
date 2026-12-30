using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The Reducer spreads its collapses over a flat area. The errors there are only rounding, mostly below zero, and taken by their values they gave one vertex a star of
    /// up to 26,000 edges, and minutes instead of seconds (#4644)
    /// </summary>
    public class ReducerFlatOrderTests
    {
        /// <summary> Counts the edges the Reducer walks through after its collapses (the work that grew without limit), and the largest star it walked </summary>
        sealed class CountingReducer : Reducer
        {
            public long Walked;
            public int LargestStar;
            public CountingReducer(DMesh3 m) : base(m) { }
            protected override void UpdateNeighbours(int vid)
            {
                int n = mesh.GetVtxEdgeCount(vid);
                Walked += n;
                LargestStar = Math.Max(LargestStar, n);
                base.UpdateNeighbours(vid);
            }
        }

        // a square of side 1 in the plane z = 0, its vertices and triangles in a random order for a seed above 0
        static DMesh3 Square(int cells, int seed)
        {
            var vertices = Enumerable.Range(0, (cells + 1) * (cells + 1)).ToArray();
            var triangles = new List<Index3i>();
            for (int j = 0; j < cells; ++j)
                for (int i = 0; i < cells; ++i) {
                    int a = j * (cells + 1) + i;
                    triangles.Add(new Index3i(a, a + 1, a + cells + 2));
                    triangles.Add(new Index3i(a, a + cells + 2, a + cells + 1));
                }
            if (seed > 0) {
                var random = new Random(seed);
                Shuffle(vertices, random);
                Shuffle(triangles, random);
            }
            var m = new DMesh3();
            var id = new int[vertices.Length];
            foreach (int v in vertices)
                id[v] = m.AppendVertex(new Vector3d((double)(v % (cells + 1)) / cells, (double)(v / (cells + 1)) / cells, 0));
            foreach (Index3i t in triangles)
                m.AppendTriangle(id[t.a], id[t.b], id[t.c]);
            return m;
        }

        static void Shuffle<T>(IList<T> list, Random random)
        {
            for (int i = list.Count - 1; i > 0; --i) {
                int j = random.Next(i + 1);
                (list[i], list[j]) = (list[j], list[i]);
            }
        }

        static DMesh3 Moved(DMesh3 m, Similarity s)
        {
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices())
                r.SetVertex(v, s.Apply(m.GetVertex(v)));
            return r;
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void FlatSquare_NoVertexCollectsTheEdges(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            foreach (int seed in new[] { 0, 1 }) {
                DMesh3 m = Moved(Square(60, seed), s);
                var r = new CountingReducer(m);
                r.ReduceToTriangleCount(1440);
                string what = $"{frame}, seed {seed}: largest star {r.LargestStar}, {r.Walked} edges walked, {m.TriangleCount} triangles";
                // (a millimetre at UTM coordinates is flat but for the rounding of its coordinates: there the errors are no longer 0, but the work stays bounded)
                bool rounded = s.Name == Similarity.RotatedUtmMillimetre.Name;
                Assert.True(r.LargestStar <= (rounded ? 150 : 16) && r.Walked <= (rounded ? 60000 : 24000), what);
                Assert.True(m.TriangleCount <= 1440 && m.CheckValidity(eFailMode: FailMode.ReturnOnly), what);

                // still the whole square, with no triangle turned over
                double area = 0;
                foreach (int t in m.TriangleIndices()) {
                    area += m.GetTriArea(t);
                    Assert.True(m.GetTriNormal(t).Dot(s.ApplyDirection(Vector3d.AxisZ)) > (rounded ? 0 : 0.99), what + ", " + m.GetTriNormal(t).Dot(s.ApplyDirection(Vector3d.AxisZ)));
                }
                Assert.Equal(1.0, area / (s.Scale * s.Scale), 6);
            }
        }

        [Fact]
        public void FlatSquare_ScaledByAPowerOfTwo_SameResultBitForBit()
        {
            Similarity turn = Similarity.All().First(x => x.Rotation.EpsilonEqual(Matrix3d.Identity, 1e-6) == false && x.Translation == Vector3d.Zero);
            DMesh3 start = Moved(Square(30, 1), turn);
            DMesh3 first = null;
            foreach (double scale in new[] { 1, 1, 1024, 1.0 / 1024 }) {
                var m = new DMesh3(start);
                MeshTransforms.Scale(m, scale);
                new Reducer(m).ReduceToTriangleCount(300);
                MeshTransforms.Scale(m, 1 / scale);
                first ??= m;
                Assert.Equal(first.Vertices(), m.Vertices());
                Assert.Equal(first.Triangles(), m.Triangles());
            }
        }

        /// <summary> A box with flat faces and a dome: the flat faces go first, and the dome keeps its triangles as long as they last </summary>
        [Fact]
        public void FlatFacesGoBeforeCurvedOnes()
        {
            DMesh3 m = Square(40, 1);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                double x = 4 * p.x - 2, y = 4 * p.y - 2, h = 1 - x * x - y * y;
                m.SetVertex(v, new Vector3d(p.x, p.y, h > 0 ? 0.2 * h : 0));
            }
            Similarity turn = Similarity.All().First(x => x.Rotation.EpsilonEqual(Matrix3d.Identity, 1e-6) == false);
            m = Moved(m, turn);
            Func<DMesh3, int> raised = x => x.Vertices().Count(p => turn.Inverse(p).z > 1e-6);
            int before = raised(m);
            var r = new CountingReducer(m);
            r.ReduceToTriangleCount(2000);
            Assert.True(before > 250 && raised(m) == before && r.LargestStar <= 16, $"{raised(m)} of {before} raised vertices left, largest star {r.LargestStar}");
        }
    }
}
