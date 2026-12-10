using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2432: MeshRobustRepair.WithoutFlatSheets on a triangle soup (thousands of one-triangle flat components, the unwelded input of a repair).
    /// It tests "is a face of a solid" before "crosses a solid" (the winding number of a soup solid is a sum over all its triangles per
    /// query) and keeps the winding numbers of a position; the set of triangles left out must be the one of the reference below, the
    /// function as it was before (crossing first, one query per vertex).
    /// </summary>
    public class RobustRepairFlatSheetSoupTests
    {
        // the function before #2432, written out: the flat components, those of them that cross the solid of the others and are not a face
        // of a solid (the same constants), the triangle ids it leaves out
        static HashSet<int> ReferenceLeftOut(DMesh3 input)
        {
            var left = new HashSet<int>();
            if (input.BoundaryEdgeIndices().Any() == false)
                return left;
            var comps = new MeshConnectedComponents(input);
            comps.FindConnectedT();
            var cap = new MeshRobustRepair.CapBuffers();
            var flat = new List<int>();
            for (int c = 0; c < comps.Count; ++c)
                if (MeshRobustRepair.CappedZeroVolume(input, comps.Components[c].Indices, cap))
                    flat.Add(c);
            if (flat.Count == 0 || flat.Sum(c => comps.Components[c].Indices.Length) == input.TriangleCount)
                return left;
            var solid = new DMesh3(input);
            foreach (int c in flat)
                foreach (int t in comps.Components[c].Indices)
                    solid.RemoveTriangle(t, false);
            var solidTree = new DMeshAABBTree3(solid, true);
            var tree = new DMeshAABBTree3(input, true);
            int[] componentOf = new int[input.MaxTriangleID];
            for (int k = 0; k < comps.Count; ++k)
                foreach (int t in comps.Components[k].Indices)
                    componentOf[t] = k;
            foreach (int c in flat) {
                int[] tris = comps.Components[c].Indices;
                bool inside = false, outside = false;
                foreach (int v in tris.SelectMany(t => input.GetTriangle(t).array).Distinct()) {
                    double w = solidTree.WindingNumber(input.GetVertex(v));
                    inside |= w > 0.75;
                    outside |= w < 0.25;
                }
                if (!(inside && outside))
                    continue;
                var boundary = new HashSet<int>();
                foreach (int t in tris) {
                    Index3i tv = input.GetTriangle(t), te = input.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k)
                        if (input.IsBoundaryEdge(te[k])) { boundary.Add(tv[k]); boundary.Add(tv[(k + 1) % 3]); }
                }
                int on = 0;
                tree.TriangleFilterF = t => componentOf[t] != c;
                foreach (int v in boundary) {
                    Vector3d p = input.GetVertex(v);
                    double shortest = double.PositiveInfinity;
                    foreach (int w in input.VtxVerticesItr(v)) {
                        double d = p.Distance(input.GetVertex(w));
                        if (d > 0) shortest = Math.Min(shortest, d);
                    }
                    double tol = 0.01 * shortest;
                    if (tol > 0 && tol < double.PositiveInfinity && tree.FindNearestTriangle(p, tol) != DMesh3.InvalidID)
                        ++on;
                }
                tree.TriangleFilterF = null;
                if (2 * on >= boundary.Count)
                    continue;
                foreach (int t in tris)
                    left.Add(t);
            }
            return left;
        }

        static HashSet<int> LeftOut(DMesh3 input)
        {
            DMesh3 r = MeshRobustRepair.WithoutFlatSheets(input);
            return new HashSet<int>(input.TriangleIndices().Where(t => r.IsTriangle(t) == false));
        }

        static void AddSoupTriangle(DMesh3 m, Vector3d a, Vector3d b, Vector3d c)
        {
            m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
        }

        // n tetrahedra of edge about 0.4 without one face each, placed in the ball of radius 1.2: open components with a real capped volume (not
        // flat), 3 boundary edges per 3 triangles, so the solid of the rest is a soup itself (WithoutFlatSheets tests the faces first)
        internal static DMesh3 OpenTetrahedra(int seed, int n)
        {
            var rnd = new Random(1000 + seed);
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) {
                Vector3d o = new Vector3d(rnd.NextDouble() * 2.4 - 1.2, rnd.NextDouble() * 2.4 - 1.2, rnd.NextDouble() * 2.4 - 1.2);
                int a = m.AppendVertex(o), b = m.AppendVertex(o + new Vector3d(0.4, 0.05 * rnd.NextDouble(), 0)),
                    c = m.AppendVertex(o + new Vector3d(0.1 * rnd.NextDouble(), 0.4, 0)), d = m.AppendVertex(o + new Vector3d(0.1, 0.1, 0.4 + 0.1 * rnd.NextDouble()));
                m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d);
            }
            return m;
        }

        /// <summary>
        /// a closed sphere (welded) or, with soupSolid, 150 open tetrahedra, a flat sheet through it, soup triangles that duplicate its faces (faces of a solid), random soup
        /// triangles around and through it, and triangles on a 0.5 grid (positions that share two coordinates), all one-triangle components
        /// </summary>
        internal static DMesh3 Scene(int seed, bool soupSolid, out int faces, out int random, out int grid)
        {
            DMesh3 m = soupSolid ? OpenTetrahedra(seed, 150) : new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 7 }.Generate().MakeDMesh();
            int sphere = m.TriangleCount;
            MeshEditor.Append(m, RobustRepairCrossingSheetsFrameTests.Sheet((u, v) => new Vector3d(0.1, -0.6 + 1.2 * u, -0.6 + 1.2 * v), 3));
            var rnd = new Random(seed);
            faces = 0;
            for (int t = 0; t < sphere; t += 3) {
                Index3i tv = m.GetTriangle(t);
                AddSoupTriangle(m, m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c));
                ++faces;
            }
            Func<Vector3d> pt = () => new Vector3d(rnd.NextDouble() * 3 - 1.5, rnd.NextDouble() * 3 - 1.5, rnd.NextDouble() * 3 - 1.5);
            random = 0;
            for (int i = 0; i < 80; ++i) {
                Vector3d a = pt();
                AddSoupTriangle(m, a, a + 0.9 * (pt() - a).Normalized + new Vector3d(0.2, 0, 0), a + 0.9 * (pt() - a).Normalized + new Vector3d(0, 0.2, 0));
                ++random;
            }
            grid = 0;
            Func<Vector3d> gp = () => new Vector3d(rnd.Next(-3, 4) * 0.5, rnd.Next(-3, 4) * 0.5, rnd.Next(-3, 4) * 0.5);
            for (int i = 0; i < 120; ++i) {
                Vector3d a = gp(), b = gp(), c = gp();
                if ((b - a).Cross(c - a).LengthSquared < 1e-9) continue;
                AddSoupTriangle(m, a, b, c);
                ++grid;
            }
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LeftOutSet_EqualsTheReference_EveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            // (both orders of WithoutFlatSheets: the solid of the rest closed, and a soup)
            foreach (bool soupSolid in new[] { false, true })
                for (int seed = 1; seed <= 4; ++seed) {
                    DMesh3 m = Invariance.Transformed(Scene(seed, soupSolid, out _, out _, out _), s);
                    HashSet<int> expected = ReferenceLeftOut(m);
                    Assert.True(expected.Count > 0, $"{name} soup {soupSolid} seed {seed}: the scene leaves nothing out");
                    Assert.Equal(expected.OrderBy(t => t), LeftOut(m).OrderBy(t => t));
                }
        }

        [Fact]
        public void LeftOutSet_SomeSoupTrianglesStay_AndTheSheetAndCrossingOnesGo()
        {
            // the scene is not trivial: of the flat components some are left out (the sheet, soup triangles through the sphere) and some stay
            // (faces of the sphere, triangles clear of it)
            DMesh3 m = Scene(1, true, out int faces, out _, out _);
            HashSet<int> left = LeftOut(m);
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            int flatTriangles = 0;
            foreach (var c in comps)
                if (MeshRobustRepair.CappedZeroVolume(m, c.Indices))
                    flatTriangles += c.Indices.Length;
            Assert.InRange(left.Count, 2, flatTriangles - faces - 1);
            Assert.Equal(m.TriangleCount - left.Count, MeshRobustRepair.WithoutFlatSheets(m).TriangleCount);
        }

        [Fact]
        public void FacesOfASoupSolid_AreNotQueriedForTheirWindingNumber()
        {
            // the solid is a soup (open tetrahedra) and next to it copies of all its faces, each a flat component and a face of the solid: none
            // needs a winding number (before, one per distinct position of each: 0.6 ms per query on a 167,000-triangle soup solid)
            DMesh3 m = OpenTetrahedra(1, 150);
            int solid = m.TriangleCount;
            for (int t = 0; t < solid; ++t) {
                Index3i tv = m.GetTriangle(t);
                AddSoupTriangle(m, m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c));
            }
            MeshRobustRepair.WindingQueriesOfFlatSheets = 0;
            DMesh3 r = MeshRobustRepair.WithoutFlatSheets(m);
            Assert.Equal(0, MeshRobustRepair.WindingQueriesOfFlatSheets);
            Assert.Equal(2 * solid, r.TriangleCount);
        }

        [Fact]
        public void EachPositionIsQueriedOnce_ForTheSoupTrianglesThatShareIt()
        {
            // 7 triangles far from a soup solid that meet at one point (a third of their boundary vertices on another component: not faces of
            // a solid): a flat component each, a winding number per distinct position, 1 + 14, not 7 * 3
            DMesh3 m = OpenTetrahedra(1, 150);
            var apex = new Vector3d(3, 0, 0);
            for (int i = 0; i < 7; ++i) {
                double a = i * 0.8;
                AddSoupTriangle(m, apex, apex + new Vector3d(0.5, Math.Cos(a), Math.Sin(a)), apex + new Vector3d(0.6, Math.Cos(a + 0.4), Math.Sin(a + 0.4)));
            }
            MeshRobustRepair.WindingQueriesOfFlatSheets = 0;
            Assert.Equal(m.TriangleCount, MeshRobustRepair.WithoutFlatSheets(m).TriangleCount);
            Assert.Equal(15, MeshRobustRepair.WindingQueriesOfFlatSheets);
        }

        [Fact]
        public void ClosedSolid_KeepsTheOldOrder_CrossingFirst()
        {
            // a closed solid has a cheap winding number: the faces of it are not spared the query (nor is a tree over the input built for
            // them; the test of the order is the count: a far triangle is queried at its 3 positions, a face copy of the sphere at 3 too)
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 5 }.Generate().MakeDMesh();
            Index3i tv = m.GetTriangle(0);
            AddSoupTriangle(m, m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c));
            MeshRobustRepair.WindingQueriesOfFlatSheets = 0;
            Assert.Equal(m.TriangleCount, MeshRobustRepair.WithoutFlatSheets(m).TriangleCount);
            Assert.Equal(3, MeshRobustRepair.WindingQueriesOfFlatSheets);
        }
    }
}
