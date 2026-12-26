using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Leaving out covered cut lines (docs/internal/design/MITERED_COVERED_CUT_LINES.md) on parts that are not boxes: L, U, T, tetrahedra, pyramids with a flat inner vertex and dented
    /// boxes that touch and overlap, turned and far from the origin; and the inputs of the exact review of #3238 that gave a wrong solid.
    /// </summary>
    public class CoveredCutLinesRandomTests
    {
        static readonly Vector3d Far = new Vector3d(1e6 / 3, -1e6 / 7, 1e5 / 9);

        // "x,y,z;..." and "a-b-c ..."
        static void Append(DMesh3 m, string vertices, string triangles, double scale = 1, Vector3d shift = default)
        {
            int first = m.MaxVertexID;
            foreach (string v in vertices.Split(';')) {
                double[] c = v.Split(',').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
                m.AppendVertex(new Vector3d(c[0], c[1], c[2]) * scale + shift);
            }
            foreach (string t in triangles.Split(' ')) {
                int[] c = t.Split('-').Select(s => int.Parse(s, CultureInfo.InvariantCulture)).ToArray();
                m.AppendTriangle(first + c[0], first + c[1], first + c[2]);
            }
        }

        static void AppendBox(DMesh3 m, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            Append(m, FormattableString.Invariant($"{x0},{y0},{z0};{x1},{y0},{z0};{x0},{y1},{z0};{x1},{y1},{z0};{x0},{y0},{z1};{x1},{y0},{z1};{x0},{y1},{z1};{x1},{y1},{z1}"),
                "0-2-3 0-3-1 4-5-7 4-7-6 0-1-5 0-5-4 2-6-7 2-7-3 0-4-6 0-6-2 1-3-7 1-7-5");
        }

        // the union of the covers (solid null) or solid minus the covers
        static ExactMeshBoolean Run(DMesh3 solid, DMesh3 covers, bool leaveOut, bool facets = true, int cells = 8)
        {
            var op = solid == null ? new ExactMeshBoolean(covers, new DMesh3(), ExactMeshBoolean.Operations.Union)
                : new ExactMeshBoolean(solid, covers, ExactMeshBoolean.Operations.Difference);
            op.CoverMesh = leaveOut ? covers : null;
            op.CoverFacets = facets;
            op.CoverCellDepth = cells;
            op.StrictRounding = true;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(leaveOut, op.UsedCovers);
            Assert.Equal(leaveOut && facets, op.Arrangement.UsedCoverFacets);
            return op;
        }

        // the same solid with and without the covers, for facets and cells on and off. volume: the known one (else NaN)
        static void AssertSameSolid(DMesh3 solid, DMesh3 covers, double volume, string what)
        {
            DMesh3 all = Run(solid, covers, false).Result;
            // (parts that touch in an edge or in a corner: also with all lines the result can touch itself there)
            string clean = MeshRobustRepair.NotCleanReason(all);
            Vector3d origin = covers.CachedBounds.Center;
            double expected = Volume(all, origin);
            if (!double.IsNaN(volume))
                Assert.Equal(volume, expected, 9);
            long leftOut = 0;
            foreach (var (facets, cells) in new[] { (true, 8), (false, 8), (true, 0) }) {
                ExactMeshBoolean op = Run(solid, covers, true, facets, cells);
                DMesh3 r = op.Result;
                leftOut += op.Arrangement.CoverLinesDropped + op.Arrangement.CoverLinesCut + op.Arrangement.CoverCellPairsDropped;
                Assert.True(MeshRobustRepair.NotCleanReason(r) is string reason && (reason == "" || reason == clean), $"{what} facets {facets} cells {cells}: {MeshRobustRepair.NotCleanReason(r)}");
                Assert.True(Math.Abs(Volume(r, origin) - expected) <= 1e-6 * expected, $"{what} facets {facets} cells {cells}: volume {Volume(r, origin):R}, not {expected:R}");
            }
            Assert.True(leftOut > 0, what + ": nothing was left out");
        }

        static double Volume(DMesh3 m, Vector3d origin)
        {
            return m.Triangles().Sum(t => (m.GetVertex(t.a) - origin).Dot((m.GetVertex(t.b) - origin).Cross(m.GetVertex(t.c) - origin))) / 6;
        }

        // ---------------------------------------------------------------- the inputs of the review

        // an edge in the common plane of two boxes lies on the side face of a later box: the line and the points on it must be judged alike, else one of its two copies is
        // cut at (4, 2, 1) and the other is not
        [Fact]
        public void Union_NineBoxes_EveryCopyOfAnEdgeIsCutAlike()
        {
            var m = new DMesh3();
            foreach (int[] b in new[] { new[] { 2, 2, 1, 5, 5 }, new[] { 3, 0, 1, 5, 3 }, new[] { 2, 2, 1, 5, 5 }, new[] { 2, 3, 0, 4, 4 }, new[] { 1, 1, 1, 2, 2 }, new[] { 2, 1, 1, 4, 3 },
                new[] { 3, 1, 0, 5, 2 }, new[] { 3, 3, 0, 4, 6 }, new[] { 1, 2, 1, 3, 5 } })
                AppendBox(m, b[0], b[1], b[2], b[3], b[4], 3);
            AssertSameSolid(null, m, 44, "nine boxes");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Run(null, m, true).Result));
        }

        // the centre of a piece is on a line that was left out, in a slanted face of a tetrahedron: the ray of the piece must leave to the side of that face on which the piece is
        [Fact]
        public void Union_PieceCentreInASlantedFace_TheRightPieceIsKept()
        {
            var m = new DMesh3();
            Append(m, "0,1,2;0,3,4;0,3,2;1,3,2;1,1,2;0,1,4;1,1,4;1,3,4;1,2,3", "0-1-2 0-2-3 0-3-4 5-0-4 5-4-6 1-5-6 1-6-7 7-6-8 3-7-8 6-4-8 4-3-8 2-7-3 2-1-7 0-5-1");
            AppendBox(m, 1, 1, 0, 3, 3, 4);
            Append(m, "1,1,1;1,1,4;1,2,1;2,1,1", "0-1-2 2-3-0 1-3-2 0-3-1");
            AssertSameSolid(null, m, 20, "slanted face");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Run(null, m, true).Result));
        }

        // far from the origin equal planes can have two keys: the rim of a facet must stay closed
        [Fact]
        public void Difference_FarFromTheOrigin_TheRimOfAFacetIsClosed()
        {
            const string U = "0-1-2 0-2-3 1-4-5 1-5-2 4-6-7 4-7-5 6-8-9 6-9-7 8-10-11 8-11-9 10-12-13 10-13-11 12-14-15 12-15-13 14-0-3 14-3-15 0-8-1 3-2-9 0-10-8 3-9-11 1-6-4 2-5-7 1-8-6 2-7-9 0-12-10 3-11-13 0-14-12 3-13-15";
            DMesh3 s = new DMesh3(), c = new DMesh3();
            Append(s, "1,1,1;1,1,3;1,3,3;1,3,1;3,1,1;3,1,3;3,3,3;0,2,4;2,2,4;2,2,5;3,4,5;2,2,2;3,3,1",
                "0-1-2 0-3-4 0-4-5 0-2-3 0-5-1 1-5-6 1-6-2 7-8-9 7-9-10 7-10-8 3-11-12 3-2-11 3-12-4 4-12-5 11-2-6 11-6-12 5-12-6 8-10-9", 0.1, Far);
            Append(c, "6,6,1;6,6,5;6,5,5;6,5,1;3,6,5;3,5,5;3,6,4;3,5,4;5,6,4;5,5,4;5,6,2;5,5,2;3,6,2;3,5,2;3,6,1;3,5,1", U, 0.1, Far);
            Append(c, "1,6,0;1,6,4;2,6,4;2,6,0;1,3,4;2,3,4;1,3,3;2,3,3;1,5,3;2,5,3;1,5,1;2,5,1;1,3,1;2,3,1;1,3,0;2,3,0", U, 0.1, Far);
            Append(c, "1,2,2;2,2,2;2,2,5;1,2,5;2,5,2;2,5,5;1,5,2;1,5,5", "0-1-2 0-2-3 1-4-5 1-5-2 4-6-7 4-7-5 6-0-3 6-3-7 0-4-1 3-2-5 0-6-4 3-5-7", 0.1, Far);
            AssertSameSolid(s, c, double.NaN, "two keys");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Run(s, c, true).Result));
        }

        // the second review: a ray must be judged by every triangle whose plane has the centroid, not only by some
        [Fact]
        public void Difference_TwoPartsMinusTen_EveryPlaneThroughTheCentreCounts()
        {
            const string Tet = "0-1-2 0-3-1 1-3-2 2-3-0", Pyramid = "1-0-4 0-1-5 2-1-4 1-2-5 3-2-4 2-3-5 0-3-4 3-0-5";
            DMesh3 s = new DMesh3(), c = new DMesh3();
            Append(s, "0,1,0;1,1,0;1,4,0;0,4,0;0,1,3;1,1,3;1,4,3;0,4,3", "0-1-5 0-5-4 1-2-5 2-6-5 2-3-6 3-7-6 3-0-4 3-4-7 3-1-0 7-4-5 3-2-1 7-5-6");
            Append(s, "3,1,3;1,2,2;1,1,3;4,0,1", Tet);
            Append(c, "2,3,2;1,1,3;3,3,3;0,0,0", Tet);
            Append(c, "0,0,0;1,1,3;0,2,0;3,1,0", Tet);
            Append(c, "1,1,3;1,4,0;0,0,0;4,0,1", Tet);
            Append(c, "-1,0,0;-1,2,0;-1,2,2;-1,0,2;-1,1,1;2,1,1", Pyramid);
            Append(c, "0,2,1;2,2,1;2,4,1;0,4,1;0,2,3;2,2,3;2,4,3;0,4,3", "0-1-5 0-5-4 1-2-5 2-6-5 2-3-7 2-7-6 3-0-4 3-4-7 0-2-1 4-5-6 0-3-2 4-6-7");
            Append(c, "-1,3,0;1,3,0;1,5,0;-1,5,0;0,4,0;0,4,3", Pyramid);
            Append(c, "1,0,0;3,0,0;3,2,0;1,2,0;2,1,0;2,1,1", Pyramid);
            Append(c, "1,3,2;1,1,0;1,0,3;4,0,0", Tet);
            Append(c, "0,3,1;1,3,1;1,5,1;0,5,1;0,3,3;1,3,3;1,5,3;0,5,3", "0-1-4 1-5-4 1-2-6 1-6-5 2-3-7 2-7-6 3-0-4 3-4-7 3-1-0 7-4-5 3-2-1 7-5-6");
            Append(c, "3,3,2;2,3,2;0,2,0;2,4,0", Tet);
            AssertSameSolid(s, c, double.NaN, "ten covers");
        }

        // a cover with a triangle without an area (a vertex on an edge) has no plane there
        [Fact]
        public void Difference_CoverWithADegenerateTriangle_SameSolid()
        {
            DMesh3 s = new DMesh3(), c = new DMesh3();
            AppendBox(s, 0, 0, 0, 4, 4, 4);
            AppendBox(c, 1, 1, 1, 3, 3, 5);
            // (vertex 8 on the edge 0-1 of the box, only in one of its two triangles)
            Append(c, "0,1.5,2;2,1.5,2;0,2.5,2;2,2.5,2;0,1.5,6;2,1.5,6;0,2.5,6;2,2.5,6;1,1.5,2", "0-2-3 0-3-1 4-5-7 4-7-6 0-8-5 8-1-5 0-1-8 0-5-4 2-6-7 2-7-3 0-4-6 0-6-2 1-3-7 1-7-5");
            AssertSameSolid(s, c, 64 - 12 - 2, "degenerate cover triangle");
        }

        // the caches of the threads belong to one Compute, not to one arrangement
        [Fact]
        public void Arrangement_ComputeTwice_WithOtherCovers()
        {
            bool serial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                DMesh3 a = new DMesh3(), b = new DMesh3();
                AppendBox(a, 0, 0, 0, 2, 2, 2); AppendBox(a, 1, 1, 1, 3, 3, 3);
                AppendBox(b, 0, 0, 0, 3, 3, 3); AppendBox(b, 1, 2, 1, 2, 5, 2); AppendBox(b, 0, 1, 2, 2, 2, 5);
                var used = new ExactMeshArrangement(new List<DMesh3> { a }) { CoverMesh = a, SelfIntersections = true };
                used.Compute();
                used.Meshes[0] = b;
                used.CoverMesh = b;
                used.Compute();
                var fresh = new ExactMeshArrangement(new List<DMesh3> { b }) { CoverMesh = b, SelfIntersections = true };
                fresh.Compute();
                Assert.Equal(fresh.Output.Count, used.Output.Count);
            } finally { gParallel.SerialOnThisThread = serial; }
        }

        // the rule for outer planes needs the triangles in the order of the components; where the covers come in another order it is off, and the solid is the same
        [Fact]
        public void Union_CoversInAnotherOrder_WithoutTheOuterPlanes()
        {
            DMesh3 m = new DMesh3(), reversed = new DMesh3();
            var boxes = new[] { new[] { 0, 0, 0, 3, 3, 3 }, new[] { 1, 1, 0, 4, 4, 3 }, new[] { 2, 0, 1, 5, 2, 3 } };
            foreach (int[] b in boxes) AppendBox(m, b[0], b[1], b[2], b[3], b[4], b[5]);
            foreach (int[] b in Enumerable.Reverse(boxes)) AppendBox(reversed, b[0], b[1], b[2], b[3], b[4], b[5]);
            foreach (DMesh3 covers in new[] { m, reversed }) {
                var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = covers };
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(covers == m, op.Arrangement.UsedCoverFacets);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                Assert.Equal(48.0, Volume(op.Result, Vector3d.Zero), 9);
            }
        }

        // ---------------------------------------------------------------- random parts

        static readonly int[] Quad = { 0, 1, 2, 0, 2, 3 }, OtherQuad = { 0, 1, 3, 1, 2, 3 };
        static Vector2d V(double x, double y) { return new Vector2d(x, y); }

        static void AppendPrism(DMesh3 m, Func<Vector3d, Vector3d> place, double height, Vector2d[] polygon, int[] triangles)
        {
            int first = m.MaxVertexID, n = polygon.Length;
            foreach (double z in new[] { 0, height })
                foreach (Vector2d v in polygon)
                    m.AppendVertex(place(new Vector3d(v.x, v.y, z)));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(first + i, first + j, first + n + j);
                m.AppendTriangle(first + i, first + n + j, first + n + i);
            }
            for (int i = 0; i < triangles.Length; i += 3) {
                m.AppendTriangle(first + triangles[i], first + triangles[i + 2], first + triangles[i + 1]);
                m.AppendTriangle(first + n + triangles[i], first + n + triangles[i + 1], first + n + triangles[i + 2]);
            }
        }

        static void AppendTetrahedron(DMesh3 m, Func<Vector3d, Vector3d> place, Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if ((b - a).Cross(c - a).Dot(d - a) > 0) { Vector3d t = b; b = c; c = t; }
            int k = m.MaxVertexID;
            foreach (Vector3d v in new[] { a, b, c, d })
                m.AppendVertex(place(v));
            m.AppendTriangle(k, k + 1, k + 2); m.AppendTriangle(k, k + 3, k + 1); m.AppendTriangle(k + 1, k + 3, k + 2); m.AppendTriangle(k + 2, k + 3, k);
        }

        static Vector3d Corner(Random r) { return new Vector3d(r.Next(4), r.Next(4), r.Next(4)); }

        // one closed part on the integer grid
        static void AppendPart(DMesh3 m, Random r, Func<Vector3d, Vector3d> frame, double thin)
        {
            int turns = r.Next(6);
            bool turned = r.Next(2) == 0;
            var at = new Vector3d(r.Next(3), r.Next(3), r.Next(3));
            Func<Vector3d, Vector3d> place = (v) => {
                if (turned) v = new Vector3d(4 - v.y, v.x, v.z);
                for (int k = 0; k < turns % 3; ++k) v = new Vector3d(v.y, v.z, v.x);
                if (turns >= 3) v = new Vector3d(v.y, 4 - v.x, v.z);
                return frame(v + at);
            };
            double h = 1 + r.Next(3), height = thin > 0 && r.Next(3) == 0 ? thin : h;
            int a = 1 + r.Next(3), b = 1 + r.Next(3);
            switch (r.Next(9)) {
                case 0:
                case 1:
                    AppendPrism(m, place, height, new[] { V(0, 0), V(a, 0), V(a, b), V(0, b) }, r.Next(2) == 0 ? Quad : OtherQuad);
                    break;
                case 2:         // L
                    double p = 1 + r.Next(2), q = 1 + r.Next(2);
                    AppendPrism(m, place, height, new[] { V(0, 0), V(p + a, 0), V(p + a, q), V(p, q), V(p, q + b), V(0, q + b) }, new[] { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5 });
                    break;
                case 3:         // U: no kernel
                    AppendPrism(m, place, height, new[] { V(0, 0), V(4, 0), V(4, 3), V(3, 3), V(3, 1), V(1, 1), V(1, 3), V(0, 3) }, new[] { 0, 1, 4, 0, 4, 5, 1, 2, 3, 1, 3, 4, 0, 5, 6, 0, 6, 7 });
                    break;
                case 4:         // T
                    AppendPrism(m, place, height, new[] { V(0, 0), V(1, 0), V(3, 0), V(3, 1), V(2, 1), V(2, 3), V(1, 3), V(1, 1), V(0, 1) },
                        new[] { 0, 1, 7, 0, 7, 8, 1, 2, 3, 1, 3, 4, 1, 4, 7, 7, 4, 5, 7, 5, 6 });
                    break;
                case 5:
                    AppendTetrahedron(m, place, Vector3d.Zero, new Vector3d(a, 0, 0), new Vector3d(0, b, 0), new Vector3d(0, 0, h));
                    break;
                case 6:
                    Vector3d c0, c1, c2, c3;
                    do { c0 = Corner(r); c1 = Corner(r); c2 = Corner(r); c3 = Corner(r); } while (Math.Abs((c1 - c0).Cross(c2 - c0).Dot(c3 - c0)) < 0.5);
                    AppendTetrahedron(m, place, c0, c1, c2, c3);
                    break;
                case 7: {       // a pyramid whose base has an inner vertex
                    int k = m.MaxVertexID;
                    foreach (var v in new[] { V(0, 0), V(2, 0), V(2, 2), V(0, 2), V(1, 1) })
                        m.AppendVertex(place(new Vector3d(v.x, v.y, 0)));
                    m.AppendVertex(place(new Vector3d(1, 1, h)));
                    for (int i = 0; i < 4; ++i) {
                        int j = (i + 1) % 4;
                        m.AppendTriangle(k + j, k + i, k + 4);
                        m.AppendTriangle(k + i, k + j, k + 5);
                    }
                    break;
                }
                default: {      // a box whose top has an inner vertex, often pushed in
                    int k = m.MaxVertexID;
                    double dent = r.Next(2) == 0 ? h : Math.Max(h - 1, 0.5);
                    foreach (double z in new[] { 0, h })
                        foreach (var v in new[] { V(0, 0), V(2, 0), V(2, 2), V(0, 2) })
                            m.AppendVertex(place(new Vector3d(v.x, v.y, z)));
                    m.AppendVertex(place(new Vector3d(1, 1, dent)));
                    m.AppendTriangle(k, k + 2, k + 1);
                    m.AppendTriangle(k, k + 3, k + 2);
                    for (int i = 0; i < 4; ++i) {
                        int j = (i + 1) % 4;
                        m.AppendTriangle(k + i, k + j, k + 4 + j); m.AppendTriangle(k + i, k + 4 + j, k + 4 + i); m.AppendTriangle(k + 4 + i, k + 4 + j, k + 8);
                    }
                    break;
                }
            }
        }

        // 9 to 16 parts in one of six frames: the grid, turned, turned and at 6e6, tenths far from the origin, some parts 2^-10 thin, some 1e-7 thin and turned.
        // One seed in three: two parts minus the others
        static void RandomCase(int seed, out DMesh3 solid, out DMesh3 covers)
        {
            var r = new Random(seed);
            Func<Vector3d, Vector3d> frame = (v) => v;
            double thin = 0;
            Quaterniond q;
            switch (seed % 6) {
                case 1: q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37 + seed); frame = (v) => q * v; break;
                case 2: q = new Quaterniond(new Vector3d(r.NextDouble() + 0.1, r.NextDouble(), r.NextDouble()).Normalized, 360 * r.NextDouble()); frame = (v) => q * v + new Vector3d(632000.5, 5712000.25, 300); break;
                case 3: frame = (v) => v * 0.1 + Far; break;
                case 4: thin = 1.0 / 1024; break;
                case 5: q = new Quaterniond(new Vector3d(1, -1, 0.5).Normalized, 11.0); frame = (v) => q * v; thin = 1e-7; break;
            }
            int count = 9 + r.Next(8);
            covers = new DMesh3();
            for (int i = 0; i < count; ++i)
                AppendPart(covers, r, frame, thin);
            solid = null;
            if (seed / 6 % 3 == 0) {
                var two = new DMesh3();
                AppendPart(two, r, frame, 0); AppendPart(two, r, frame, 0);
                var union = new ExactMeshBoolean(two, new DMesh3(), ExactMeshBoolean.Operations.Union);
                Assert.True(union.Compute(), union.Error);
                solid = union.Result;
            }
        }

        // The seeds of 10,000 on which an earlier version, or one with a rule removed, gave another solid
        [Theory]
        [InlineData(new[] { 10005, 10248, 10350, 10434, 11139 })]
        [InlineData(new[] { 11595, 30129, 30357, 30424 })]
        [InlineData(new[] { 30027, 30309, 30351, 30405 })]
        [InlineData(new[] { 30280, 30582, 30612, 30618 })]
        [InlineData(new[] { 10216, 10750, 10962 })]
        public void RandomParts_SameSolidAsWithAllLines(int[] seeds)
        {
            foreach (int seed in seeds) {
                RandomCase(seed, out DMesh3 solid, out DMesh3 covers);
                AssertSameSolid(solid, covers, double.NaN, "seed " + seed);
            }
        }
    }
}
