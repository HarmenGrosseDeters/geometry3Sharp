using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using QuadJudging;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> tools/QuadJudge: the judge of quad remeshing results (#2535) on shapes with a known answer. </summary>
    public class QuadJudgeTests
    {
        /// <summary> the closed box with the grid lines xs, ys, zs as quads; map moves the vertices </summary>
        static DPolyMesh Box(double[] xs, double[] ys, double[] zs, Func<Vector3d, Vector3d> map = null)
        {
            var m = new DPolyMesh();
            var ids = new Dictionary<(int, int, int), int>();
            int V(int i, int j, int k)
            {
                if (!ids.TryGetValue((i, j, k), out int id)) {
                    var p = new Vector3d(xs[i], ys[j], zs[k]);
                    ids[(i, j, k)] = id = m.AppendVertex(map == null ? p : map(p));
                }
                return id;
            }
            int nx = xs.Length - 1, ny = ys.Length - 1, nz = zs.Length - 1;
            void Q(int a, int b, int c, int d) => m.AppendFace(new[] { a, b, c, d }, 0);
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) {
                Q(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0));
                Q(V(i, j, nz), V(i + 1, j, nz), V(i + 1, j + 1, nz), V(i, j + 1, nz));
            }
            for (int i = 0; i < nx; ++i) for (int k = 0; k < nz; ++k) {
                Q(V(i, 0, k), V(i + 1, 0, k), V(i + 1, 0, k + 1), V(i, 0, k + 1));
                Q(V(i, ny, k), V(i, ny, k + 1), V(i + 1, ny, k + 1), V(i + 1, ny, k));
            }
            for (int j = 0; j < ny; ++j) for (int k = 0; k < nz; ++k) {
                Q(V(0, j, k), V(0, j, k + 1), V(0, j + 1, k + 1), V(0, j + 1, k));
                Q(V(nx, j, k), V(nx, j + 1, k), V(nx, j + 1, k + 1), V(nx, j, k + 1));
            }
            return m;
        }

        static double[] Line(int n, double length) => Enumerable.Range(0, n + 1).Select(i => i * length / n).ToArray();

        static QuadJudge Judge(DMesh3 input, DPolyMesh result, double edge = 1)
        {
            var j = new QuadJudge();
            j.Compute(input, result, edge);
            return j;
        }

        /// <summary> the flagged faces with their corners, for the message of a failing test </summary>
        static string Tell(DPolyMesh m, QuadJudge j)
        {
            string List(string name, HashSet<int> ids) => ids.Count == 0 ? "" : name + " " + string.Join("; ", ids.Take(4).Select(f => string.Join(" ", m.GetFace(f).Select(v => { Vector3d p = m.GetVertex(v); return "(" + p.x.ToString("F3") + "," + p.y.ToString("F3") + "," + p.z.ToString("F3") + ")"; })))) + " | ";
            return List("crossed", j.CrossedFaceIds) + List("against", j.AgainstInputIds) + List("layered", j.LayeredIds) + "h " + j.Hausdorff;
        }

        static DMesh3 Plate(double thickness) => Box(Line(5, 10), Line(5, 10), Line(1, thickness)).ToDMesh3(out _);

        const double Thin = 0.2;

        /// <summary> a pleat: the grid lines 5, 6 of x swap places in the middle of the top side, so one column of its quads faces down </summary>
        static Vector3d Pleat(Vector3d p, double top)
        {
            if (p.z < top - 1e-9 || p.y < 2.5 || p.y > 7.5) return p;
            if (p.x == 5) return new Vector3d(5.8, p.y, p.z);
            if (p.x == 6) return new Vector3d(5.2, p.y, p.z);
            return p;
        }

        [Fact]
        public void ThinPlate_ResultOffByMoreThanHalfTheThickness_IsClean()
        {
            // the top of the result is nearer to the bottom of the input: the nearest triangle test of the first judge flags every top face away from the rim
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => p.z > 0 && p.x > 0 && p.x < 10 && p.y > 0 && p.y < 10 ? p - 0.75 * Thin * Vector3d.AxisZ : p);
            QuadJudge j = Judge(Plate(Thin), r);
            Assert.True(j.AgainstNearest > 50, "nearest " + j.AgainstNearest);
            Assert.Equal(0, j.FoldedFaces);
            Assert.Equal(0, j.ConcaveQuads);
            Assert.True(j.Clean);
        }

        /// <summary> the thin plate as two sheets that share their outline (no rim faces); reverse: every face turned over </summary>
        static DPolyMesh Rimless(bool reverse)
        {
            var m = new DPolyMesh(); int n = 10;
            var top = new int[n + 1, n + 1]; var bottom = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i) for (int k = 0; k <= n; ++k) {
                bool rim = i == 0 || k == 0 || i == n || k == n;
                top[i, k] = m.AppendVertex(i, k, rim ? Thin / 2 : Thin);
                bottom[i, k] = rim ? top[i, k] : m.AppendVertex(i, k, 0);
            }
            void Q(params int[] q) { if (reverse) Array.Reverse(q); m.AppendFace(q, 0); }
            for (int i = 0; i < n; ++i) for (int k = 0; k < n; ++k) {
                Q(top[i, k], top[i + 1, k], top[i + 1, k + 1], top[i, k + 1]);
                Q(bottom[i, k], bottom[i, k + 1], bottom[i + 1, k + 1], bottom[i + 1, k]);
            }
            return m;
        }

        [Fact]
        public void ThinPlate_WithoutRimFaces_IsClean_ButNotInsideOut()
        {
            // a dihedral of about 180 degrees along the rim that is no fold
            QuadJudge j = Judge(Plate(Thin), Rimless(false));
            Assert.Equal(0, j.FoldedFaces);
            Assert.True(j.OrientationOk && j.Clean);
            QuadJudge r = Judge(Plate(Thin), Rimless(true));   // each side faces as the other side of the input does, so no face test sees it
            Assert.False(r.OrientationOk);
            Assert.False(r.Clean);
        }

        [Fact]
        public void ThinPlate_TopPushedThroughTheBottom_ShowsAsSelfIntersections()
        {
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => p.z > 0 && p.x > 0 && p.x < 10 && p.y > 0 && p.y < 10 ? new Vector3d(p.x, p.y, -0.3) : p);
            QuadJudge j = Judge(Plate(Thin), r);
            Assert.True(j.SelfIntersections > 0);   // no fold; the report gives this count next to Clean
        }

        [Theory]
        [InlineData(4.27)]
        [InlineData(4.69)]
        [InlineData(4.31)]
        public void ThinPlate_OneGridLineOfTheBottomMoved_IsClean(double x)
        {
            Assert.True(Judge(Plate(Thin), Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => p.z == 0 && p.x == 4 && p.y > 0 && p.y < 10 ? new Vector3d(x, p.y, 0) : p)).Clean);
        }

        [Fact]
        public void ALineThroughSharedEdges_MeetsOneSheet()
        {
            // the sample point of the top triangles is (0.31830988, 0.26794919, 0.41374093) of the corners: grid lines of the bottom put exactly there
            foreach (double w in new[] { 0.31830988, 0.26794919, 0.41374093, 1 - 0.31830988, 1 - 0.26794919, 1 - 0.41374093 })
                Assert.Equal(0, Judge(Plate(Thin), Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => p.z == 0 && p.x == 4 && p.y > 0 && p.y < 10 ? new Vector3d(4 + w, p.y, 0) : p)).LayeredTriangles);
        }

        /// <summary> steep pleats of the review of PR 3241: sheets more than half an edge apart, and sheets oblique to the input </summary>
        [Theory]
        [InlineData(3, .2, 4.29, .22, 3.91, .69, 5.60, .93, 7.95, .38, 8, .2)]
        [InlineData(3, .2, 3.59, 1.03, 7, .56, 6.75, .43, 7.95, .26, 8, .2)]
        public void ThinPlate_SteepPleat_IsFound(double x0, double z0, double x1, double z1, double x2, double z2, double x3, double z3, double x4, double z4, double x5, double z5)
        {
            double[] xz = { x0, z0, x1, z1, x2, z2, x3, z3, x4, z4, x5, z5 };
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => p.z > 0 && p.y > 0 && p.y < 10 && p.x >= 3 && p.x <= 8 ? new Vector3d(xz[2 * (int)p.x - 6], p.y, xz[2 * (int)p.x - 5]) : p);
            QuadJudge j = Judge(Plate(Thin), r);
            Assert.True(j.LayeredTriangles > 0, "crossed " + j.CrossedFaces);
        }

        [Fact]
        public void MixedFaces_OnASphere_AreClean()
        {
            // triangles, quads and pentagons, on an input 8 times finer and 2 times coarser
            foreach (int n in new[] { 64, 4 }) {
                DMesh3 input = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh();
                DMesh3 coarse = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
                var m = new DPolyMesh();
                foreach (int v in coarse.VertexIndices()) m.AppendVertex(coarse.GetVertex(v));
                var done = new HashSet<int>();
                foreach (int t in coarse.TriangleIndices()) {
                    if (!done.Add(t)) continue;
                    var ring = coarse.GetTriangle(t).array.ToList();
                    int want = 3 + t % 3;
                    for (bool grown = true; grown && ring.Count < want; ) {
                        grown = false;
                        for (int k = 0; k < ring.Count && !grown; ++k) {
                            int e = coarse.FindEdge(ring[k], ring[(k + 1) % ring.Count]);
                            Index2i et = coarse.GetEdgeT(e);
                            int o = done.Contains(et.a) ? et.b : et.a;
                            if (done.Contains(o)) continue;
                            Index3i ot = coarse.GetTriangle(o);
                            int apex = ot.array.First(v => v != ring[k] && v != ring[(k + 1) % ring.Count]);
                            if (ring.Contains(apex)) continue;
                            ring.Insert(k + 1, apex); done.Add(o); grown = true;
                        }
                    }
                    m.AppendFace(ring.ToArray(), 0);
                }
                QuadJudge j = Judge(input, m, 0.25);
                Assert.True(j.Metrics.Triangles > 0 && j.Metrics.Quads > 0 && j.Metrics.Pentagons > 0);
                Assert.True(j.Clean, n + ": " + Tell(m, j) + " h " + j.Hausdorff);
            }
        }

        [Fact]
        public void TwoVeryThinSheets_CloseTogether_AreClean()
        {
            // plates 0.02 edges thick with a gap of 0.03: a line meets two sheets of the input within 0.1 edges, and so does the result
            DPolyMesh both = Box(Line(10, 10), Line(10, 10), Line(1, 0.02));
            DPolyMesh second = Box(Line(10, 10), Line(10, 10), Line(1, 0.02), p => p + 0.05 * Vector3d.AxisZ);
            int n = both.VertexCount;
            for (int v = 0; v < second.VertexCount; ++v) both.AppendVertex(second.GetVertex(v));
            for (int f = 0; f < second.FaceCount; ++f) both.AppendFace(second.GetFace(f).Select(v => v + n).ToArray(), 0);
            QuadJudge j = Judge(both.ToDMesh3(out _), both);
            Assert.Equal(0, j.FoldedFaces);
            Assert.True(j.Clean);
        }

        [Theory]
        [InlineData(Thin)]
        [InlineData(4.0)]
        public void Pleat_IsFound(double thickness)
        {
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(thickness > 1 ? 4 : 1, thickness), p => Pleat(p, thickness));
            QuadJudge j = Judge(Plate(thickness), r);
            Assert.True(j.TriClosed && j.TopologyOk && j.Hausdorff < 0.1, "distance and topology do not see it: " + j.Hausdorff);
            Assert.True(j.LayeredWithoutTurn < j.LayeredIds.Count);
            Assert.True(j.LayeredTriangles >= 8, "layers " + j.LayeredTriangles);   // the column of 4 quads between the full pleat's rows, both triangles
            if (thickness > 1) Assert.True(j.AgainstInput >= 4, "against " + j.AgainstInput);
            else Assert.Equal(0, j.AgainstInput);   // on the thin plate the other side faces the same way: only the layers tell
            Assert.False(j.Clean);
        }

        [Fact]
        public void CrossedQuad_IsFound_AndADartIsNot_WhateverTheFirstVertex()
        {
            var bow = new[] { new Vector2d(0, 0), new Vector2d(1, 0.9), new Vector2d(1, 0), new Vector2d(0, 1.4) };
            var dart = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0.3, 0.3), new Vector2d(0, 1) };
            foreach (int s in new[] { 0, 1, 2, 3 }) foreach (bool reverse in new[] { false, true }) {
                Assert.Equal((1, 0), Count(bow, s, reverse));
                Assert.Equal((0, 1), Count(dart, s, reverse));
            }
            (int, int) Count(Vector2d[] q, int shift, bool reverse)
            {
                var m = new DPolyMesh();
                foreach (Vector2d v in q) m.AppendVertex(v.x, v.y, 0);
                int[] f = Enumerable.Range(0, 4).Select(i => (i + shift) % 4).ToArray();
                if (reverse) Array.Reverse(f);
                m.AppendFace(f, 0);
                QuadJudge j = Judge(Plate(4), m);
                return (j.CrossedFaces, j.ConcaveQuads);
            }
        }

        [Fact]
        public void QuadAcrossASharpEdge_IsNotFolded()
        {
            // bent by 120 degrees along its diagonal: far from planar, but its projection along its own normal is simple
            var m = new DPolyMesh();
            double c = Math.Cos(Math.PI / 6), s = Math.Sin(Math.PI / 6);
            m.AppendVertex(0, -1, 0); m.AppendVertex(s, 0, -c); m.AppendVertex(0, 1, 0); m.AppendVertex(-s, 0, -c);
            m.AppendFace(new[] { 0, 1, 2, 3 }, 0);
            Assert.Equal(0, Judge(Plate(4), m).CrossedFaces);
        }

        [Fact]
        public void NarrowPleat_IsFound()
        {
            // the flipped column is 0.1 wide: only the lines through its own triangles meet all three sheets
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(4, 4), p => p.z == 4 && p.y >= 2.5 && p.y <= 7.5 && (p.x == 5 || p.x == 6) ? new Vector3d(p.x == 5 ? 5.55 : 5.45, p.y, p.z) : p);
            Assert.InRange(Judge(Plate(4), r).LayeredTriangles, 8, 20);
        }

        [Theory]
        [InlineData(0.1)]
        [InlineData(0.3)]
        public void WallThatLeansOverAThinBase_IsClean(double lean)
        {
            // a block (0.6 edges high) on a slab of 0.2: over the leaning wall the result has two more sheets, the block's top and its wall, than the input anywhere near
            DPolyMesh Block(int n, double over)
            {
                var profile = new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 0.2), new Vector2d(5, 0.2), new Vector2d(5 + over, 0.8), new Vector2d(4.9, 0.8), new Vector2d(0, 0.8) };
                return Prism(profile, n);
            }
            QuadJudge j = Judge(Block(5, 0).ToDMesh3(out _), Block(10, lean));
            Assert.True(j.TriClosed && j.OrientationOk && j.Clean, "folded " + j.FoldedFaces + " h " + j.Hausdorff + " " + string.Join("; ", j.LayeredNotes));
        }

        [Theory]
        [InlineData(10)]
        [InlineData(15)]
        public void StairsThatTilt_AreClean(double degrees)
        {
            // two risers and a narrow tread between them, turned about the middle of the tread: the input's risers join its levels to one sheet for a line along the tilted normal
            Vector2d[] Refine(params Vector2d[] p) => p.SelectMany((a, i) => {
                Vector2d b = p[(i + 1) % p.Length];
                int n = Math.Max(1, (int)Math.Round((b - a).Length));
                return Enumerable.Range(0, n).Select(k => a + (b - a) * k / n);
            }).ToArray();
            double tilt = Math.Tan(degrees * MathUtil.Deg2Rad) / 4;
            var input = Refine(new Vector2d(0, 0), new Vector2d(9, 0), new Vector2d(9, 0.2), new Vector2d(6, 0.2), new Vector2d(6, 0.9), new Vector2d(5.5, 0.9), new Vector2d(5.5, 1.6), new Vector2d(0, 1.6));
            var result = Refine(new Vector2d(0, 0), new Vector2d(9, 0), new Vector2d(9, 0.2), new Vector2d(5.537, 0.2), new Vector2d(5.863, 0.9 - tilt), new Vector2d(5.037, 0.9 + tilt), new Vector2d(5.363, 1.6), new Vector2d(0, 1.6));
            QuadJudge j = Judge(Prism(input, 10).ToDMesh3(out _), Prism(result, 10));
            Assert.True(j.TriClosed && j.SelfIntersections == 0 && j.Clean, "folded " + j.FoldedFaces + " h " + j.Hausdorff + " " + string.Join("; ", j.LayeredNotes));
        }

        [Theory]
        [InlineData(0.4)]
        [InlineData(0.7)]
        public void Step_WithAnOverhangInTheResult_IsClean(double over)
        {
            // two levels 0.4 edges apart; the riser of the result leans over by twice over, so it has three sheets over the step where the input has one beside it
            DMesh3 input = Box(new[] { 0, 5, 5 + 1e-3, 10 }, Line(5, 10), Line(1, 2), p => p.z > 1 && p.x > 5 ? new Vector3d(p.x, p.y, 1.6) : p).ToDMesh3(out _);
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(2, 2), p => p.z < 1.5 || p.x < 5 ? p : p.x == 5 ? new Vector3d(p.y % 10 == 0 ? 5 : 5 + over, p.y, 2) : new Vector3d(p.x == 6 && p.y % 10 != 0 ? 5 - over : p.x, p.y, 1.6));   // (the side faces stay flat and simple)
            QuadJudge j = Judge(input, r);
            Assert.True(j.FoldedFaces == 0, Tell(r, j));
        }

        [Fact]
        public void DistanceAndDensity_AreJudged()
        {
            DMesh3 input = Plate(4);
            DPolyMesh good = Box(Line(10, 10), Line(10, 10), Line(4, 4));
            Assert.True(Judge(input, good).Clean);
            Assert.True(Judge(input, good).AtDensity);
            DPolyMesh spike = Box(Line(10, 10), Line(10, 10), Line(4, 4), p => p.x == 5 && p.y == 5 && p.z == 4 ? p + 1.2 * Vector3d.AxisZ : p);
            QuadJudge far = Judge(input, spike);
            Assert.InRange(far.Hausdorff, 1.2, 1.22);
            Assert.False(far.Clean);
            Assert.False(Judge(input, Box(Line(4, 10), Line(4, 10), Line(2, 4))).AtDensity);
            // a spike of the input that the result lost: the result alone is on the input, only the way back is far
            DMesh3 spiked = Plate(4);
            spiked.SetVertex(spiked.VertexIndices().First(v => spiked.GetVertex(v) == new Vector3d(4, 4, 4)), new Vector3d(4, 4, 8));
            QuadJudge lost = Judge(spiked, Box(Line(10, 10), Line(10, 10), Line(4, 4)));
            Assert.True(lost.HausdorffInToOut > 3.9, "in to out " + lost.HausdorffInToOut);
            Assert.True(lost.Hausdorff == lost.HausdorffInToOut && !lost.Clean);
        }

        [Theory]
        [InlineData(Thin)]
        [InlineData(4.0)]
        public void InjectedFolds_AreFound(double thickness)
        {
            DPolyMesh r = Box(Line(20, 20), Line(20, 20), Line(thickness > 1 ? 4 : 1, thickness));
            DMesh3 input = Box(Line(5, 20), Line(5, 20), Line(1, thickness)).ToDMesh3(out _);
            Assert.True(Judge(input, r).Clean);
            QuadJudge.InjectedFolds(input, r, 1, 20, 1, out int injected, out int found);
            Assert.True(injected >= 4, "injected " + injected);
            Assert.Equal(injected, found);
        }

        [Theory]
        [InlineData(5)]
        [InlineData(50)]
        [InlineData(150)]
        [InlineData(200)]
        public void SteepPleat_IsFound_WhateverTheTessellationOfTheInput(int n)
        {
            DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(1, 0.2), p => !(p.z > 0 && p.y > 0 && p.y < 10) ? p
                : p.x == 5 ? new Vector3d(5.802, p.y, 0.551) : p.x == 6 ? new Vector3d(5.481, p.y, 1.11) : p);
            QuadJudge j = Judge(Box(Line(n, 10), Line(n, 10), Line(1, 0.2)).ToDMesh3(out _), r);
            Assert.True(j.TriClosed && j.SelfIntersections == 0 && j.Hausdorff < 1, "h " + j.Hausdorff);   // only the folds make it unclean
            Assert.True(j.LayeredTriangles > 0 && !j.Clean, "layered " + j.LayeredTriangles);
            Assert.All(j.LayeredNotes, x => Assert.Contains("/1+1 ", x));   // the plate is one sheet each way, however oblique the line and fine the mesh
        }

        /// <summary> the profile (x, z) extruded over y = 0 to 10 in rows steps, with triangulated ends </summary>
        static DPolyMesh Prism(Vector2d[] profile, int rows)
        {
            int k = profile.Length;
            var r = new DPolyMesh();
            for (int row = 0; row <= rows; ++row) foreach (Vector2d q in profile) r.AppendVertex(new Vector3d(q.x, row * 10.0 / rows, q.y));
            for (int row = 0; row < rows; ++row)
                for (int i = 0; i < k; ++i) r.AppendFace(new[] { row * k + i, row * k + (i + 1) % k, (row + 1) * k + (i + 1) % k, (row + 1) * k + i }, 0);
            foreach (Index3i t in EarClip(profile)) { r.AppendFace(new[] { t.a, t.c, t.b }, 0); r.AppendFace(new[] { rows * k + t.a, rows * k + t.b, rows * k + t.c }, 0); }
            return r;
        }

        // a simple polygon, either orientation
        static List<Index3i> EarClip(Vector2d[] p)
        {
            double Det(int a, int b, int c) => (p[b] - p[a]).DotPerp(p[c] - p[a]);
            double sign = Math.Sign(Enumerable.Range(0, p.Length).Sum(i => p[i].DotPerp(p[(i + 1) % p.Length])));
            var left = Enumerable.Range(0, p.Length).ToList();
            var tris = new List<Index3i>();
            while (left.Count > 3) {
                int n = left.Count, ear = Enumerable.Range(0, n).First(i => {
                    int a = left[(i + n - 1) % n], b = left[i], c = left[(i + 1) % n];
                    return sign * Det(a, b, c) > 1e-9 && !left.Any(q => q != a && q != b && q != c && sign * Det(a, b, q) >= 0 && sign * Det(b, c, q) >= 0 && sign * Det(c, a, q) >= 0);
                });
                tris.Add(new Index3i(left[(ear + n - 1) % n], left[ear], left[(ear + 1) % n]));
                left.RemoveAt(ear);
            }
            tris.Add(new Index3i(left[0], left[1], left[2]));
            return tris;
        }

        [Theory]
        [InlineData(0.3, 0.05, 0.75, 1.28)]
        [InlineData(0.5, 0.1, 0.75, 1.45)]
        public void PleatWithSheetsMoreThanHalfAnEdgeApart_IsFound(double top, double low, double mid, double high)
        {
            double[] x = { 0, 1, 2, 3, 4, 5, 6, 6.1, 5, 3.9, 4, 5, 6, 7, 8, 9, 10 }, z = { top, top, top, low, low, low, low, mid, mid, mid, high, high, high, high, top, top, top };
            var profile = x.Zip(z, (a, b) => new Vector2d(a, b)).Concat(Enumerable.Range(0, 11).Select(i => new Vector2d(10 - i, 0))).ToArray();
            DPolyMesh r = Prism(profile, 10);
            QuadJudge j = Judge(Plate(top), r);
            Assert.True(j.TriClosed && j.OrientationOk && j.SelfIntersections == 0 && j.Hausdorff < 1, "closed " + j.TriClosed + " orient " + j.OrientationOk + " h " + j.Hausdorff + " si " + j.SelfIntersections);
            Assert.True(j.LayeredTriangles > 0 && !j.Clean, "layered " + j.LayeredTriangles);
        }

        [Theory]
        [InlineData(0.2)]
        [InlineData(0.5)]
        public void ThinHollowBody_InsideOut_IsNotClean(double wall)
        {
            DPolyMesh Shell(bool outward)
            {
                var r = new DPolyMesh();
                DPolyMesh outer = Box(Line(8, 8), Line(8, 8), Line(8, 8)), inner = Box(Line(8, 8), Line(8, 8), Line(8, 8), p => new Vector3d(wall, wall, wall) + p * (1 - wall / 4));
                foreach ((DPolyMesh m, bool keep) in new[] { (outer, outward), (inner, !outward) }) {
                    int n = r.VertexCount;
                    for (int v = 0; v < m.VertexCount; ++v) r.AppendVertex(m.GetVertex(v));
                    for (int f = 0; f < m.FaceCount; ++f) { int[] fv = m.GetFace(f).Select(v => v + n).ToArray(); r.AppendFace(keep ? fv : Enumerable.Reverse(fv).ToArray(), 0); }
                }
                return r;
            }
            DMesh3 input = Shell(true).ToDMesh3(out _);
            Assert.True(Judge(input, Shell(true)).Clean);
            QuadJudge j = Judge(input, Shell(false));
            Assert.True(!j.OrientationOk && !j.Clean);
        }

        [Fact]
        public void PleatOnOneOfTwoPlatesCloseTogether_IsFound()
        {
            // the second plate is 1.7 edges away: too far to explain sheets within half an edge, close enough to explain those within one
            DPolyMesh Two(int n, Func<Vector3d, Vector3d> map)
            {
                DPolyMesh a = Box(Line(n, 10), Line(n, 10), Line(1, Thin), map), b = Box(Line(n, 10), Line(n, 10), Line(1, Thin), p => p + 1.7 * Vector3d.AxisZ);
                int first = a.VertexCount;
                for (int v = 0; v < b.VertexCount; ++v) a.AppendVertex(b.GetVertex(v));
                for (int f = 0; f < b.FaceCount; ++f) a.AppendFace(b.GetFace(f).Select(v => v + first).ToArray(), 0);
                return a;
            }
            DMesh3 input = Two(5, p => p).ToDMesh3(out _);
            Assert.True(Judge(input, Two(10, p => p)).Clean);
            Assert.True(Judge(input, Two(10, p => Pleat(p, Thin))).LayeredTriangles > 0);
        }

        [Fact]
        public void Compute_TwiceOnOneInstance_ForgetsTheFirstResult()
        {
            DPolyMesh good = Box(Line(10, 10), Line(10, 10), Line(1, Thin)), folded = Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => Pleat(p, Thin));
            var j = new QuadJudge();
            j.Compute(Plate(Thin), folded, 1);
            Assert.False(j.Clean);
            j.Compute(Plate(Thin), good, 1);
            Assert.True(j.Clean && j.FoldedFaces == 0);
            j.Compute(Plate(Thin), null, 1);
            Assert.False(j.Clean);
        }

        [Fact]
        public void Verdict_IsInvariant()
        {
            int layered = Judge(Plate(Thin), Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => Pleat(p, Thin))).LayeredTriangles;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 input = Plate(Thin);
                MeshTransforms.PerVertexTransform(input, s.Apply);
                DPolyMesh r = Box(Line(10, 10), Line(10, 10), Line(1, Thin), p => s.Apply(Pleat(p, Thin)));
                DPolyMesh ok = Box(Line(10, 10), Line(10, 10), Line(1, Thin), s.Apply);
                QuadJudge a = Judge(input, r, s.Scale), b = Judge(input, ok, s.Scale);
                Assert.True((s.IsExact ? a.LayeredTriangles == layered : a.LayeredTriangles >= 8) && !a.Clean, s + ": " + a.LayeredTriangles);
                Assert.True(b.Clean, s + ": folded " + b.FoldedFaces + " h " + b.Hausdorff);
                Assert.True(b.AtDensity, s.ToString());
            }
        }
    }
}
