using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3297: MeshTetrahedralization.KeepInputSurface, the tets fill the input itself (docs/internal/design/TET_KEEP_SURFACE.md). Every success is checked for a valid
    /// mesh, the exact volume, all input vertices, and a boundary on the input; every refusal for its status, its reason and no result.
    /// </summary>
    public class TetKeepSurfaceTests
    {
        // ---- shapes ----

        static DMesh3 Mesh(IEnumerable<Vector3d> v, IEnumerable<int> t)
        {
            var m = new DMesh3(); foreach (Vector3d p in v) m.AppendVertex(p);
            int[] a = t.ToArray(); for (int i = 0; i < a.Length; i += 3) Assert.True(m.AppendTriangle(a[i], a[i + 1], a[i + 2]) >= 0);
            return m;
        }
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, bool inward = false)
        {
            var v = new[] { new Vector3d(x0, y0, z0), new Vector3d(x1, y0, z0), new Vector3d(x1, y1, z0), new Vector3d(x0, y1, z0), new Vector3d(x0, y0, z1), new Vector3d(x1, y0, z1), new Vector3d(x1, y1, z1), new Vector3d(x0, y1, z1) };
            DMesh3 m = Mesh(v, new[] { 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7 });
            if (inward) m.ReverseOrientation();
            return m;
        }
        // a prism over a simple polygon (counter-clockwise), its caps cut by ears in the given order
        static DMesh3 Prism(Vector2d[] p, int[] caps, double height)
        {
            int n = p.Length; var t = new List<int>();
            for (int i = 0; i < caps.Length; i += 3) { t.AddRange(new[] { caps[i], caps[i + 2], caps[i + 1] }); t.AddRange(new[] { caps[i] + n, caps[i + 1] + n, caps[i + 2] + n }); }
            for (int i = 0; i < n; ++i) { int j = (i + 1) % n; t.AddRange(new[] { i, j, j + n, i, j + n, i + n }); }
            return Mesh(p.Select(q => new Vector3d(q.x, q.y, 0)).Concat(p.Select(q => new Vector3d(q.x, q.y, height))), t);
        }
        static DMesh3 Both(DMesh3 a, DMesh3 b) { var m = new DMesh3(a); MeshEditor.Append(m, b); return m; }
        // the top of a plate cut from one corner: a fan of needle triangles inside a flat face
        static DMesh3 NeedlePlate(double thick)
        {
            const int n = 4; var p = new List<Vector2d> { new Vector2d(0, 0) };
            for (int i = 0; i <= n; ++i) p.Add(new Vector2d(1, 0.1 * i / n + (i == n ? 0.5 : 0)));
            p.Add(new Vector2d(0, 0.5));
            return Prism(p.ToArray(), Enumerable.Range(1, p.Count - 2).SelectMany(i => new[] { 0, i, i + 1 }).ToArray(), thick);
        }
        static DMesh3 Schoenhardt()
        {
            var v = new List<Vector3d>(); double[] c = { 1, -0.5, -0.5 }, s = { 0, 0.875, -0.875 };
            for (int i = 0; i < 3; ++i) v.Add(new Vector3d(c[i], s[i], 0));
            for (int i = 0; i < 3; ++i) v.Add(new Vector3d(0.875 * c[i] - 0.5 * s[i], 0.5 * c[i] + 0.875 * s[i], 1));       // turned by about 30 degrees
            DMesh3 m = Mesh(v, new[] { 0, 2, 1, 3, 4, 5, 0, 1, 3, 1, 4, 3, 1, 2, 4, 2, 5, 4, 2, 0, 5, 0, 3, 5 });
            return m;
        }

        public static DMesh3 Shape(string name)
        {
            switch (name) {
                case "box": return Box(0, 0, 0, 1, 1, 1);
                case "inward box": return Box(0, 0, 0, 1, 1, 1, true);
                case "slab": return Box(0, 0, 0, 1, 1, 1e-3);
                case "ell": return Prism(new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1), new Vector2d(1, 1), new Vector2d(1, 2), new Vector2d(0, 2) }, new[] { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5 }, 1);
                case "slot": return Prism(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0.53, 1), new Vector2d(0.53, 0.2), new Vector2d(0.47, 0.2), new Vector2d(0.47, 1), new Vector2d(0, 1) },
                    new[] { 0, 1, 4, 1, 2, 3, 1, 3, 4, 0, 4, 5, 0, 5, 6, 0, 6, 7 }, 1);
                case "wedge": return Prism(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0.15) }, new[] { 0, 1, 2 }, 0.7);
                case "hollow": return Both(Box(0, 0, 0, 1, 1, 1), Box(0.3, 0.3, 0.3, 0.7, 0.6, 0.6, true));
                case "two": return Both(Box(0, 0, 0, 1, 1, 1), Box(1.5, 0, 0, 2, 1, 1));
                case "nested": return Both(Box(0, 0, 0, 1, 1, 1), Box(0.3, 0.3, 0.3, 0.7, 0.6, 0.6));
                case "needles": return NeedlePlate(0.2);
                case "twisted prism": return Schoenhardt();
                default: throw new ArgumentException(name);
            }
        }
        // unit cubes joined at common faces, every square cut along a random diagonal: many cospherical points
        static DMesh3 Cubes(ICollection<(int x, int y, int z)> cells, Random rnd)
        {
            var m = new DMesh3(); var ids = new Dictionary<Vector3d, int>();
            int id(Vector3d p) { if (!ids.TryGetValue(p, out int i)) ids[p] = i = m.AppendVertex(p); return i; }
            foreach (var (x, y, z) in cells) for (int k = 0; k < 3; ++k) for (int side = 0; side < 2; ++side) {
                int s = side == 0 ? -1 : 1; if (cells.Contains((x + (k == 0 ? s : 0), y + (k == 1 ? s : 0), z + (k == 2 ? s : 0)))) continue;
                Vector3d o = new Vector3d(x, y, z), u = Vector3d.Zero, v = Vector3d.Zero; o[k] += side; u[(k + 1) % 3] = 1; v[(k + 2) % 3] = 1; if (side == 0) (u, v) = (v, u);
                int a = id(o), b = id(o + u), c = id(o + u + v), d = id(o + v);
                if (rnd.Next(2) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); } else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
            }
            return m;
        }
        // a prism over blades that leave one corner at sharp angles, with different lengths
        static DMesh3 Fan(double angle, double ratio, double height, int blades)
        {
            var p = new List<Vector2d> { Vector2d.Zero }; var caps = new List<int>();
            for (int i = 0; i < blades; ++i) {
                double a = 2 * i * angle, b = a + angle, l = Math.Pow(ratio, i); p.Add(new Vector2d(g3.CoreMathPort.CoreMath.Cos(a), g3.CoreMathPort.CoreMath.Sin(a)) * l); p.Add(new Vector2d(g3.CoreMathPort.CoreMath.Cos(b), g3.CoreMathPort.CoreMath.Sin(b)) * l * 0.9);
                if (i + 1 < blades) p.Add(new Vector2d(g3.CoreMathPort.CoreMath.Cos(b + angle / 2), g3.CoreMathPort.CoreMath.Sin(b + angle / 2)) * 0.1 * Math.Pow(ratio, i));
            }
            for (int i = 1; i + 1 < p.Count; ++i) caps.AddRange(new[] { 0, i, i + 1 });
            return Prism(p.ToArray(), caps.ToArray(), height);
        }
        public static IEnumerable<object[]> Shapes() { return new[] { "box", "inward box", "slab", "ell", "slot", "wedge", "hollow", "two", "nested", "needles", "twisted prism" }.Select(n => new object[] { n }); }

        static double SignedVolume(DMesh3 m)
        {
            double v = 0; Vector3d o = m.GetVertex(m.VertexIndices().First());
            foreach (int t in m.TriangleIndices()) { Index3i i = m.GetTriangle(t); v += (m.GetVertex(i.a) - o).Dot((m.GetVertex(i.b) - o).Cross(m.GetVertex(i.c) - o)) / 6; }
            return v;
        }
        static double Volume(TetMesh3 m)
        {
            return m.Tets.Sum(t => { Vector3d a = m.Vertices[t.a]; return (m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a)) / 6; });
        }

        static MeshTetrahedralization Run(DMesh3 m, Action<MeshTetrahedralization> set = null)
        {
            var tm = new MeshTetrahedralization(m) { KeepInputSurface = true };
            set?.Invoke(tm); tm.Compute();
            return tm;
        }
        // volume: of the solid; NaN: that of the input
        static void AssertKept(MeshTetrahedralization tm, double volume = double.NaN)
        {
            Assert.True(tm.Status == MeshTetrahedralization.TetStatus.Success, tm.Status + ": " + tm.Error);
            Assert.Null(tm.Error); Assert.Null(tm.Wrap); Assert.NotNull(tm.Targets); Assert.NotNull(tm.Fidelity);
            Assert.Null(TetMeshQuality.NotValidReason(tm.Result));
            DMesh3 input = tm.Mesh; double diag = input.GetBounds().DiagonalLength;
            if (double.IsNaN(volume)) volume = Math.Abs(SignedVolume(input));
            double got = Volume(tm.Result), area = input.TriangleIndices().Sum(t => input.GetTriArea(t));
            Assert.True(Math.Abs(got - volume) <= 1e-12 * diag * diag * diag + 1e-6 * diag * area, "volume " + got + " for " + volume);
            var have = new HashSet<Vector3d>(tm.Result.Vertices);
            Assert.All(input.VertexIndices(), v => Assert.Contains(input.GetVertex(v), have));
            var tree = new DMeshAABBTree3(input, true); DMesh3 b = tm.Result.ToSurfaceMesh();
            foreach (int t in b.TriangleIndices()) {
                Vector3d c = b.GetTriCentroid(t);
                double d = Math.Sqrt(tree.FindNearestTriangle(c) is int n && n >= 0 ? MeshQueries.TriangleDistance(input, n, c).DistanceSquared : double.MaxValue);
                Assert.True(d <= 2e-6 * diag, "a boundary triangle is " + d / diag + " of the diagonal off the input");
            }
        }

        // ---- the option ----

        [Theory, MemberData(nameof(Shapes))]
        public void FillsTheInputItself(string name)
        {
            MeshTetrahedralization tm = Run(Shape(name));
            AssertKept(tm, name == "nested" ? 1 : double.NaN);
            Assert.True(TetMeshQuality.Measure(tm.Result).MinDihedral.Worst1Percent >= 5 || name == "slab" || name == "wedge", "p1 " + TetMeshQuality.Measure(tm.Result).MinDihedral.Worst1Percent);
        }

        [Theory, MemberData(nameof(Shapes))]
        public void WithoutImprovementTheResultIsValidToo(string name) { AssertKept(Run(Shape(name), t => t.Improve = false), name == "nested" ? 1 : double.NaN); }

        [Fact]
        public void HollowSpacesStayEmpty()
        {
            MeshTetrahedralization tm = Run(Shape("hollow"));
            AssertKept(tm, 1 - 0.4 * 0.3 * 0.3);
            Assert.DoesNotContain(tm.Result.Tets, t => { Vector3d c = (tm.Result.Vertices[t.a] + tm.Result.Vertices[t.b] + tm.Result.Vertices[t.c] + tm.Result.Vertices[t.d]) / 4; return c.x > 0.3 && c.x < 0.7 && c.y > 0.3 && c.y < 0.6 && c.z > 0.3 && c.z < 0.6; });
        }

        [Fact]
        public void OffByDefaultAndTheWrapIsUsedThen()
        {
            Assert.False(new MeshTetrahedralization(Shape("box")).KeepInputSurface);
            var tm = new MeshTetrahedralization(Shape("box")) { RelativeAlpha = 5, RelativeOffset = 100 }; tm.Compute();
            Assert.NotNull(tm.Wrap); Assert.DoesNotContain("edge_splits", tm.Counts.Keys);
        }

        static void AssertSame(TetMesh3 a, TetMesh3 b, double scale)
        {
            Assert.Equal(a.Tets, b.Tets); Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles); Assert.Equal(a.Vertices.Select(v => v * scale), b.Vertices);
        }

        [Theory, InlineData("slot"), InlineData("needles"), InlineData("hollow")]
        public void SameUnderSimilarities(string name)
        {
            DMesh3 m = Shape(name); TetMesh3 first = Run(m).Result; double volume = Volume(first);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m); foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                MeshTetrahedralization tm = Run(moved);
                AssertKept(tm);
                if (s.IsExact) AssertSame(first, tm.Result, s.Scale);
                Assert.True(TetMeshQuality.Measure(tm.Result).MinDihedral.Worst1Percent >= 5, s.Name);
            }
        }

        [Fact]
        public void ReuseAndRepeatedRunsGiveTheSame()
        {
            MeshTetrahedralization tm = Run(Shape("slot")); TetMesh3 first = tm.Result;
            tm.Compute(); AssertSame(first, tm.Result, 1);
            // a refusal leaves nothing of the run before, and the instance works again
            DMesh3 good = tm.Mesh; tm.Mesh = Open(); Assert.False(tm.Compute()); AssertRefused(tm, MeshTetrahedralization.TetStatus.InputNotSupported, "open");
            tm.Mesh = good; Assert.True(tm.Compute()); AssertSame(first, tm.Result, 1);
        }

        // ---- refusals ----

        static DMesh3 Open() { DMesh3 m = Box(0, 0, 0, 1, 1, 1); m.RemoveTriangle(3); return m; }
        static void AssertRefused(MeshTetrahedralization tm, MeshTetrahedralization.TetStatus status, string reason)
        {
            Assert.Equal(status, tm.Status); Assert.Null(tm.Result); Assert.Null(tm.Targets); Assert.Null(tm.Fidelity); Assert.Null(tm.Wrap);
            Assert.Contains(reason, tm.Error);
        }

        public static IEnumerable<object[]> Refusals()
        {
            return new[] { ("empty", "no triangles"), ("open", "open"), ("one triangle flipped", "consistently"), ("crossing boxes", "cross"), ("a tip through a face", "faces cross"), ("a tip on a face", "faces cross"), ("a face on a tip", "faces cross"), ("one square, two diagonals", "edges cross"), ("one square, one diagonal", "same place"), ("corner in a face", "cross"), ("box on a face", "cross"), ("box on a face at 0", "cross"), ("shared part of an edge", "cross"),
                ("star in a plane", "cross"), ("doubled sheet", "cross"), ("nan", "not finite"), ("too many", "KeepSurfaceMaxVertices"), ("range", "400 bits") }.Select(r => new object[] { r.Item1, r.Item2 });
        }
        // a tetrahedron whose vertex number i touches the face x = 1 of the unit box, away from its diagonal
        static DMesh3 Tip(int i)
        {
            var v = new List<Vector3d> { new Vector3d(2, 0.7, 0.1), new Vector3d(2, 0.8, 0.1), new Vector3d(2, 0.75, 0.3) }; v.Insert(i, new Vector3d(1, 0.75, 0.25));
            DMesh3 m = Mesh(v, new[] { 0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3 }); if (i == 3) m.ReverseOrientation();
            return m;
        }
        [Theory, MemberData(nameof(Refusals))]
        public void RefusesWithAReason(string name, string reason)
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1); int max = 400;
            switch (name) {
                case "empty": m = new DMesh3(); break;
                case "open": m = Open(); break;
                case "one triangle flipped": m = new DMesh3(); { DMesh3 b = Box(0, 0, 0, 1, 1, 1); foreach (int v in b.VertexIndices()) m.AppendVertex(b.GetVertex(v)); foreach (int t in b.TriangleIndices()) { Index3i i = b.GetTriangle(t); Assert.True((t == 5 ? m.AppendTriangle(i.a, i.c, i.b) : m.AppendTriangle(i.a, i.b, i.c)) >= 0); } } break;
                case "a tip through a face":     // (no edge of one meets an edge of the other)
                    m = Both(m, Mesh(new[] { new Vector3d(0.9, 0.7, 0.2), new Vector3d(2, 0.7, 0.1), new Vector3d(2, 0.8, 0.1), new Vector3d(2, 0.75, 0.3) }, new[] { 0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3 })); break;
                case "a tip on a face": m = Both(m, Tip(0)); break;         // the touching vertex is the first one of all its edges ...
                case "a face on a tip": m = Both(m, Tip(3)); break;       // ... and the last one
                case "one square, two diagonals": m = Both(m, Box(1, 0, 0, 2, 1, 1)); break;
                case "one square, one diagonal": m = Both(m, Box(1, 0, 0, 2, 1, 1)); {
                    int[] t = m.TriangleIndices().Where(x => m.GetTriCentroid(x).x == 1).Skip(2).ToArray(); int d = -1;
                    foreach (int e in m.GetTriEdges(t[0]).array) if (m.GetEdgeT(e).a == t[1] || m.GetEdgeT(e).b == t[1]) d = e;
                    Assert.Equal(MeshResult.Ok, m.FlipEdge(d, out DMesh3.EdgeFlipInfo info)); break;
                }
                case "crossing boxes": m = Both(m, Box(0.5, 0.25, 0.25, 1.5, 0.75, 0.75)); break;
                case "corner in a face": m = Both(m, Prism(new[] { new Vector2d(1, 0.4), new Vector2d(2, 0), new Vector2d(2, 0.9) }, new[] { 0, 1, 2 }, 0.5)); break;
                case "box on a face": m = Both(m, Box(1, 0.25, 0.25, 1.5, 0.75, 0.75)); break;
                case "box on a face at 0": m = Both(m, Box(-0.5, 0.25, 0.25, 0, 0.75, 0.75)); break;       // (the boxes of the faces there have no width)
                case "shared part of an edge": m = Both(m, Box(1, 1, 0.25, 2, 2, 0.75)); break;
                case "star in a plane": {        // two tetrahedra on opposite sides of a plane, their triangles there a six-pointed star
                    m = Mesh(new[] { new Vector3d(0, 4, 0), new Vector3d(-4, -2, 0), new Vector3d(4, -2, 0), new Vector3d(0, 0, 3) }, new[] { 0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3 });
                    m = Both(m, Mesh(new[] { new Vector3d(0, -4, 0), new Vector3d(4, 2, 0), new Vector3d(-4, 2, 0), new Vector3d(0, 0, -3) }, new[] { 0, 1, 2, 1, 0, 3, 2, 1, 3, 0, 2, 3 })); break;
                }
                case "doubled sheet": m = Both(m, Box(1, 0, 0, 2, 1, 1)); { int t = m.TriangleIndices().First(x => m.GetTriCentroid(x).x == 1); int v = m.AppendVertex(m.GetTriCentroid(t)); Index3i i = m.GetTriangle(t); m.RemoveTriangle(t); m.AppendTriangle(i.a, i.b, v); m.AppendTriangle(i.b, i.c, v); m.AppendTriangle(i.c, i.a, v); } break;
                case "nan": m.SetVertex(2, new Vector3d(1, double.NaN, 0)); break;
                case "too many": max = 7; break;
                case "range": m = Box(0, 0, 0, 1, 1, 1); m.SetVertex(0, new Vector3d(1e-300, 0, 0)); break;
            }
            MeshTetrahedralization tm = Run(m, t => t.KeepSurfaceMaxVertices = max);
            AssertRefused(tm, MeshTetrahedralization.TetStatus.InputNotSupported, reason);
        }

        [Fact]
        public void ATriangleWithoutArea_IsFlippedAway_AndRefusedByTheExactStep()
        {
            // a corner in the middle of an edge, closed by a triangle without area
            DMesh3 m = Mesh(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(0.5, 0, 0) }, new[] { 0, 2, 1, 0, 1, 4, 0, 4, 3, 4, 1, 3, 1, 2, 3, 2, 0, 3 });
            AssertKept(Run(m));
            var pts = new[] { (0, 0, 0), (2, 0, 0), (0, 2, 0), (0, 0, 2), (1, 0, 0) }.Select(v => ExactPoint3.FromInteger(v.Item1, v.Item2, v.Item3)).ToList();
            var cdt = new ExactMeshTetCdt(pts, m.TriangleIndices().Select(t => m.GetTriangle(t)).ToList(), 100, () => false);
            var e = Assert.Throws<TetCdtException>((Action)(() => cdt.Compute()));
            Assert.Equal(TetCdtFailure.Input, e.Kind); Assert.Contains("no area", e.Message);
        }

        [Fact]
        public void TheWorkLimitIsReported()
        {
            MeshTetrahedralization tm = Run(Shape("slot"), t => { t.KeepSurfaceMaxEdgeSplits = 1; t.KeepSurfaceMaxNeedleSplits = 0; });
            AssertRefused(tm, MeshTetrahedralization.TetStatus.WorkLimitReached, "split points");
        }

        [Fact]
        public void CancelsInEveryStage()
        {
            int calls = 0; Run(Shape("slot"), t => t.CancelF = () => { ++calls; return false; });
            Assert.True(calls > 50, calls + " calls");
            foreach (int at in Enumerable.Range(0, 12).Select(i => 1 + i * (calls - 1) / 11)) {
                int n = 0; MeshTetrahedralization tm = Run(Shape("slot"), t => t.CancelF = () => ++n >= at);
                Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); Assert.Null(tm.Result); Assert.Null(tm.Targets);
            }
        }

        // ---- the exact parts ----

        static TetCdtPoint P(long x, long y, long z, long w = 1) { return new TetCdtPoint(ExactPoint3.Create(x, y, z, w)); }

        /// <summary> the circumcentre of the triangle a, b, c, in its plane </summary>
        static TetCdtPoint Circumcentre(in TetCdtPoint a, in TetCdtPoint b, in TetCdtPoint c)
        {
            TetCdtPoint.Diff(a, b, out BigInteger bx, out BigInteger by, out BigInteger bz, out BigInteger d1); TetCdtPoint.Diff(a, c, out BigInteger cx, out BigInteger cy, out BigInteger cz, out BigInteger d2);
            BigInteger ux = bx * d2, uy = by * d2, uz = bz * d2, vx = cx * d1, vy = cy * d1, vz = cz * d1;     // b - a and c - a, both times s = d1 d2
            BigInteger nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            BigInteger uu = ux * ux + uy * uy + uz * uz, vv = vx * vx + vy * vy + vz * vz, den = 2 * (nx * nx + ny * ny + nz * nz) * d1 * d2;
            // centre - a = (|v|^2 n x u + |u|^2 v x n) / (2 |n|^2)
            BigInteger ox = vv * (ny * uz - nz * uy) + uu * (vy * nz - vz * ny), oy = vv * (nz * ux - nx * uz) + uu * (vz * nx - vx * nz), oz = vv * (nx * uy - ny * ux) + uu * (vx * ny - vy * nx);
            return new TetCdtPoint(ExactPoint3.Create(a.P.X * den + ox * a.P.W, a.P.Y * den + oy * a.P.W, a.P.Z * den + oz * a.P.W, a.P.W * den));
        }
        /// <summary> the sign of |p - c|^2 - |a - c|^2 </summary>
        static int CompareDistance(in TetCdtPoint c, in TetCdtPoint a, in TetCdtPoint p)
        {
            TetCdtPoint.Diff(c, p, out BigInteger px, out BigInteger py, out BigInteger pz, out BigInteger dp); TetCdtPoint.Diff(c, a, out BigInteger ax, out BigInteger ay, out BigInteger az, out BigInteger da);
            return ((px * px + py * py + pz * pz) * da * da).CompareTo((ax * ax + ay * ay + az * az) * dp * dp);
        }

        [Fact]
        public void PredicatesAgreeWithTheirExactPath()
        {
            var rnd = new Random(3); int zeroO = 0, zeroS = 0;
            Assert.Equal(1, TetCdtPoint.Orient(P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(0, 0, 1)));
            Assert.Equal(1, TetCdtPoint.InSphere(P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(0, 0, 1), P(1, 1, 1, 2)));
            Assert.Equal(0, TetCdtPoint.InSphere(P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(0, 0, 1), P(1, 1, 1)));
            Assert.Equal(-1, TetCdtPoint.InSphere(P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(0, 0, 1), P(2, 1, 1)));
            for (int i = 0; i < 3000; ++i) {
                long off = i % 3 == 0 ? 0 : i % 3 == 1 ? 1L << 40 : 1L << 58;       // far from the origin the doubles cannot tell the points apart
                TetCdtPoint R() { long w = 1 + rnd.Next(3); return P(off * w + rnd.Next(5), off * w + rnd.Next(5), rnd.Next(5), w); }
                TetCdtPoint a = R(), b = R(), c = R(), d = R(), e = R();
                int o = TetCdtPoint.Orient(a, b, c, d); Assert.Equal(TetCdtPoint.OrientExact(a, b, c, d), o); if (o == 0) ++zeroO;
                Assert.Equal(-o, TetCdtPoint.Orient(b, a, c, d)); Assert.Equal(o, TetCdtPoint.Orient(d, c, b, a));
                int s = TetCdtPoint.InSphere(a, b, c, d, e); Assert.Equal(TetCdtPoint.InSphereExact(a, b, c, d, e), s); if (s == 0) ++zeroS;
                Assert.Equal(-s, TetCdtPoint.InSphere(b, a, c, d, e));
                // against a second method: the exact distances to the circumcentre in a plane, and the diametral ball by the middle
                TetCdtPoint mid = TetCdtPoint.Lerp(a, b, 1, 2);
                Assert.Equal(CompareDistance(mid, a, c) <= 0, TetCdtPoint.InDiametralBall(a, b, c));
                if (!TetCdtPoint.Collinear(a, b, c)) {
                    TetCdtPoint z = Circumcentre(a, b, c);
                    Assert.Equal(0, CompareDistance(z, a, b)); Assert.Equal(0, CompareDistance(z, a, c)); Assert.Equal(0, TetCdtPoint.OrientExact(a, b, c, z));
// a point in the plane of a, b, c: the sphere through any fourth point meets the plane in their circle
                    TetCdtPoint q = TetCdtPoint.Lerp(a, TetCdtPoint.Lerp(b, c, rnd.Next(4), 3), 1 + rnd.Next(5), 3), up = TetCdtPoint.OffPlane(a, b, c);
                    Assert.Equal(CompareDistance(z, q, a), TetCdtPoint.Orient(a, b, c, up) * TetCdtPoint.InSphere(a, b, c, up, q));
                    Assert.Equal(1, TetCdtPoint.Orient(a, b, c, up));
                }
            }
            Assert.True(zeroO > 50 && zeroS > 50, zeroO + " and " + zeroS + " ties");
        }

        [Theory, InlineData(0), InlineData(1), InlineData(2)]
        public void InSphereIsExact_ForNeedlesFarCornersAndPointsNearTheSphere(int kind)
        {
            // where the filter with one bound for all rows cannot decide, and the one with a bound per row must not decide wrongly
            var rnd = new Random(5 + kind); int[] signs = new int[3];
            for (int i = 0; i < 4000; ++i) {
                long off = 1L << rnd.Next(20, 60), r = 1L << rnd.Next(8, 40); TetCdtPoint a, b, c, d, e;
                TetCdtPoint At(double x, double y, double z) { return P(off + (long)Math.Round(x), (long)Math.Round(y) - off, (long)Math.Round(z)); }
                TetCdtPoint On(double noise) { double z = 2 * rnd.NextDouble() - 1, t = 2 * Math.PI * rnd.NextDouble(), q = Math.Sqrt(1 - z * z); return At(r * q * Math.Cos(t) + noise * (rnd.NextDouble() - 0.5), r * q * Math.Sin(t), r * z); }
                if (kind == 0) { a = On(0); b = On(0); c = On(0); d = On(0); e = On(4); }                                          // all near one sphere: the determinant is mostly rounding
                else {
                    double s = 1 + rnd.Next(5), x = r * rnd.NextDouble();                                                            // a short piece a, b of a long line, e on it or near it
                    a = At(0, 0, 0); b = At(s, 0, 0); e = At(x, rnd.Next(3) - 1, 0); d = At(rnd.Next(5), rnd.Next(5), 1 + Math.Sqrt(r));
                    c = kind == 1 ? At(r, rnd.Next(9) - 4, 0) : P(off + (rnd.Next(9) - 4) * (r << 20), (rnd.Next(9) - 4) * (r << 20) + 1, 0);   // a needle; a far corner
                }
                var p = new[] { a, b, c, d, e }; int want = TetCdtPoint.InSphereExact(a, b, c, d, e); ++signs[want + 1];
                Assert.Equal(want, TetCdtPoint.InSphere(a, b, c, d, e)); Assert.Equal(-want, TetCdtPoint.InSphere(e, b, c, d, a)); Assert.Equal(-want, TetCdtPoint.InSphere(a, e, c, d, b));
                Assert.Equal(-want, TetCdtPoint.InSphere(a, b, e, d, c)); Assert.Equal(-want, TetCdtPoint.InSphere(a, b, c, e, d)); Assert.Equal(want, TetCdtPoint.InSphere(b, c, a, d, e));
            }
            Assert.True(signs[0] > 300 && signs[2] > 300, string.Join(" ", signs));
        }

        [Fact]
        public void TheShellIsThePowerOfTwoNearestToHalfTheLength()
        {
            for (int k = -6; k <= 6; ++k) for (int n = 1; n <= 200; ++n) {
                BigInteger num = n, den = 1; if (k >= 0) num <<= 2 * k; else den <<= -2 * k;
                double log = Math.Log(n) / Math.Log(2) / 2 + k - 1; int j = ExactMeshTetCdt.ShellExponent(num, den);
                Assert.True(Math.Abs(j - log) <= 0.5 + 1e-9, "n " + n + " k " + k + ": " + j + " for " + log);
                if (Math.Abs(Math.Abs(j - log) - 0.5) < 1e-9) Assert.True((j & 1) == 0);
            }
            // (a denominator that is no power of two: the difference of the bit lengths can be one more than the logarithm)
            for (int d = 1; d <= 40; ++d) for (int n = 1; n <= 200; ++n) { double log = Math.Log((double)n / d) / Math.Log(2) / 2 - 1; int j = ExactMeshTetCdt.ShellExponent(n, d); Assert.True(Math.Abs(j - log) <= 0.5 + 1e-9, n + " / " + d + ": " + j + " for " + log); }
            for (int n = 0; n < 2000; ++n) { BigInteger r = ExactMeshTetCdt.ISqrt(n); Assert.True(r * r <= n && (r + 1) * (r + 1) > n); }
            BigInteger big = BigInteger.Pow(10, 90) + 7; Assert.Equal(big, ExactMeshTetCdt.ISqrt(big * big)); Assert.Equal(big - 1, ExactMeshTetCdt.ISqrt(big * big - 1));
        }

        static ExactMeshTetCdt Cdt(DMesh3 m, long maxWork = long.MaxValue)
        {
            var pts = MeshTetrahedralization.to_integers(m.VertexIndices().Select(v => m.GetVertex(v)).ToList(), out _);
            var c = new ExactMeshTetCdt(pts, m.TriangleIndices().Select(t => m.GetTriangle(t)), 20000, () => false) { MaxWork = maxWork }; c.Compute();
            return c;
        }

        [Fact]
        public void VerifySeesAWrongResult()
        {
            ExactMeshTetCdt c = Cdt(Shape("slot")); List<int[]> cells = c.CellsForTest; int[][] good = cells.Select(x => (int[])x.Clone()).ToArray();
            Assert.Null(c.Verify());
            void Broken(string reason, Action change) { change(); string why = c.Verify(); Assert.True(why != null && why.Contains(reason), reason + ": " + why); cells.Clear(); cells.AddRange(good.Select(x => (int[])x.Clone())); Assert.Null(c.Verify()); }
            Broken("not positive", () => { int[] t = cells[5]; int x = t[0]; t[0] = t[1]; t[1] = x; });
            Broken("volumes", () => cells.RemoveAt(7));
            Broken("volumes", () => cells.Add((int[])cells[7].Clone()));
        }

        [Theory, InlineData("bumpy ball", 2115447), InlineData("cone", 2028948)]
        public void TheStepsAreCounted(string name, long steps)
        {
            // pinned: a loop that is not counted any more, or counted by something that differs between machines, shows here
            DMesh3 m;
            if (name == "cone") {           // all points of the base on one circle: almost all of the work is the first tetrahedralization
                var c = new List<Vector3d>(); for (int i = 0; i < 60; ++i) c.Add(Vector3d.Zero); int n = 0;
                foreach (int k in Enumerable.Range(1, 12)) { double t = k / 13.0, x = (1 - t * t) / (1 + t * t), y = 2 * t / (1 + t * t); foreach (var p in new[] { (x, y), (-y, x), (-x, -y), (y, -x) }) c[n++] = new Vector3d(p.Item1, p.Item2, 0); }
                c = c.Take(n).OrderBy(p => p.y < 0 ? 1 : 0).ThenBy(p => p.y < 0 ? p.x : -p.x).ToList();
                m = new DMesh3(); foreach (Vector3d p in c) m.AppendVertex(p); int low = m.AppendVertex(Vector3d.Zero), top = m.AppendVertex(new Vector3d(0, 0, 1));
                for (int i = 0; i < n; ++i) { m.AppendTriangle(i, (i + 1) % n, top); m.AppendTriangle((i + 1) % n, i, low); }
            } else {
                var rnd = new Random(1); m = Welded(new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh());
                foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, m.GetVertex(v) * (0.5 + rnd.NextDouble()));
            }
            Assert.Equal(steps, Cdt(m).Work); Assert.Equal(steps, Cdt(m, steps).Work);
            Assert.Equal(TetCdtFailure.WorkLimit, Assert.Throws<TetCdtException>(() => Cdt(m, steps - 1)).Kind);
        }

        [Fact]
        public void VerifySeesAFaceInTheWrongNumberOfCellsAndATriangleThatIsNotThere()
        {
            // a cell twice in place of another one of the same volume: positive, and the volumes add up
            ExactMeshTetCdt c = Cdt(Shape("box")); List<int[]> cells = c.CellsForTest; var pts = c.Points.ToList();
            double V(int[] t) { if (t.Any(v => v < TetCdtDelaunay.Far)) return -1; Vector3d[] p = t.Select(v => pts[v - TetCdtDelaunay.Far].ToVector3d(0)).ToArray(); return (p[1] - p[0]).Dot((p[2] - p[0]).Cross(p[3] - p[0])); }
            int i = -1, j = -1;
            for (int x = 0; x < cells.Count && i < 0; ++x) for (int y = 0; y < cells.Count; ++y) if (x != y && V(cells[x]) > 0 && V(cells[x]) == V(cells[y])) { i = x; j = y; break; }
            Assert.True(i >= 0); cells[i] = (int[])cells[j].Clone(); Assert.Contains("a face is in", c.Verify());
            // the Delaunay tetrahedralization before the facets are recovered: every edge is there, a triangle is not
            var rnd = new Random(1); DMesh3 m = Welded(new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4 }.Generate().MakeDMesh());
            foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, m.GetVertex(v) * (0.5 + rnd.NextDouble()));
            c = Cdt(m); Assert.True(c.FacetsRecovered > 0); Assert.Null(c.Verify());
            List<int[]> before = new TetCdtDelaunay(c.Points.Select(x => new TetCdtPoint(x)).ToList(), false).Cells; c.CellsForTest.Clear(); c.CellsForTest.AddRange(before);
            Assert.Contains("not covered", c.Verify());
        }

        // a plate about as thin as the flatness tolerance (1e-6 of the diagonal), its sides sloping out: the recut may not flip across its edges, which takes a third of it away
        static DMesh3 ThinPlate(double thickness, double slope)
        {
            double[] x = { 1, -0.3, -0.2, 1, -1, -0.1, 0.1, -1 }; var v = new List<Vector3d>();
            for (int k = 0; k < 2; ++k) for (int i = 0; i < 4; ++i) v.Add(new Vector3d(x[2 * i], x[2 * i + 1], 0) * (1 + slope * k * thickness) + new Vector3d(0, 0, k * thickness));
            return Mesh(v, new[] { 0, 2, 1, 4, 5, 6, 0, 3, 2, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7 });
        }
        [Theory, InlineData(1e-6, 10), InlineData(2e-6, 10), InlineData(1e-6, -1), InlineData(5e-7, 1), InlineData(1e-7, 1)]
        public void AThinPlateKeepsItsVolume(double thickness, double slope)
        {
            DMesh3 m = ThinPlate(thickness, slope); MeshTetrahedralization tm = Run(m, t => t.Improve = false);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.InRange(Volume(tm.Result) / SignedVolume(m), 1 - 1e-5, 1 + 1e-5);
        }
        [Fact]
        public void AThinPlateBesideALargePart_KeepsItsVolume()
        {
            // the volume that flips may change is that of the part, not of the whole
            DMesh3 plate = ThinPlate(1e-6, 10), m = Both(plate, Box(3, 0, 0, 4, 1, 1)); MeshTetrahedralization tm = Run(m, t => t.Improve = false);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status);
            double got = tm.Result.Tets.Where(t => tm.Result.Vertices[t.a].x < 2).Sum(t => { Vector3d a = tm.Result.Vertices[t.a]; return (tm.Result.Vertices[t.b] - a).Dot((tm.Result.Vertices[t.c] - a).Cross(tm.Result.Vertices[t.d] - a)) / 6; });
            Assert.InRange(got / SignedVolume(plate), 1 - 1e-5, 1 + 1e-5);
        }

        [Theory, InlineData(0.03, false), InlineData(0.08, true)]
        public void ARetryCountsOnlyIfItReachesTheTarget(double angle, bool kept)
        {
            // blades at 1.7 and 4.6 degrees. The narrow ones stay below 5 degrees with needles split too, then the first mesh counts. Both are clear of the target, whatever
            // the last bits of the coordinates and of the platform's atan2 are: 1st percentile 0.9 to 1.6 (both meshes), and 2.6 to 3.4 (first), 6.1 to 6.3 (second)
            MeshTetrahedralization tm = Run(Fan(angle, 1, 0.5, 2)); AssertKept(tm); Assert.Equal(1, tm.Counts["keep_surface_retry"]);
            Assert.Equal(kept, tm.Counts.ContainsKey("keep_surface_retry_kept")); Assert.Equal(kept, tm.Counts["surface_splits"] > 0); Assert.Equal(kept, TetMeshQuality.Measure(tm.Result).MinDihedral.Worst1Percent >= 5);
        }

        [Fact]
        public void TheImproverAddsNoMorePointsThanItsLimit()
        {
            MeshTetrahedralization free = Run(Shape("slot")), few = Run(Shape("slot"), t => { t.KeepSurfaceMinGrowth = 3; t.KeepSurfaceGrowth = 0; });
            AssertKept(few); Assert.Equal(1, few.Counts["improve_growth_limit_reached"]); Assert.DoesNotContain("improve_growth_limit_reached", free.Counts.Keys); Assert.True(few.Result.Vertices.Count < free.Result.Vertices.Count);
        }

        // one cell of the filling of a hole: the corner (0,0,0), (12,0,0), (0,12,0), (0,0,12) on its first face, against another face of the hole's border.
        // Real models need this (Thingi10K 500088 has no filling without the test of the faces); no small closed shape is known that does.
        [Theory]
        [InlineData("nothing else", true), InlineData("away 20,20,20 30,20,20 20,30,20", true), InlineData("touches a corner c3 5,-5,20 -5,5,20", true)]
        [InlineData("a point inside 2,2,2 20,20,20 30,20,20", false), InlineData("a point on a face 3,0,3 3,-9,3 4,-9,3", false)]
        [InlineData("next cell right", true), InlineData("next cell wrong", false)]
        [InlineData("cut by a large face -20,-20,6 60,-20,6 -20,60,6", false)]
        [InlineData("an edge goes through 3,-30,3 3,30,3 3,-30,4", false)]
        [InlineData("a corner in the face -5,-5,12 5,-5,12 0,10,12", false)]
        [InlineData("overlap in a plane 7,0,7 5,0,-2 8,0,8 slant", false), InlineData("beside in a plane c1 c3 12,0,12 slant", true)]
        public void ACellOfAFillingMustNotMeetTheFrontOtherwise(string other, bool valid)
        {
            var at = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(12, 0, 0), new Vector3d(0, 12, 0), new Vector3d(0, 0, 12) }; var face = new List<int>();
            foreach (string w in other.Split(' ')) {
                string[] x = w.Split(',');
                if (x.Length == 3) { face.Add(at.Count); at.Add(new Vector3d(int.Parse(x[0]), int.Parse(x[1]), int.Parse(x[2]))); }
                else if (w.Length == 2 && w[0] == 'c') face.Add(w[1] - '0');
            }
            var c = new ExactMeshTetCdt(MeshTetrahedralization.to_integers(at, out _), new Index3i[0], 0, () => false); const int F = TetCdtDelaunay.Far;
            int[] cell = { F, F + 1, F + 2, F + 3 }; TetCdtPoint[] p4 = MeshTetrahedralization.to_integers(at, out _).Take(4).Select(x => new TetCdtPoint(x)).ToArray();
            Assert.True(TetCdtPoint.Orient(p4[0], p4[1], p4[2], p4[3]) > 0);
            var front = new List<(int, int, int)> { (cell[0], cell[1], cell[2]) };
            bool kept = c.ValidCellForTest(cell, front); Assert.True(kept);
            if (other.EndsWith("slant")) front.Add(TetCdtDelaunay.Face(cell, 3));
            if (other.StartsWith("next")) { var (p, q, r) = TetCdtDelaunay.Face(cell, 1); front.Add(valid ? (p, q, r) : (p, r, q)); }
            else if (face.Count == 3) front.Add((face[0] + F, face[1] + F, face[2] + F));
            Assert.Equal(valid, c.ValidCellForTest(cell, front));
        }

        [Fact]
        public void PointsOnFlatFacesOfTheLatticeAreRecovered()
        {
            // many cospherical points: a grid block, every face cut into a grid with one diagonal direction
            var gen = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)), EdgeVertices = 4 }; DMesh3 m = gen.Generate().MakeDMesh();
            AssertKept(Run(m)); AssertKept(Run(m, t => t.Improve = false));
            Assert.Null(Cdt(Welded(m)).Verify());
        }
        static DMesh3 Welded(DMesh3 m)
        {
            var r = new DMesh3(); var id = new Dictionary<Vector3d, int>();
            int Id(int v) { Vector3d p = m.GetVertex(v); if (!id.TryGetValue(p, out int i)) id[p] = i = r.AppendVertex(p); return i; }
            foreach (int t in m.TriangleIndices()) { Index3i i = m.GetTriangle(t); r.AppendTriangle(Id(i.a), Id(i.b), Id(i.c)); }
            return r;
        }

        [Theory, InlineData(1), InlineData(2), InlineData(3), InlineData(4)]
        public void CubesWithRandomDiagonalsAreFilled(int seed)
        {
            // eight and more points on one sphere everywhere: the diagonals of the squares decide between equal triangulations
            var rnd = new Random(seed); var cells = new List<(int x, int y, int z)>();
            // (a staircase of columns: no two cells meet in an edge or a corner alone)
            int[] h = { 3, 2, 1, 2, 1, 1 }; for (int i = 0; i < 6; ++i) for (int k = 0; k < h[i]; ++k) cells.Add((i % 3, i / 3, k));
            MeshTetrahedralization tm = Run(Cubes(cells, rnd), t => t.Improve = seed % 2 == 0); AssertKept(tm, 10);
            // an edge has to be there for two insertion orders: with one order alone the diagonals need fewer points
            Assert.Equal(new[] { 23, 21, 20, 20 }[seed - 1], tm.Counts["edge_splits"]);
        }

        [Theory, InlineData(0.1), InlineData(0.7), InlineData(1 / 3.0)]
        public void SplitPointsOnFlatFacesAreFoundWithLongMantissas(double scale)
        {
            // the caps are flat boxes (one z) and the approximation of a split point (integers over an integer, both rounded) may be a bit beside that z
            DMesh3 m = Fan(0.12, 1.3, 0.5, 3); MeshTransforms.Scale(m, scale); MeshTransforms.Translate(m, new Vector3d(0.3, 0.1, 0.9)); MeshTetrahedralization tm = Run(m, t => t.Improve = false);
            AssertKept(tm); Assert.True(tm.Counts["edge_splits"] > 20);
        }

        [Theory, InlineData(0.12, 1.3, 77), InlineData(0.12, 2.6, 31), InlineData(0.03, 2.6, 43)]
        public void SharpBladesOfDifferentLengthsAreFilled(double angle, double ratio, int splits)
        {
            // edges that leave a corner at 2 to 7 degrees: shells of the same radius keep the points apart (halving needs 54 and 72 points for the last two)
            MeshTetrahedralization tm = Run(Fan(angle, ratio, 0.5, 3), t => t.Improve = false); AssertKept(tm); Assert.Equal(splits, tm.Counts["edge_splits"]);
        }

        [Fact]
        public void ATetThatRoundingFlattens_IsRefused()
        {
            // at 2^53 the doubles are 2 apart: the middle of an edge of length 2 has none
            DMesh3 m = Box(0, 0, 0, 2, 4, 2); double far = Math.Pow(2, 53); foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) + new Vector3d(far, far, far));
            AssertRefused(Run(m), MeshTetrahedralization.TetStatus.SurfaceNotKept, "flat or inverted after rounding");
        }

        [Fact]
        public void RandomStarShapesAreFilled()
        {
            int recovered = 0;
            for (int seed = 0; seed < 12; ++seed) {
                var rnd = new Random(seed); var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 4 }; DMesh3 m = Welded(gen.Generate().MakeDMesh());
                foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, m.GetVertex(v) * (0.5 + rnd.NextDouble()));
                MeshTetrahedralization tm = Run(m, t => t.Improve = seed % 4 == 0);
                AssertKept(tm); recovered += (int)tm.Counts["facets_recovered"];
            }
            Assert.True(recovered > 0, "no facet needed the hole filling");
        }

        // ---- the recut ----

        [Fact]
        public void RecutFlipsFlatFacesAndSplitsNeedles()
        {
            DMesh3 m = Shape("needles"); double before = SignedVolume(m);
            var r = new TetSurfaceRecut(m.VertexIndices().Select(v => m.GetVertex(v)), m.TriangleIndices().Select(t => m.GetTriangle(t)), 1e-6);
            r.Flip(); Assert.True(r.Flips > 0); Assert.True(r.SplitNeedles(4, 5000)); Assert.True(r.Splits > 0);
            DMesh3 after = Mesh(r.Vertices, r.Triangles.SelectMany(t => new[] { t.a, t.b, t.c }));
            Assert.True(after.IsClosed()); Assert.Equal(before, SignedVolume(after), 12);
            foreach (int t in after.TriangleIndices()) { var e = new Vector3d[3]; after.GetTriVertices(t, ref e[0], ref e[1], ref e[2]); double[] l = { e[0].Distance(e[1]), e[1].Distance(e[2]), e[2].Distance(e[0]) }; Assert.True(l.Max() <= 4 * l.Min()); }
            Assert.False(new TetSurfaceRecut(m.VertexIndices().Select(v => m.GetVertex(v)), m.TriangleIndices().Select(t => m.GetTriangle(t)), 1e-6).SplitNeedles(4, 3));
            // a fold sharper than the tolerance stays
            DMesh3 box = Shape("box"); var b = new TetSurfaceRecut(box.VertexIndices().Select(v => box.GetVertex(v)), box.TriangleIndices().Select(t => box.GetTriangle(t)), 1e-6); b.Flip(); Assert.Equal(0, b.Flips);
        }

        [Fact]
        public void ARetryThatEndsBelowTheTargetIsNotKept()
        {
            // a target that no mesh reaches: the second mesh, with its needles split, exists, and still the first one counts
            void set(MeshTetrahedralization t) { t.KeepSurfacePercentileDegrees = 65; t.KeepSurfaceMinGrowth = 50; t.KeepSurfaceGrowth = 0; }
            DMesh3 m = Fan(0.12, 1.3, 0.5, 2); MeshTetrahedralization tm = Run(m, set); AssertKept(tm);
            Assert.Equal(1, tm.Counts["keep_surface_retry"]); Assert.False(tm.Counts.ContainsKey("keep_surface_retry_kept")); Assert.Equal(0, tm.Counts["surface_splits"]);
        }

        [Fact]
        public void TheVolumeCheckHoldsHereToo_WithoutFinerTries()
        {
            // a recut without its limit takes a third of the plate away: refused after one run, a finer wrap does not exist here
            double[] x = { 1, -0.3, -0.2, 1, -1, -0.1, 0.1, -1 }; const double thickness = 1e-6; var v = new List<Vector3d>();
            for (int k = 0; k < 2; ++k) for (int i = 0; i < 4; ++i) v.Add(new Vector3d(x[2 * i], x[2 * i + 1], 0) * (1 + 10 * k * thickness) + new Vector3d(0, 0, k * thickness));
            DMesh3 m = Mesh(v, new[] { 0, 2, 1, 4, 5, 6, 0, 3, 2, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7 });
            MeshTetrahedralization tm = Run(m, t => { t.Improve = false; t.KeepSurfaceMaxVolumeChange = 1; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, tm.Status); Assert.NotNull(tm.Result); Assert.False(tm.Counts.ContainsKey("fidelity_retries"));
            Assert.DoesNotContain("RelativeAlpha", tm.Error);          // no advice that has no effect here
        }

        [Fact]
        public void HollowSpacesStayEmpty_AlsoWithFillEnclosedCavities()
        {
            DMesh3 m = Shape("hollow"); MeshTetrahedralization tm = Run(m, t => t.FillEnclosedCavities = true);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); Assert.Equal(TetMeshFidelity.TopologyResult.Same, tm.Fidelity.Topology); Assert.InRange(tm.Fidelity.VolumeError, 0, 1e-9);
        }

        [Fact]
        public void TheFlipsOfAPartShareItsVolumeLimit()
        {
            // a cone over a slanted grid cut along the long diagonals, every cell with one lifted corner: 16 flips that change the volume by h / 6 each
            const int n = 4; const double h = 1e-3; var v = new List<Vector3d>(); var t = new List<Index3i>();
            for (int y = 0; y <= n; ++y) for (int x = 0; x <= n; ++x) v.Add(new Vector3d(x + 0.4 * y, y, x % 2 == 1 && y % 2 == 1 ? h : 0));
            for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) { int a = y * (n + 1) + x; t.Add(new Index3i(a, a + 1, a + n + 2)); t.Add(new Index3i(a, a + n + 2, a + n + 1)); }
            var ring = Enumerable.Range(0, n).Concat(Enumerable.Range(0, n).Select(y => y * (n + 1) + n)).Concat(Enumerable.Range(0, n).Select(x => v.Count - 1 - x)).Concat(Enumerable.Range(0, n).Select(y => (n - y) * (n + 1))).ToArray();
            for (int i = 0; i < ring.Length; ++i) t.Add(new Index3i(ring[(i + 1) % ring.Length], ring[i], v.Count)); v.Add(new Vector3d(n / 2, n / 2, -3));
            double volume = t.Sum(x => v[x.a].Dot(v[x.b].Cross(v[x.c]))) / 6; Assert.InRange(volume, 15.9, 16.1);
            foreach (var (limit, flips) in new[] { (1.0, 16), (3.5 * h / 6 / volume, 3), (0.5 * h / 6 / volume, 0) }) { var r = new TetSurfaceRecut(v, t, 0.01, limit); r.Flip(); Assert.Equal(flips, r.Flips); }
            // far from the origin the volume of a part is as exact
            var far = new TetSurfaceRecut(v.Select(p => p + new Vector3d(1 << 20, 1 << 21, 1 << 22)), t, 0.01, 3.5 * h / 6 / volume); far.Flip(); Assert.Equal(3, far.Flips);
            // split points belong to the part of their edge: a tiny tet that comes first changes nothing
            var tiny = new[] { new Vector3d(0, 0, 50), new Vector3d(1e-3, 0, 50), new Vector3d(0, 1e-3, 50), new Vector3d(0, 0, 50.001) }; var faces = new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(0, 3, 2) };
            var two = new TetSurfaceRecut(tiny.Concat(v.Select(p => new Vector3d(9 * p.x, p.y, p.z))), faces.Concat(t.Select(x => new Index3i(x.a + 4, x.b + 4, x.c + 4))), 0.01, 1); two.Flip(); Assert.True(two.SplitNeedles(4, 500));
            Assert.True(two.Splits > 0); Assert.Equal(two.Vertices.Count, two.part.Count); Assert.Single(two.part.Take(4).Distinct()); Assert.Single(two.part.Skip(4).Distinct()); Assert.NotEqual(two.part[0], two.part[4]);
        }

        [Fact]
        public void ARecutThatMakesFacesCrossIsDropped()
        {
            // the limit of the volume usually prevents this, so it is lifted here: two wavy faces 1e-8 apart, the waves 1e-6 high and cut the same way: Delaunay flips differ where the upper grid is moved sideways
            const int n = 6; var v = new List<Vector3d>(); var t = new List<int>();
            for (int k = 0; k < 2; ++k) for (int y = 0; y <= n; ++y) for (int x = 0; x <= n; ++x) {
                bool edge = x == 0 || y == 0 || x == n || y == n; int i = y * (n + 1) + x;
                v.Add(new Vector3d((x + (edge ? 0 : 0.01 * k * ((x + y) % 2 * 2 - 1))) / n, (double)y / n, 1e-8 * k + (edge ? 0 : 1e-6 * (((x * 7 + y * 3) % 5) / 4.0 - 0.5))));
            }
            int up = (n + 1) * (n + 1);
            for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) { int a = y * (n + 1) + x, b = a + 1, c = a + n + 1, d = c + 1; t.AddRange(new[] { a, d, b, a, c, d, up + a, up + b, up + d, up + a, up + d, up + c }); }
            var ring = Enumerable.Range(0, n).Concat(Enumerable.Range(0, n).Select(y => y * (n + 1) + n)).Concat(Enumerable.Range(0, n).Select(x => up - 1 - x)).Concat(Enumerable.Range(0, n).Select(y => (n - y) * (n + 1))).ToArray();
            for (int i = 0; i < ring.Length; ++i) { int a = ring[i], b = ring[(i + 1) % ring.Length]; t.AddRange(new[] { a, b, up + b, a, up + b, up + a }); }
            DMesh3 m = Mesh(v, t); Assert.True(m.IsClosed());
            MeshTetrahedralization tm = Run(m, x => { x.Improve = false; x.KeepSurfaceMaxVolumeChange = 1; });
            Assert.True(tm.Counts.ContainsKey("surface_recut_dropped"), tm.Status + " " + tm.Error + " " + string.Join(" ", tm.Counts));
            Assert.Null(TetMeshQuality.NotValidReason(tm.Result)); Assert.Equal(Math.Abs(SignedVolume(m)), Volume(tm.Result), 14);
        }
    }
}
