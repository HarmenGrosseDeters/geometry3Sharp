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
    /// #3297: MeshTetrahedralization.KeepInputSurface, the tets fill the input itself (docs/design/TET_KEEP_SURFACE.md). Every success is checked for a valid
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
            return new[] { ("empty", "no triangles"), ("open", "open"), ("one triangle flipped", "consistently"), ("crossing boxes", "cross"), ("corner in a face", "cross"), ("box on a face", "cross"), ("box on a face at 0", "cross"), ("shared part of an edge", "cross"),
                ("star in a plane", "cross"), ("doubled sheet", "cross"), ("nan", "not finite"), ("too many", "KeepSurfaceMaxVertices"), ("range", "400 bits") }.Select(r => new object[] { r.Item1, r.Item2 });
        }
        [Theory, MemberData(nameof(Refusals))]
        public void RefusesWithAReason(string name, string reason)
        {
            DMesh3 m = Box(0, 0, 0, 1, 1, 1); int max = 400;
            switch (name) {
                case "empty": m = new DMesh3(); break;
                case "open": m = Open(); break;
                case "one triangle flipped": m = new DMesh3(); { DMesh3 b = Box(0, 0, 0, 1, 1, 1); foreach (int v in b.VertexIndices()) m.AppendVertex(b.GetVertex(v)); foreach (int t in b.TriangleIndices()) { Index3i i = b.GetTriangle(t); Assert.True((t == 5 ? m.AppendTriangle(i.a, i.c, i.b) : m.AppendTriangle(i.a, i.b, i.c)) >= 0); } } break;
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
                Assert.Equal(TetCdtPoint.CompareDistance(mid, a, c) <= 0, TetCdtPoint.InDiametralBall(a, b, c));
                if (!TetCdtPoint.Collinear(a, b, c)) {
                    TetCdtPoint z = TetCdtPoint.Circumcentre(a, b, c);
                    Assert.Equal(0, TetCdtPoint.CompareDistance(z, a, b)); Assert.Equal(0, TetCdtPoint.CompareDistance(z, a, c)); Assert.Equal(0, TetCdtPoint.OrientExact(a, b, c, z));
// a point in the plane of a, b, c: the sphere through any fourth point meets the plane in their circle
                    TetCdtPoint q = TetCdtPoint.Lerp(a, TetCdtPoint.Lerp(b, c, rnd.Next(4), 3), 1 + rnd.Next(5), 3), up = TetCdtPoint.OffPlane(a, b, c);
                    Assert.Equal(TetCdtPoint.CompareDistance(z, q, a), TetCdtPoint.Orient(a, b, c, up) * TetCdtPoint.InSphere(a, b, c, up, q));
                }
            }
            Assert.True(zeroO > 50 && zeroS > 50, zeroO + " and " + zeroS + " ties");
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
            for (int n = 0; n < 2000; ++n) { BigInteger r = ExactMeshTetCdt.ISqrt(n); Assert.True(r * r <= n && (r + 1) * (r + 1) > n); }
            BigInteger big = BigInteger.Pow(10, 90) + 7; Assert.Equal(big, ExactMeshTetCdt.ISqrt(big * big)); Assert.Equal(big - 1, ExactMeshTetCdt.ISqrt(big * big - 1));
        }

        static ExactMeshTetCdt Cdt(DMesh3 m)
        {
            var pts = MeshTetrahedralization.to_integers(m.VertexIndices().Select(v => m.GetVertex(v)).ToList(), out _);
            var c = new ExactMeshTetCdt(pts, m.TriangleIndices().Select(t => m.GetTriangle(t)), 20000, () => false); c.Compute();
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
        public void ARecutThatMakesFacesCrossIsDropped()
        {
            // two wavy faces 1e-8 apart, the waves 1e-6 high and cut the same way: Delaunay flips differ where the upper grid is moved sideways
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
            MeshTetrahedralization tm = Run(m, x => x.Improve = false);
            Assert.True(tm.Counts.ContainsKey("surface_recut_dropped"), tm.Status + " " + tm.Error + " " + string.Join(" ", tm.Counts));
            Assert.Null(TetMeshQuality.NotValidReason(tm.Result)); Assert.Equal(Math.Abs(SignedVolume(m)), Volume(tm.Result), 14);
        }
    }
}
