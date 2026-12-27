using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: LiepaHoleFill works out the exact angles only of the candidates that could win. The triangulation, its angle and the failure
    // reason have to be those of the plain table below, which works them out for every candidate
    public class LiepaHoleFillAngleSkipTests
    {
        // a loop with a skirt of triangles below it
        static DMesh3 Skirt(Vector3d[] p, Random r, double lean, double depth = 1)
        {
            var m = new DMesh3();
            int n = p.Length;
            Vector3d c = Vector3d.Zero;
            foreach (Vector3d q in p) c += q / n;
            foreach (Vector3d q in p) m.AppendVertex(q);
            foreach (Vector3d q in p) m.AppendVertex(c + (1 + lean) * (q - c) + new Vector3d(0, 0, -depth * (1 + 0.2 * r.NextDouble())));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + i, n + j);
                m.AppendTriangle(i, n + j, j);
            }
            return m;
        }

        // 0 flat circle, 1 to 4 more and more uneven circles, 5 flat star, 6 wild, 7 saddle, 8 flat comb of points on a grid (points on lines),
        // 9 a tiny loop on a long tube (many triangles below the degenerate area of the mesh), 10 triangles without a normal at the loop,
        // 11 the skirt folded back under the hole, by almost 180 degrees, 13 an upright skirt whose angles differ by about the tolerance (chains of near ties)
        static DMesh3 Case(int kind, int seed, int n)
        {
            var r = new Random(seed);
            double uneven = kind == 0 || kind == 5 || kind == 8 ? 0 : kind == 1 ? 1e-10 : kind == 13 ? 3e-9 : kind == 2 ? 1e-6 : kind == 3 ? 0.01 : 0.7;
            var p = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n, rad = kind == 5 ? (i % 2 == 0 ? 1 : 0.4) : kind == 6 ? 0.5 + r.NextDouble() : 1;
                p[i] = new Vector3d(rad * Math.Cos(t), rad * Math.Sin(t), uneven * (kind == 7 ? Math.Cos(2 * t) : r.NextDouble() - 0.5));
                if (kind == 8) p[i] = i < n / 2 ? new Vector3d(i, 0, 0) : new Vector3d(n - 1 - i, 2 + (i % 3 == 0 ? 1 : 0), 0);
            }
            if (kind == 9) return Skirt(p, r, (seed % 5 - 2) * 0.3, Math.Pow(10, 5 + seed % 4 * 0.25));
            if (kind == 11) return Skirt(p.Select(q => new Vector3d(q.x, q.y, 1e-9 * q.z)).ToArray(), r, -0.5, Math.Pow(10, -7 - seed % 3));
            DMesh3 m = Skirt(p, r, kind == 13 ? 0 : (seed % 5 - 2) * 0.3);
            for (int i = 0; kind == 10 && i < n; i += 3) m.SetVertex(n + i, m.GetVertex((i + n - 1) % n));
            return m;
        }

        static EdgeLoop Loop(DMesh3 m) => new MeshBoundaryLoops(m).First(l => l.Vertices.Contains(0));

        static double Angle(Vector3d a, Vector3d b) => LiepaHoleFill.NormalAngleR(a, b);

        // the table with the exact angles of every candidate; null: no triangulation
        static List<Index3i> Plain(DMesh3 m, int[] V, bool avoidDegenerate, out double angle, out bool skippedDegenerate, Func<Index3i, bool> meets = null)
        {
            int n = V.Length;
            double Unit(double x) => Math.Pow(2, -Math.Floor(Math.Log(x, 2) + 1e-12));      // (an exact power of two for the sizes here)
            Vector3d o = m.GetVertex(V[0]);
            double extent = V.Max(v => { Vector3d d = m.GetVertex(v) - o; return Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z))); });
            Vector3d[] P = V.Select(v => (m.GetVertex(v) - o) * Unit(extent)).ToArray();
            Vector3d[] ext = V.Select((v, k) => LiepaHoleFill.UnitTriNormal(m, m.GetEdgeT(m.FindEdge(v, V[(k + 1) % n])).a)).ToArray();
            var A = new double[n, n]; var R = new double[n, n]; var S = new double[n, n]; var N = new Vector3d[n, n]; var C = new int[n, n];
            HoleFillDegenerate limit = HoleFillDegenerate.Of(m);
            skippedDegenerate = false;
            const double tol = 1e-9;
            for (int d = 2; d < n; ++d)
                for (int i = 0; i + d < n; ++i) {
                    int j = i + d;
                    if (d < n - 1 && m.FindEdge(V[i], V[j]) >= 0) continue;
                    for (int k = i + 1; k < j; ++k) {
                        if ((k - i > 1 && C[i, k] == 0) || (j - k > 1 && C[k, j] == 0)) continue;
                        Vector3d ab = P[j] - P[i], ac = P[k] - P[i];
                        double big = new[] { ab.x, ab.y, ab.z, ac.x, ac.y, ac.z }.Max(x => Math.Abs(x));
                        if (big == 0) continue;
                        double u = Unit(big);
                        ab *= u; ac *= u;
                        Vector3d w = ab.Cross(ac);
                        double e = Math.Max(ab.LengthSquared, Math.Max((ac - ab).LengthSquared, ac.LengthSquared)), len = w.LengthSquared;
                        if (!(len > 1e-8 * 1e-8 * e * e)) continue;
                        if (avoidDegenerate && limit.Below(m.GetVertex(V[i]), m.GetVertex(V[j]), m.GetVertex(V[k]))) { skippedDegenerate = true; continue; }
                        len = Math.Sqrt(len);
                        w /= len;
                        double area = 0.5 * len / u / u, shape = e / (0.5 * len);
                        double ang = Math.Max(Angle(w, k - i == 1 ? ext[i] : N[i, k]), Angle(w, j - k == 1 ? ext[k] : N[k, j]));
                        if (k - i > 1) { ang = Math.Max(ang, A[i, k]); area += R[i, k]; shape = Math.Max(shape, S[i, k]); }
                        if (j - k > 1) { ang = Math.Max(ang, A[k, j]); area += R[k, j]; shape = Math.Max(shape, S[k, j]); }
                        if (d == n - 1) ang = Math.Max(ang, Angle(w, ext[n - 1]));
                        bool wins = C[i, j] == 0 || ang < A[i, j] - tol
                            || (!(ang > A[i, j] + tol) && (area < R[i, j] * (1 - tol) || (!(area > R[i, j] * (1 + tol)) && shape < S[i, j] * (1 - tol))));
                        if (wins && meets != null && meets(new Index3i(V[i], V[j], V[k]))) continue;
                        if (wins) { A[i, j] = ang; R[i, j] = area; S[i, j] = shape; N[i, j] = w; C[i, j] = k; }
                    }
                }
            angle = A[0, n - 1];
            if (C[0, n - 1] == 0) return null;
            var tris = new List<Index3i>();
            void Collect(int i, int j)
            {
                if (j - i < 2) return;
                tris.Add(new Index3i(V[i], V[j], V[C[i, j]]));
                Collect(i, C[i, j]); Collect(C[i, j], j);
            }
            Collect(0, n - 1);
            return tris;
        }

        // The first limit on the angles, for a fill whose largest one is this: the usual one, none (the whole table at once), and limits so close to the angle
        // that some of the triangles that tie with the best ones are above them
        static double[] Limits(double angle) => new[] { double.NaN, 10, angle, angle + 3e-10, angle + 8e-10, angle - 0.2 + 3e-10 };

        static string Key(Index3i t) { var a = new[] { t.a, t.b, t.c }; int k = Array.IndexOf(a, a.Min()); return $"{a[k]} {a[(k + 1) % 3]} {a[(k + 2) % 3]}"; }

        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)] [InlineData(6)] [InlineData(7)] [InlineData(8)] [InlineData(9)] [InlineData(10)] [InlineData(11)] [InlineData(13)]
        public void TheFill_IsThatOfThePlainTable(int kind)
        {
            int failed = 0, second = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 m = Case(kind, seed, 4 + seed % 27);
                EdgeLoop l = Loop(m);
                foreach (bool avoidDegenerate in new[] { false, true }) {
                    List<Index3i> want = Plain(m, l.Vertices, false, out double angle, out bool skipped);
                    if (avoidDegenerate && want != null && HasDegenerate(m, want)) {       // (the second table is made only then)
                        want = Plain(m, l.Vertices, true, out angle, out skipped);
                        ++second;
                    }
                    foreach (double firstLimit in Limits(angle)) {
                    var c = new DMesh3(m);
                    var f = new LiepaHoleFill(c, Loop(c)) { CheckFill = false, AvoidMeshIntersections = false, AvoidDegenerate = avoidDegenerate, LimitFrom = 3, FirstLimit = firstLimit };
                    bool ok = f.Apply();
                    Assert.Equal(want != null, ok);
                    if (!ok) { failed += firstLimit == 10 ? 1 : 0; Assert.Equal(skipped, f.FailureReason == LiepaHoleFill.NoCleanTriangulation); continue; }
                    Assert.Equal(want.Select(Key).OrderBy(x => x), f.FillTriangles.Select(t => Key(c.GetTriangle(t))).OrderBy(x => x));
                    Assert.Equal(angle, f.MaxDihedralAngle);
                    }
                }
            }
            if (kind == 9) Assert.True(failed > 5 && second > failed, $"{failed} {second}");      // (both ends of the second table)
        }

        // a mesh around and across the hole: the candidates that meet it are out. The table must be the one that tests every candidate against every triangle
        [Theory]
        [InlineData(0, 0)] [InlineData(0, 6)] [InlineData(3, 6)] [InlineData(4, 0)] [InlineData(4, 10)] [InlineData(5, 0)] [InlineData(5, 4)] [InlineData(6, 0)] [InlineData(6, 6)]
        [InlineData(7, 6)] [InlineData(8, 0)] [InlineData(8, 4)] [InlineData(9, 0)] [InlineData(9, 6)] [InlineData(11, 0)] [InlineData(12, 0)] [InlineData(12, 3)] [InlineData(13, 4)]
        public void WithTheMeshInTheWay_TheFillIsThatOfThePlainTable(int kind, int pieces)
        {
            int rejected = 0, none = 0, filled = 0;
            for (int seed = 0; seed < 40; ++seed) {
                DMesh3 m = kind == 12 ? FlatPlate(seed) : Case(kind, seed, 5 + seed % 20);
                EdgeLoop Rim(DMesh3 a) => kind == 12 ? new MeshBoundaryLoops(a).First(l => !l.Vertices.Contains(0) && l.VertexCount > 3) : Loop(a);
                int[] V = Rim(m).Vertices;
                // small triangles that touch nothing of the skirt by their vertices, some of them flat in the plane of the hole
                var r = new Random(1000 + seed);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int v in V) box.Contain(m.GetVertex(v));
                double size = box.DiagonalLength;
                for (int k = 0; k < (seed % 4 == 0 ? 0 : pieces); ++k) {
                    // (on every other mesh near the corners of the box, so that some flat holes stay open for a fill)
                    double u = r.NextDouble(), w = r.NextDouble();
                    if (seed % 2 == 0) { u = u < 0.5 ? 0.1 * u : 1 - 0.1 * u; w = w < 0.5 ? 0.1 * w : 1 - 0.1 * w; }
                    Vector3d at = new Vector3d(box.Min.x + u * box.Width, box.Min.y + w * box.Height, 0);
                    Vector3d Off() => (kind == 9 ? 0.4 : 0.05) * size * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, k % 3 == 0 ? 0 : r.NextDouble() - 0.5);
                    m.AppendTriangle(m.AppendVertex(at + Off()), m.AppendVertex(at + Off()), m.AppendVertex(at + Off()));
                }
                bool met = false;
                bool Meets(Index3i c)
                {
                    var T = new Triangle3d(m.GetVertex(c.a), m.GetVertex(c.b), m.GetVertex(c.c));
                    foreach (int t in m.TriangleIndices()) {
                        Index3i it = m.GetTriangle(t);
                        var U = new Triangle3d(m.GetVertex(it.a), m.GetVertex(it.b), m.GetVertex(it.c));
                        if (!ExactTriangleIntersection.IsDegenerate(ref U) && ExactTriangleIntersection.IntersectsBeyondShared(c, ref T, it, ref U)) { ++rejected; return met = true; }
                    }
                    return false;
                }
                foreach (bool avoidDegenerate in new[] { false, true }) {
                    met = false;
                    List<Index3i> want = Plain(m, V, false, out double angle, out bool skipped, Meets);
                    if (avoidDegenerate && want != null && HasDegenerate(m, want) && !HasDegenerate(m, m.Triangles().ToList()))
                        want = Plain(m, V, true, out angle, out skipped, Meets);
                    foreach (double firstLimit in Limits(angle)) {
                    var c = new DMesh3(m);
                    var f = new LiepaHoleFill(c, Rim(c)) { CheckFill = false, AvoidDegenerate = avoidDegenerate, LimitFrom = 3, FirstLimit = firstLimit };
                    bool ok = f.Apply();
                    Assert.False(f.AvoidanceStopped);
                    Assert.True(want != null == ok, $"seed {seed}");
                    if (!ok) { ++none; Assert.Equal(met, f.FailureReason == "the fill intersects the mesh or folds over the loop"); continue; }
                    ++filled;
                    Assert.Equal(want.Select(Key).OrderBy(x => x), f.FillTriangles.Select(t => Key(c.GetTriangle(t))).OrderBy(x => x));
                    Assert.Equal(angle, f.MaxDihedralAngle);
                    }
                }
            }
            Assert.True(filled > 0 && (pieces == 0 || rejected > 0), $"{filled} {none} {rejected}");
        }

        // both diagonals of a square hole run through a triangle that stands in it: no triangulation, whatever the limits, and the mesh is the reason
        [Theory]
        [InlineData(double.NaN)] [InlineData(10)]
        public void WithEveryDiagonalBlocked_TheMeshIsTheReason(double firstLimit)
        {
            DMesh3 m = Case(0, 2, 4);
            m.AppendTriangle(m.AppendVertex(new Vector3d(-0.1, -0.05, -0.1)), m.AppendVertex(new Vector3d(0.1, 0.05, -0.1)), m.AppendVertex(new Vector3d(0, 0.01, 0.2)));
            var f = new LiepaHoleFill(m, Loop(m)) { LimitFrom = 3, FirstLimit = firstLimit };
            Assert.False(f.Apply());
            Assert.Equal("the fill intersects the mesh or folds over the loop", f.FailureReason);
        }

        // a diagonal that runs through the mesh is out after one test, and a mesh triangle beside the candidate's plane or edges needs no exact test
        [Theory]
        [InlineData(0.1, 640)] [InlineData(0, 2400)]
        public void TheWork_IsFarBelowTheBound_OnALoopWithManyBlockedDiagonals(double waves, long most)
        {
            // a comb-like hole in a flat plate: most diagonals run through the plate
            const int S = 60;
            var m = new DMesh3();
            for (int j = 0; j <= 12; ++j) for (int i = 0; i <= S; ++i) m.AppendVertex(new Vector3d(i, j, waves * Math.Sin(i) * Math.Cos(j)));
            for (int j = 0; j < 12; ++j)
                for (int i = 0; i < S; ++i) {
                    if (i > 0 && i < S - 1 && (j == 1 || (j > 1 && j < 11 && i % 4 == 1))) continue;
                    int a = j * (S + 1) + i;
                    m.AppendTriangle(a, a + 1, a + S + 2); m.AppendTriangle(a, a + S + 2, a + S + 1);
                }
            EdgeLoop hole = new MeshBoundaryLoops(m).First(l => !l.Vertices.Contains(0));
            var f = new LiepaHoleFill(m, hole);
            Assert.True(f.Apply(), f.FailureReason);
            Assert.False(f.AvoidanceStopped);
            Assert.True(f.AvoidanceWork / hole.VertexCount < most, $"{f.AvoidanceWork / hole.VertexCount}");
        }

        // a test against the mesh is hardly ever made again in the next round
        [Theory]
        [InlineData(4)] [InlineData(6)] [InlineData(7)]
        public void TheRounds_NeedFewerTests(int kind)
        {
            DMesh3 m = Case(kind, 1, 90);
            var whole = new LiepaHoleFill(new DMesh3(m), Loop(m)) { CheckFill = false, LimitFrom = 91 };
            var rounds = new LiepaHoleFill(new DMesh3(m), Loop(m)) { CheckFill = false };
            Assert.True(whole.Apply() && rounds.Apply());
            Assert.Equal(whole.MaxDihedralAngle, rounds.MaxDihedralAngle);
            Assert.True(2 * rounds.AvoidanceWork < whole.AvoidanceWork * (kind == 6 ? 1.3 : 1), $"{rounds.AvoidanceWork} {whole.AvoidanceWork}");
        }

        // a flat plate of squares with an uneven hole: the mesh around it lies in the plane of the candidates
        static DMesh3 FlatPlate(int seed)
        {
            var r = new Random(seed);
            var m = new DMesh3();
            const int S = 9;
            for (int j = 0; j <= S; ++j) for (int i = 0; i <= S; ++i) m.AppendVertex(new Vector3d(i + 0.3 * r.NextDouble(), j + 0.3 * r.NextDouble(), 0));
            var open = new HashSet<Index2i> { new Index2i(4, 4) };
            while (open.Count < 5 + seed % 6) {
                Index2i c = open.ElementAt(r.Next(open.Count)), d = r.Next(2) == 0 ? new Index2i(c.a + (r.Next(2) == 0 ? 1 : -1), c.b) : new Index2i(c.a, c.b + (r.Next(2) == 0 ? 1 : -1));
                if (d.a > 0 && d.a < S - 1 && d.b > 0 && d.b < S - 1) open.Add(d);
            }
            for (int j = 0; j < S; ++j)
                for (int i = 0; i < S; ++i) {
                    if (open.Contains(new Index2i(i, j))) continue;
                    int a = j * (S + 1) + i;
                    m.AppendTriangle(a, a + 1, a + S + 2); m.AppendTriangle(a, a + S + 2, a + S + 1);
                }
            return m;
        }

        // no claim of the quick test without the exact one: random pairs, pairs that share a corner or an edge, in space and in one plane
        [Fact]
        public void TheSeparatingPlanes_ClaimOnlyWhatIsTrue_AndMostOfIt()
        {
            var r = new Random(4081);
            int separate = 0, apart = 0;
            for (int n = 0; n < 60000; ++n) {
                bool flat = n % 2 == 0;
                int shared = n / 2 % 3;
                double thin = n % 5 == 0 ? 1e-7 : 1, near = Math.Pow(10, -(n % 7) * 2);
                Vector3d P() => new Vector3d(r.NextDouble(), thin * r.NextDouble(), flat ? 0 : near * r.NextDouble());
                var A = new Triangle3d(P(), P(), P()); var B = new Triangle3d(P(), P(), P());
                var ia = new Index3i(0, 1, 2); var ib = new Index3i(3, 4, 5);
                for (int k = 0; k < shared; ++k) { int x = (n + k) % 3, y = (n / 3 + 2 * k) % 3; B[y] = A[x]; ib[y] = x; }
                int c = r.Next(3);
                if (n % 11 == 0 && ib[c] > 2) B[c] = A[r.Next(3)];        // (the same place, another vertex)
                if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                bool meet = ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B);
                if (!meet) ++apart;
                if (new LiepaHoleFill.SeparatingPlanes(ref A).Separate(ia, ib, ref B)) { ++separate; Assert.False(meet, $"pair {n}: {shared} {flat} {thin} {near} {A.V0} {A.V1} {A.V2} | {B.V0} {B.V1} {B.V2}"); }
            }
            Assert.True(separate > 0.6 * apart && apart > 10000, $"{separate} of {apart}");
        }

        static bool HasDegenerate(DMesh3 m, List<Index3i> tris)
        {
            HoleFillDegenerate limit = HoleFillDegenerate.Of(m);
            return tris.Any(t => limit.Below(m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c)));
        }

        // with the exact angles of every candidate a loop of 374 vertices takes 22 s
        [Theory]
        [InlineData(0, 19800)] [InlineData(1, 19900)] [InlineData(3, 20500)] [InlineData(4, 4300)] [InlineData(5, 10400)] [InlineData(6, 12100)] [InlineData(7, 15500)]
        public void FewCandidates_NeedTheirExactAngles(int kind, long most)
        {
            const int n = 200;
            DMesh3 m = Case(kind, 1, n);
            var f = new LiepaHoleFill(new DMesh3(m), Loop(m)) { CheckFill = false, AvoidMeshIntersections = false, LimitFrom = n + 1 };
            Assert.True(f.Apply(), f.FailureReason);
            long candidates = (long)n * (n - 1) * (n - 2) / 6;
            Assert.True(f.ExactAngles < candidates / 5, $"kind {kind}: {f.ExactAngles} of {candidates}");
            Assert.True(f.ExactAngles >= n * (n - 1) / 2 - 2 * n);
            // and only of the parts below the limit
            var g = new LiepaHoleFill(new DMesh3(m), Loop(m)) { CheckFill = false, AvoidMeshIntersections = false };
            Assert.True(g.Apply(), g.FailureReason);
            Assert.True(g.ExactAngles < most, $"kind {kind}: {g.ExactAngles} of {f.ExactAngles}");
        }
    }
}
