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
        // 11 the skirt folded back under the hole, by almost 180 degrees
        static DMesh3 Case(int kind, int seed, int n)
        {
            var r = new Random(seed);
            double uneven = kind == 0 || kind == 5 || kind == 8 ? 0 : kind == 1 ? 1e-10 : kind == 2 ? 1e-6 : kind == 3 ? 0.01 : 0.7;
            var p = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n, rad = kind == 5 ? (i % 2 == 0 ? 1 : 0.4) : kind == 6 ? 0.5 + r.NextDouble() : 1;
                p[i] = new Vector3d(rad * Math.Cos(t), rad * Math.Sin(t), uneven * (kind == 7 ? Math.Cos(2 * t) : r.NextDouble() - 0.5));
                if (kind == 8) p[i] = i < n / 2 ? new Vector3d(i, 0, 0) : new Vector3d(n - 1 - i, 2 + (i % 3 == 0 ? 1 : 0), 0);
            }
            if (kind == 9) return Skirt(p, r, (seed % 5 - 2) * 0.3, Math.Pow(10, 5 + seed % 4 * 0.25));
            if (kind == 11) return Skirt(p.Select(q => new Vector3d(q.x, q.y, 1e-9 * q.z)).ToArray(), r, -0.5, Math.Pow(10, -7 - seed % 3));
            DMesh3 m = Skirt(p, r, (seed % 5 - 2) * 0.3);
            for (int i = 0; kind == 10 && i < n; i += 3) m.SetVertex(n + i, m.GetVertex((i + n - 1) % n));
            return m;
        }

        static EdgeLoop Loop(DMesh3 m) => new MeshBoundaryLoops(m).First(l => l.Vertices.Contains(0));

        static double Angle(Vector3d a, Vector3d b) => LiepaHoleFill.NormalAngleR(a, b);

        // the table with the exact angles of every candidate; null: no triangulation
        static List<Index3i> Plain(DMesh3 m, int[] V, bool avoidDegenerate, out double angle, out bool skippedDegenerate)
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

        static string Key(Index3i t) { var a = new[] { t.a, t.b, t.c }; int k = Array.IndexOf(a, a.Min()); return $"{a[k]} {a[(k + 1) % 3]} {a[(k + 2) % 3]}"; }

        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)] [InlineData(5)] [InlineData(6)] [InlineData(7)] [InlineData(8)] [InlineData(9)] [InlineData(10)] [InlineData(11)]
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
                    var c = new DMesh3(m);
                    var f = new LiepaHoleFill(c, Loop(c)) { CheckFill = false, AvoidMeshIntersections = false, AvoidDegenerate = avoidDegenerate };
                    bool ok = f.Apply();
                    Assert.Equal(want != null, ok);
                    if (!ok) { ++failed; Assert.Equal(skipped, f.FailureReason == LiepaHoleFill.NoCleanTriangulation); continue; }
                    Assert.Equal(want.Select(Key).OrderBy(x => x), f.FillTriangles.Select(t => Key(c.GetTriangle(t))).OrderBy(x => x));
                    Assert.Equal(angle, f.MaxDihedralAngle);
                }
            }
            if (kind == 9) Assert.True(failed > 5 && second > failed, $"{failed} {second}");      // (both ends of the second table)
        }

        static bool HasDegenerate(DMesh3 m, List<Index3i> tris)
        {
            HoleFillDegenerate limit = HoleFillDegenerate.Of(m);
            return tris.Any(t => limit.Below(m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c)));
        }

        // with the exact angles of every candidate a loop of 374 vertices takes 22 s
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(3)] [InlineData(4)] [InlineData(5)] [InlineData(6)] [InlineData(7)]
        public void FewCandidates_NeedTheirExactAngles(int kind)
        {
            const int n = 200;
            DMesh3 m = Case(kind, 1, n);
            var f = new LiepaHoleFill(m, Loop(m)) { CheckFill = false, AvoidMeshIntersections = false };
            Assert.True(f.Apply(), f.FailureReason);
            long candidates = (long)n * (n - 1) * (n - 2) / 6;
            Assert.True(f.ExactAngles < candidates / 5, $"kind {kind}: {f.ExactAngles} of {candidates}");
            Assert.True(f.ExactAngles >= n * (n - 1) / 2 - 2 * n);
        }
    }
}
