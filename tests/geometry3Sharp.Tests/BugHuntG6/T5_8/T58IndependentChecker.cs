using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;

namespace geometry3Sharp.Tests.BugHuntG6.T5_8
{
    /// <summary>
    /// Completely independent checker for Wave T5-8 (10 classes across 4 groups):
    ///   1. TerrainVolumeDifference, TerrainGridTin, TerrainGreedyTIN, TerrainSafetyLines
    ///   2. ConvexHull3, MeshSweepCollision, ContinuousCollision
    ///   3. PassageWrap, PolyhedralCutCellMesher
    ///   4. IntrinsicTriangulation
    /// Shares ZERO algorithmic or exact-predicate code with geometry3Sharp:
    /// implements its own IEEE-754 BigInteger dyadic exact Orient2d/Orient3d/Volume,
    /// its own 2D polygon clipper & column-by-column volume integrator, its own brute-force
    /// time-stepping CCD & solid winding testers, and its own Snell-law unfolding verifier.
    /// </summary>
    public static class T58IndependentChecker
    {
        // =========================================================================
        // 0. Independent Exact Dyadic / Rational Arithmetic (System.Numerics.BigInteger)
        // =========================================================================

        public readonly struct IndDyadic
        {
            public readonly BigInteger M;
            public readonly int E; // value = M * 2^E

            public IndDyadic(BigInteger m, int e)
            {
                if (m.IsZero) { M = BigInteger.Zero; E = 0; }
                else { M = m; E = e; }
            }

            public static IndDyadic FromDouble(double v)
            {
                if (v == 0.0) return new IndDyadic(BigInteger.Zero, 0);
                if (double.IsNaN(v) || double.IsInfinity(v))
                    throw new ArgumentException("Non-finite double in IndDyadic");
                long bits = BitConverter.DoubleToInt64Bits(v);
                bool neg = bits < 0;
                int exp = (int)((bits >> 52) & 0x7FFL);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                BigInteger mant;
                int shift;
                if (exp == 0) {
                    mant = new BigInteger(frac);
                    shift = -1074;
                } else {
                    mant = new BigInteger(frac | (1L << 52));
                    shift = exp - 1075;
                }
                if (neg) mant = -mant;
                return new IndDyadic(mant, shift);
            }

            public static IndDyadic operator +(IndDyadic a, IndDyadic b)
            {
                if (a.M.IsZero) return b;
                if (b.M.IsZero) return a;
                if (a.E >= b.E) return new IndDyadic((a.M << (a.E - b.E)) + b.M, b.E);
                return new IndDyadic(a.M + (b.M << (b.E - a.E)), a.E);
            }

            public static IndDyadic operator -(IndDyadic a, IndDyadic b) => a + new IndDyadic(-b.M, b.E);
            public static IndDyadic operator *(IndDyadic a, IndDyadic b) => new IndDyadic(a.M * b.M, a.E + b.E);
            public int Sign => M.Sign;

            public (BigInteger Num, BigInteger Den) ToReducedFraction()
            {
                if (M.IsZero) return (BigInteger.Zero, BigInteger.One);
                if (E >= 0) return (M << E, BigInteger.One);
                BigInteger num = M;
                BigInteger den = BigInteger.One << (-E);
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
                return (num / g, den / g);
            }

            public double ToDouble()
            {
                if (M.IsZero) return 0.0;
                var (num, den) = ToReducedFraction();
                // Scale safely to double
                return (double)num / (double)den;
            }
        }

        public readonly struct IndRat
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den; // always > 0

            public IndRat(BigInteger n, BigInteger d)
            {
                if (d.IsZero) throw new DivideByZeroException();
                if (d.Sign < 0) { n = -n; d = -d; }
                if (n.IsZero) { Num = BigInteger.Zero; Den = BigInteger.One; }
                else {
                    BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(n), d);
                    Num = n / g; Den = d / g;
                }
            }

            public static IndRat Zero => new IndRat(BigInteger.Zero, BigInteger.One);
            public static IndRat FromDouble(double v)
            {
                var d = IndDyadic.FromDouble(v);
                var (n, dn) = d.ToReducedFraction();
                return new IndRat(n, dn);
            }
            public static IndRat operator +(IndRat a, IndRat b) => new IndRat(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            public static IndRat operator -(IndRat a, IndRat b) => new IndRat(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
            public static IndRat operator *(IndRat a, IndRat b) => new IndRat(a.Num * b.Num, a.Den * b.Den);
            public static IndRat operator /(IndRat a, IndRat b) => new IndRat(a.Num * b.Den, a.Den * b.Num);
            public int Sign => Num.Sign;
            public double ToDouble()
            {
                if (Num.IsZero) return 0.0;
                // Preserve high-magnitude accuracy using bit length scaling
                int nb = (int)BigInteger.Abs(Num).GetBitLength();
                int db = (int)Den.GetBitLength();
                int shift = Math.Max(nb, db) - 500;
                if (shift > 0) {
                    return (double)(Num >> shift) / (double)(Den >> shift);
                }
                return (double)Num / (double)Den;
            }
        }

        /// <summary>Exact sign of det([b-a, c-a]) in 2D using independent BigInteger dyadics.</summary>
        public static int ExactOrient2d(Vector2d a, Vector2d b, Vector2d c)
        {
            IndDyadic bax = IndDyadic.FromDouble(b.x) - IndDyadic.FromDouble(a.x);
            IndDyadic bay = IndDyadic.FromDouble(b.y) - IndDyadic.FromDouble(a.y);
            IndDyadic cax = IndDyadic.FromDouble(c.x) - IndDyadic.FromDouble(a.x);
            IndDyadic cay = IndDyadic.FromDouble(c.y) - IndDyadic.FromDouble(a.y);
            return (bax * cay - bay * cax).Sign;
        }

        /// <summary>
        /// Exact sign of det([b-a, c-a, d-a]) = ((b-a) x (c-a)) . (d-a).
        /// For an outward CCW triangle (a,b,c), strictly interior points have sign &lt; 0,
        /// coplanar points have sign == 0, strictly exterior points have sign &gt; 0.
        /// </summary>
        public static int ExactOrient3d(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            IndDyadic ax = IndDyadic.FromDouble(a.x), ay = IndDyadic.FromDouble(a.y), az = IndDyadic.FromDouble(a.z);
            IndDyadic bx = IndDyadic.FromDouble(b.x) - ax, by = IndDyadic.FromDouble(b.y) - ay, bz = IndDyadic.FromDouble(b.z) - az;
            IndDyadic cx = IndDyadic.FromDouble(c.x) - ax, cy = IndDyadic.FromDouble(c.y) - ay, cz = IndDyadic.FromDouble(c.z) - az;
            IndDyadic dx = IndDyadic.FromDouble(d.x) - ax, dy = IndDyadic.FromDouble(d.y) - ay, dz = IndDyadic.FromDouble(d.z) - az;
            IndDyadic n0 = by * cz - bz * cy;
            IndDyadic n1 = bz * cx - bx * cz;
            IndDyadic n2 = bx * cy - by * cx;
            return (n0 * dx + n1 * dy + n2 * dz).Sign;
        }

        /// <summary>Exact 6*V of a closed mesh via BigInteger dyadics: sum_t det(a,b,c).</summary>
        public static (BigInteger Num, BigInteger Den) ExactMeshVolume6(DMesh3 mesh)
        {
            IndDyadic sum = new IndDyadic(BigInteger.Zero, 0);
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                IndDyadic ax = IndDyadic.FromDouble(a.x), ay = IndDyadic.FromDouble(a.y), az = IndDyadic.FromDouble(a.z);
                IndDyadic bx = IndDyadic.FromDouble(b.x), by = IndDyadic.FromDouble(b.y), bz = IndDyadic.FromDouble(b.z);
                IndDyadic cx = IndDyadic.FromDouble(c.x), cy = IndDyadic.FromDouble(c.y), cz = IndDyadic.FromDouble(c.z);
                IndDyadic det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
                sum = sum + det;
            }
            return sum.ToReducedFraction();
        }

        // =========================================================================
        // 1. Group 1 Independent Checkers: Terrain
        // =========================================================================

        static Vector3d PermuteToZUp(Vector3d p, TerrainUpAxis up)
        {
            if (up == TerrainUpAxis.Z) return p;
            if (up == TerrainUpAxis.Y) return new Vector3d(p.z, p.x, p.y);
            return new Vector3d(p.y, p.z, p.x);
        }

        static List<Vector2d> ClipConvexPolygon2D(List<Vector2d> subj, Vector2d e0, Vector2d e1)
        {
            // Keep points on left side (cross(e1-e0, p-e0) >= 0)
            var outPts = new List<Vector2d>();
            if (subj.Count == 0) return outPts;
            double Side(Vector2d p) => (e1.x - e0.x) * (p.y - e0.y) - (e1.y - e0.y) * (p.x - e0.x);

            Vector2d prev = subj[subj.Count - 1];
            double sPrev = Side(prev);
            for (int i = 0; i < subj.Count; ++i) {
                Vector2d cur = subj[i];
                double sCur = Side(cur);
                bool inPrev = sPrev >= -1e-13;
                bool inCur = sCur >= -1e-13;
                if (inCur) {
                    if (!inPrev) {
                        double t = sPrev / (sPrev - sCur);
                        outPts.Add(prev + t * (cur - prev));
                    }
                    outPts.Add(cur);
                } else if (inPrev) {
                    double t = sPrev / (sPrev - sCur);
                    outPts.Add(prev + t * (cur - prev));
                }
                prev = cur; sPrev = sCur;
            }
            return outPts;
        }

        static double TriHeightAtXY(Vector3d a, Vector3d b, Vector3d c, Vector2d p)
        {
            double det = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            double w0 = ((b.x - p.x) * (c.y - p.y) - (b.y - p.y) * (c.x - p.x)) / det;
            double w1 = ((c.x - p.x) * (a.y - p.y) - (c.y - p.y) * (a.x - p.x)) / det;
            double w2 = 1.0 - w0 - w1;
            return w0 * a.z + w1 * b.z + w2 * c.z;
        }

        /// <summary>
        /// Independent column-by-column exact integration for TerrainVolumeDifference:
        /// clips every pair of XY-overlapping triangles (before, after), splits along z_after - z_before == 0,
        /// and integrates exact cut/fill volumes and areas.
        /// </summary>
        public static string CheckTerrainVolumeDifference(
            DMesh3 before, DMesh3 after, TerrainUpAxis up, TerrainVolumeDifference op, double relTol = 1e-4, double absTol = 1e-6)
        {
            var trisA = new List<(Vector3d a, Vector3d b, Vector3d c, double minX, double maxX, double minY, double maxY)>();
            var trisB = new List<(Vector3d a, Vector3d b, Vector3d c, double minX, double maxX, double minY, double maxY)>();

            void Collect(DMesh3 m, List<(Vector3d a, Vector3d b, Vector3d c, double minX, double maxX, double minY, double maxY)> dst)
            {
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d a = PermuteToZUp(m.GetVertex(tv.a), up);
                    Vector3d b = PermuteToZUp(m.GetVertex(tv.b), up);
                    Vector3d c = PermuteToZUp(m.GetVertex(tv.c), up);
                    int o = ExactOrient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y));
                    if (o == 0) continue; // exact vertical wall
                    if (o < 0) { var tmp = b; b = c; c = tmp; }
                    dst.Add((a, b, c,
                        Math.Min(a.x, Math.Min(b.x, c.x)), Math.Max(a.x, Math.Max(b.x, c.x)),
                        Math.Min(a.y, Math.Min(b.y, c.y)), Math.Max(a.y, Math.Max(b.y, c.y))));
                }
            }
            Collect(before, trisA);
            Collect(after, trisB);

            double expCutVol = 0, expFillVol = 0, expOverlapArea = 0, expCutArea = 0, expFillArea = 0;

            void AccumSubTri(Vector2d p0, double d0, Vector2d p1, double d1, Vector2d p2, double d2)
            {
                double area = 0.5 * Math.Abs((p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x));
                if (area <= 0) return;
                // Sort vertices by signed difference d: s0 <= s1 <= s2
                var vs = new (Vector2d p, double d)[] { (p0, d0), (p1, d1), (p2, d2) };
                Array.Sort(vs, (u, v) => u.d.CompareTo(v.d));
                double v0 = vs[0].d, v1 = vs[1].d, v2 = vs[2].d;
                if (v2 <= 0) {
                    if (v0 < 0 || v1 < 0 || v2 < 0) {
                        expCutArea += area;
                        expCutVol += area * (-(v0 + v1 + v2) / 3.0);
                    }
                } else if (v0 >= 0) {
                    if (v0 > 0 || v1 > 0 || v2 > 0) {
                        expFillArea += area;
                        expFillVol += area * ((v0 + v1 + v2) / 3.0);
                    }
                } else if (v1 <= 0) {
                    // v0 <= v1 <= 0 < v2: single positive tip at vs[2]
                    double t02 = v2 / (v2 - v0);
                    double t12 = v2 / (v2 - v1);
                    double fillArea = area * t02 * t12;
                    expFillArea += fillArea;
                    expFillVol += fillArea * (v2 / 3.0);
                    double cutArea = area - fillArea;
                    expCutArea += cutArea;
                    double totalSigned = area * (v0 + v1 + v2) / 3.0;
                    expCutVol += fillArea * (v2 / 3.0) - totalSigned;
                } else {
                    // v0 < 0 < v1 <= v2: single negative tip at vs[0]
                    double t01 = (-v0) / (v1 - v0);
                    double t02 = (-v0) / (v2 - v0);
                    double cutArea = area * t01 * t02;
                    expCutArea += cutArea;
                    expCutVol += cutArea * ((-v0) / 3.0);
                    double fillArea = area - cutArea;
                    expFillArea += fillArea;
                    double totalSigned = area * (v0 + v1 + v2) / 3.0;
                    expFillVol += totalSigned + cutArea * ((-v0) / 3.0);
                }
            }

            foreach (var ta in trisA) {
                var a0 = new Vector2d(ta.a.x, ta.a.y);
                var a1 = new Vector2d(ta.b.x, ta.b.y);
                var a2 = new Vector2d(ta.c.x, ta.c.y);
                foreach (var tb in trisB) {
                    if (ta.maxX <= tb.minX || tb.maxX <= ta.minX || ta.maxY <= tb.minY || tb.maxY <= ta.minY) continue;
                    var poly = new List<Vector2d> {
                        new Vector2d(tb.a.x, tb.a.y), new Vector2d(tb.b.x, tb.b.y), new Vector2d(tb.c.x, tb.c.y)
                    };
                    poly = ClipConvexPolygon2D(poly, a0, a1);
                    if (poly.Count < 3) continue;
                    poly = ClipConvexPolygon2D(poly, a1, a2);
                    if (poly.Count < 3) continue;
                    poly = ClipConvexPolygon2D(poly, a2, a0);
                    if (poly.Count < 3) continue;

                    double[] diff = new double[poly.Count];
                    for (int i = 0; i < poly.Count; ++i)
                        diff[i] = TriHeightAtXY(tb.a, tb.b, tb.c, poly[i]) - TriHeightAtXY(ta.a, ta.b, ta.c, poly[i]);
                    for (int i = 1; i + 1 < poly.Count; ++i) {
                        double triA = 0.5 * Math.Abs((poly[i].x - poly[0].x) * (poly[i + 1].y - poly[0].y) - (poly[i].y - poly[0].y) * (poly[i + 1].x - poly[0].x));
                        expOverlapArea += triA;
                        AccumSubTri(poly[0], diff[0], poly[i], diff[i], poly[i + 1], diff[i + 1]);
                    }
                }
            }

            double Tol(double expected) => Math.Max(absTol, relTol * Math.Max(1.0, Math.Abs(expected)));
            if (Math.Abs(op.CutVolume - expCutVol) > Tol(expCutVol))
                return $"CutVolume mismatch: actual={op.CutVolume:G9}, expected={expCutVol:G9}";
            if (Math.Abs(op.FillVolume - expFillVol) > Tol(expFillVol))
                return $"FillVolume mismatch: actual={op.FillVolume:G9}, expected={expFillVol:G9}";
            if (Math.Abs(op.NetVolume - (expFillVol - expCutVol)) > Tol(Math.Abs(expFillVol) + Math.Abs(expCutVol)))
                return $"NetVolume mismatch: actual={op.NetVolume:G9}, expected={expFillVol - expCutVol:G9}";
            if (Math.Abs(op.OverlapArea - expOverlapArea) > Tol(expOverlapArea))
                return $"OverlapArea mismatch: actual={op.OverlapArea:G9}, expected={expOverlapArea:G9}";
            return "";
        }

        /// <summary>Independent HeightGrid surface evaluator S(x,y) using fixed diagonal (i,j)-(i+1,j+1).</summary>
        public static bool IndGridHeight(HeightGrid g, double x, double y, out double z)
        {
            z = double.NaN;
            double u = (x - g.X0) / g.CellSize;
            double v = (y - g.Y0) / g.CellSize;
            if (u < -1e-9 || v < -1e-9 || u > g.NX - 1 + 1e-9 || v > g.NY - 1 + 1e-9) return false;
            int i = Math.Max(0, Math.Min(g.NX - 2, (int)Math.Floor(u)));
            int j = Math.Max(0, Math.Min(g.NY - 2, (int)Math.Floor(v)));
            double fx = Math.Max(0.0, Math.Min(1.0, u - i));
            double fy = Math.Max(0.0, Math.Min(1.0, v - j));
            double z00 = g[i, j], z10 = g[i + 1, j], z01 = g[i, j + 1], z11 = g[i + 1, j + 1];
            if (!HeightGrid.IsData(z00) || !HeightGrid.IsData(z10) || !HeightGrid.IsData(z01) || !HeightGrid.IsData(z11))
                return false;
            if (fx >= fy) z = z00 + fx * (z10 - z00) + fy * (z11 - z10);
            else z = z00 + fy * (z01 - z00) + fx * (z11 - z01);
            return true;
        }

        /// <summary>
        /// Independent TIN checker for TerrainGridTin and TerrainGreedyTIN:
        /// checks CCW +Z winding, finite vertices, no XY overlaps, exact valid-cell footprint area,
        /// exact node error at all grid nodes, and (when checkContinuousSurface=true) dense + diagonal-crossing surface error.
        /// </summary>
        public static string CheckTerrainTin(
            HeightGrid grid, DMesh3 tin, double maxAllowedError, bool checkContinuousSurface,
            out double measuredNodeErr, out double measuredSurfErr, double errorMargin = 1e-6)
        {
            measuredNodeErr = 0;
            measuredSurfErr = 0;
            if (tin == null || tin.TriangleCount == 0) return "TIN is null or empty";

            double tinArea = 0;
            var tris = new List<(Vector3d a, Vector3d b, Vector3d c, double minX, double maxX, double minY, double maxY)>();
            foreach (int t in tin.TriangleIndices()) {
                Index3i tv = tin.GetTriangle(t);
                Vector3d a = tin.GetVertex(tv.a), b = tin.GetVertex(tv.b), c = tin.GetVertex(tv.c);
                if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c)) return $"non-finite vertex in tri {t}";
                int o = ExactOrient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y));
                if (o <= 0) return $"tri {t} is not CCW from +Z (orient2d={o})";
                tinArea += 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                tris.Add((a, b, c,
                    Math.Min(a.x, Math.Min(b.x, c.x)), Math.Max(a.x, Math.Max(b.x, c.x)),
                    Math.Min(a.y, Math.Min(b.y, c.y)), Math.Max(a.y, Math.Max(b.y, c.y))));
            }

            // Expected valid-cell footprint area
            int validCells = 0;
            for (int j = 0; j < grid.NY - 1; ++j)
            for (int i = 0; i < grid.NX - 1; ++i)
                if (HeightGrid.IsData(grid[i, j]) && HeightGrid.IsData(grid[i + 1, j]) &&
                    HeightGrid.IsData(grid[i, j + 1]) && HeightGrid.IsData(grid[i + 1, j + 1]))
                    validCells++;
            double expArea = validCells * grid.CellSize * grid.CellSize;
            if (Math.Abs(tinArea - expArea) > Math.Max(1e-5, 1e-5 * expArea))
                return $"TIN footprint area mismatch: tinArea={tinArea:G9}, expected={expArea:G9}";

            bool TinHeightAt(double x, double y, out double z)
            {
                z = double.NaN;
                var p = new Vector2d(x, y);
                foreach (var tr in tris) {
                    if (x < tr.minX - 1e-9 || x > tr.maxX + 1e-9 || y < tr.minY - 1e-9 || y > tr.maxY + 1e-9) continue;
                    var a2 = new Vector2d(tr.a.x, tr.a.y);
                    var b2 = new Vector2d(tr.b.x, tr.b.y);
                    var c2 = new Vector2d(tr.c.x, tr.c.y);
                    double c0 = (b2.x - a2.x) * (p.y - a2.y) - (b2.y - a2.y) * (p.x - a2.x);
                    double c1 = (c2.x - b2.x) * (p.y - b2.y) - (c2.y - b2.y) * (p.x - b2.x);
                    double c2v = (a2.x - c2.x) * (p.y - c2.y) - (a2.y - c2.y) * (p.x - c2.x);
                    double tol = 1e-9 * ((b2.x - a2.x) * (c2.y - a2.y) - (b2.y - a2.y) * (c2.x - a2.x) + 1.0);
                    if (c0 >= -tol && c1 >= -tol && c2v >= -tol) {
                        z = TriHeightAtXY(tr.a, tr.b, tr.c, p);
                        return true;
                    }
                }
                return false;
            }

            // Check every valid data cell node + cell centers & diagonal midpoints
            for (int j = 0; j < grid.NY - 1; ++j) {
                for (int i = 0; i < grid.NX - 1; ++i) {
                    if (!HeightGrid.IsData(grid[i, j]) || !HeightGrid.IsData(grid[i + 1, j]) ||
                        !HeightGrid.IsData(grid[i, j + 1]) || !HeightGrid.IsData(grid[i + 1, j + 1])) continue;
                    // Check cell corners
                    for (int di = 0; di <= 1; ++di)
                    for (int dj = 0; dj <= 1; ++dj) {
                        double x = grid.X(i + di), y = grid.Y(j + dj);
                        if (!TinHeightAt(x, y, out double tz)) return $"valid node ({i + di},{j + dj}) not covered by TIN";
                        double err = Math.Abs(tz - grid[i + di, j + dj]);
                        measuredNodeErr = Math.Max(measuredNodeErr, err);
                        measuredSurfErr = Math.Max(measuredSurfErr, err);
                    }
                    if (checkContinuousSurface) {
                        // Sample interior & edge/diagonal midpoints of valid cell
                        double[] fx = { 0.5, 0.25, 0.75, 0.5, 0.5, 0.0, 1.0 };
                        double[] fy = { 0.5, 0.75, 0.25, 0.0, 1.0, 0.5, 0.5 };
                        for (int s = 0; s < fx.Length; ++s) {
                            double x = grid.X0 + (i + fx[s]) * grid.CellSize;
                            double y = grid.Y0 + (j + fy[s]) * grid.CellSize;
                            if (IndGridHeight(grid, x, y, out double gz) && TinHeightAt(x, y, out double tz))
                                measuredSurfErr = Math.Max(measuredSurfErr, Math.Abs(tz - gz));
                        }
                    }
                }
            }
            // Also check every TIN vertex & edge midpoint against continuous surface
            if (checkContinuousSurface) {
                foreach (var tr in tris) {
                    Vector3d[] pts = { tr.a, tr.b, tr.c, 0.5 * (tr.a + tr.b), 0.5 * (tr.b + tr.c), 0.5 * (tr.c + tr.a) };
                    foreach (var p in pts)
                        if (IndGridHeight(grid, p.x, p.y, out double gz))
                            measuredSurfErr = Math.Max(measuredSurfErr, Math.Abs(p.z - gz));
                }
            }

            if (measuredNodeErr > maxAllowedError + errorMargin)
                return $"node error {measuredNodeErr:G7} exceeds limit {maxAllowedError:G7}";
            if (checkContinuousSurface && measuredSurfErr > maxAllowedError + errorMargin)
                return $"continuous surface error {measuredSurfErr:G7} exceeds limit {maxAllowedError:G7}";
            return "";
        }

        /// <summary>Independent brute-force distance checker for TerrainSafetyLines (Horizontal & Guaranteed).</summary>
        public static string CheckTerrainSafetyLines(
            IReadOnlyList<Vector3d> sourcePoints, double sd, TerrainSafetyLines op,
            Func<Vector3d, double> exactGeodesicToSource = null)
        {
            if (op.Lines == null) return "Lines is null";
            double MinDist2D(Vector3d p)
            {
                double best = double.MaxValue;
                foreach (var s in sourcePoints) {
                    double dx = p.x - s.x, dy = p.y - s.y;
                    double d = Math.Sqrt(dx * dx + dy * dy);
                    if (d < best) best = d;
                }
                return best;
            }
            double MinDist3D(Vector3d p)
            {
                double best = double.MaxValue;
                foreach (var s in sourcePoints) {
                    double d = (p - s).Length;
                    if (d < best) best = d;
                }
                return best;
            }

            double globalMin3D = double.MaxValue;
            for (int li = 0; li < op.Lines.Count; ++li) {
                var line = op.Lines[li];
                for (int pi = 0; pi < line.Count; ++pi) {
                    Vector3d p = line[pi];
                    if (!IsFinite(p)) return $"line[{li}][{pi}] non-finite";
                    if (op.Mode == TerrainSafetyLines.Modes.Horizontal) {
                        double d2 = MinDist2D(p);
                        if (Math.Abs(d2 - sd) > Math.Max(1e-4, op.UsedTolerance * 0.5))
                            return $"Horizontal vertex line[{li}][{pi}] d_xy={d2:G8} != SD={sd:G8}";
                    } else if (op.Mode == TerrainSafetyLines.Modes.Guaranteed) {
                        double d3 = MinDist3D(p);
                        globalMin3D = Math.Min(globalMin3D, d3);
                        if (d3 < sd - 1e-6)
                            return $"Guaranteed vertex line[{li}][{pi}] d_3d={d3:G8} < SD={sd:G8} (violates safe-side guarantee!)";
                        if (op.Certified && exactGeodesicToSource != null) {
                            double gDist = exactGeodesicToSource(p);
                            if (gDist > sd + op.UsedExcessTolerance + 1e-4)
                                return $"Guaranteed Certified vertex line[{li}][{pi}] exact geodesic={gDist:G8} > SD+ExcessTol={sd + op.UsedExcessTolerance:G8}";
                        }
                    }
                    // Also check interior segment points (chord sagitta!)
                    if (pi + 1 < line.Count) {
                        Vector3d q = line[pi + 1];
                        for (int k = 1; k <= 7; ++k) {
                            Vector3d m = p + (k / 8.0) * (q - p);
                            if (op.Mode == TerrainSafetyLines.Modes.Horizontal) {
                                double d2 = MinDist2D(m);
                                if (d2 < sd - op.UsedTolerance - 1e-5)
                                    return $"Horizontal segment line[{li}][{pi}] dips to d_xy={d2:G8} < SD-Tol={sd - op.UsedTolerance:G8}";
                            } else if (op.Mode == TerrainSafetyLines.Modes.Guaranteed) {
                                double d3 = MinDist3D(m);
                                globalMin3D = Math.Min(globalMin3D, d3);
                                if (d3 < sd - 1e-6)
                                    return $"Guaranteed segment line[{li}][{pi}] dips to d_3d={d3:G8} < SD={sd:G8}";
                            }
                        }
                    }
                }
            }
            if (op.Mode == TerrainSafetyLines.Modes.Guaranteed && op.Lines.Count > 0 && globalMin3D < double.MaxValue) {
                if (op.MinLineDistance > globalMin3D + 1e-4)
                    return $"Guaranteed MinLineDistance={op.MinLineDistance:G8} overstates true min 3D distance={globalMin3D:G8}";
            }
            return "";
        }

        // =========================================================================
        // 2. Group 2 Independent Checkers: ConvexHull3, ContinuousCollision, MeshSweepCollision
        // =========================================================================

        public static string CheckConvexHull3(IReadOnlyList<Vector3d> inputPts, ConvexHull3 hull, bool checkAllExtreme = true)
        {
            if (hull.Result == null || hull.HullTriangles == null || hull.HullTriangles.Length < 4)
                return "hull result missing or < 4 triangles";

            Vector3d[] hv = hull.HullVertices;
            Index3i[] ht = hull.HullTriangles;

            // 1. Verify closed 2-manifold edge pairing + Euler V - E + F = 2
            var edges = new Dictionary<(int, int), int>();
            for (int fi = 0; fi < ht.Length; ++fi) {
                Index3i t = ht[fi];
                if (t.a == t.b || t.b == t.c || t.c == t.a) return $"degenerate hull triangle {fi}";
                (int u, int v)[] es = { (t.a, t.b), (t.b, t.c), (t.c, t.a) };
                foreach (var e in es) {
                    if (edges.ContainsKey(e)) return $"duplicate directed edge ({e.u},{e.v})";
                    edges[e] = fi;
                }
            }
            foreach (var kv in edges) {
                if (!edges.ContainsKey((kv.Key.Item2, kv.Key.Item1)))
                    return $"open boundary edge ({kv.Key.Item1},{kv.Key.Item2})";
            }
            int euler = hv.Length - (edges.Count / 2) + ht.Length;
            if (euler != 2) return $"Euler characteristic V-E+F = {euler} != 2 (V={hv.Length}, E={edges.Count / 2}, F={ht.Length})";

            // 2. Exact side test for EVERY input point against EVERY hull triangle!
            for (int fi = 0; fi < ht.Length; ++fi) {
                Vector3d a = hv[ht[fi].a], b = hv[ht[fi].b], c = hv[ht[fi].c];
                for (int pi = 0; pi < inputPts.Count; ++pi) {
                    int s = ExactOrient3d(a, b, c, inputPts[pi]);
                    if (s > 0)
                        return $"input point[{pi}]={inputPts[pi]} is STRICTLY OUTSIDE hull tri[{fi}] (ExactOrient3d={s})";
                }
            }

            // 3. Verify every hull vertex is an actual input point and has non-degenerate positive volume
            var inputSet = new HashSet<Vector3d>(inputPts);
            for (int i = 0; i < hv.Length; ++i) {
                if (!inputSet.Contains(hv[i])) return $"hull vertex[{i}]={hv[i]} is not an input point";
                if (hull.PointLocation(hv[i]) != 0) return $"hull.PointLocation(hv[{i}]) = {hull.PointLocation(hv[i])} != 0";
            }

            // 4. Independent exact BigInteger volume matches hull.ComputeExactVolume & hull.Volume
            var (indNum, indDen) = ExactMeshVolume6(hull.Result);
            // Divide 6*V by 6
            var indVolRat = new IndRat(indNum, indDen * 6);
            if (indVolRat.Sign <= 0) return $"hull exact volume <= 0 ({indVolRat.ToDouble()})";
            if (!hull.ComputeExactVolume(out BigInteger hNum, out BigInteger hDen))
                return "ComputeExactVolume returned false on Success hull";
            if (hNum != indVolRat.Num || hDen != indVolRat.Den)
                return $"ComputeExactVolume mismatch: lib={hNum}/{hDen}, ind={indVolRat.Num}/{indVolRat.Den}";
            double indVolD = indVolRat.ToDouble();
            if (Math.Abs(hull.Volume - indVolD) > Math.Max(1e-12, 1e-10 * indVolD))
                return $"hull.Volume={hull.Volume:G17} != exact={indVolD:G17}";

            // 5. Verify SupportIndex matches brute force on 12 probe directions
            Vector3d[] dirs = {
                Vector3d.AxisX, -Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ,
                new Vector3d(1, 2, 3), new Vector3d(-3, 1, -2), new Vector3d(7, -5, 11)
            };
            foreach (var dir in dirs) {
                int si = hull.SupportIndex(dir);
                double sDot = hv[si].Dot(dir);
                double maxDot = inputPts.Max(p => p.Dot(dir));
                if (sDot < maxDot - 1e-9 * Math.Max(1.0, Math.Abs(maxDot)))
                    return $"SupportIndex({dir}) dot={sDot:G12} < brute-force maxDot={maxDot:G12}";
            }

            // 6. When MergeCoplanarFaces==true, verify every hull vertex is strictly extreme (touches >= 3 non-coplanar normals)
            if (checkAllExtreme && hull.MergeCoplanarFaces) {
                var incident = new List<int>[hv.Length];
                for (int i = 0; i < hv.Length; ++i) incident[i] = new List<int>();
                for (int fi = 0; fi < ht.Length; ++fi) {
                    incident[ht[fi].a].Add(fi); incident[ht[fi].b].Add(fi); incident[ht[fi].c].Add(fi);
                }
                for (int vi = 0; vi < hv.Length; ++vi) {
                    // Check rank of incident face normals == 3
                    var norms = new List<Vector3d>();
                    foreach (int fi in incident[vi]) {
                        Vector3d n = (hv[ht[fi].b] - hv[ht[fi].a]).Cross(hv[ht[fi].c] - hv[ht[fi].a]);
                        if (n.LengthSquared > 0) norms.Add(n.Normalized);
                    }
                    bool rank3 = false;
                    for (int a = 0; a < norms.Count && !rank3; ++a)
                    for (int b = a + 1; b < norms.Count && !rank3; ++b)
                    for (int c = b + 1; c < norms.Count && !rank3; ++c)
                        if (Math.Abs(norms[a].Dot(norms[b].Cross(norms[c]))) > 1e-9) rank3 = true;
                    if (!rank3) return $"hull vertex[{vi}]={hv[vi]} is NOT extreme (incident face normals coplanar/rank<3)";
                }
            }
            return "";
        }

        // Completely independent point-to-triangle squared distance (Ericson, Real-Time Collision Detection §5.1.5)
        static double IndPointTriDistSq(Vector3d p, Vector3d a, Vector3d b, Vector3d c, out Vector3d closest)
        {
            Vector3d ab = b - a, ac = c - a, ap = p - a;
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0.0 && d2 <= 0.0) { closest = a; return (p - a).LengthSquared; }

            Vector3d bp = p - b;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0.0 && d4 <= d3) { closest = b; return (p - b).LengthSquared; }

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                double v = d1 / (d1 - d3);
                closest = a + v * ab;
                return (p - closest).LengthSquared;
            }

            Vector3d cp = p - c;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0.0 && d5 <= d6) { closest = c; return (p - c).LengthSquared; }

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                double w = d2 / (d2 - d6);
                closest = a + w * ac;
                return (p - closest).LengthSquared;
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                closest = b + w * (c - b);
                return (p - closest).LengthSquared;
            }

            double denom = 1.0 / (va + vb + vc);
            double vFinal = vb * denom;
            double wFinal = vc * denom;
            closest = a + ab * vFinal + ac * wFinal;
            return (p - closest).LengthSquared;
        }

        // Completely independent segment-to-segment squared distance (Ericson §5.1.9)
        static double IndSegSegDistSq(Vector3d p1, Vector3d q1, Vector3d p2, Vector3d q2, out Vector3d c1, out Vector3d c2)
        {
            Vector3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
            double a = d1.LengthSquared, e = d2.LengthSquared, f = d2.Dot(r);
            double s, t;
            if (a <= 1e-30 && e <= 1e-30) {
                c1 = p1; c2 = p2; return (c1 - c2).LengthSquared;
            }
            if (a <= 1e-30) {
                s = 0.0; t = Math.Max(0.0, Math.Min(1.0, f / e));
            } else {
                double c = d1.Dot(r);
                if (e <= 1e-30) {
                    t = 0.0; s = Math.Max(0.0, Math.Min(1.0, -c / a));
                } else {
                    double b = d1.Dot(d2);
                    double denom = a * e - b * b;
                    s = denom != 0.0 ? Math.Max(0.0, Math.Min(1.0, (b * f - c * e) / denom)) : 0.0;
                    t = (b * s + f) / e;
                    if (t < 0.0) { t = 0.0; s = Math.Max(0.0, Math.Min(1.0, -c / a)); }
                    else if (t > 1.0) { t = 1.0; s = Math.Max(0.0, Math.Min(1.0, (b - c) / a)); }
                }
            }
            c1 = p1 + d1 * s; c2 = p2 + d2 * t;
            return (c1 - c2).LengthSquared;
        }

        static double IndTriTriDist(Vector3d a0, Vector3d a1, Vector3d a2, Vector3d b0, Vector3d b1, Vector3d b2)
        {
            if (TrisIntersect3D(a0, a1, a2, b0, b1, b2)) return 0.0;
            double best = double.MaxValue;
            Vector3d[] av = { a0, a1, a2 }, bv = { b0, b1, b2 };
            for (int i = 0; i < 3; ++i) {
                best = Math.Min(best, IndPointTriDistSq(av[i], b0, b1, b2, out _));
                best = Math.Min(best, IndPointTriDistSq(bv[i], a0, a1, a2, out _));
                for (int j = 0; j < 3; ++j)
                    best = Math.Min(best, IndSegSegDistSq(av[i], av[(i + 1) % 3], bv[j], bv[(j + 1) % 3], out _, out _));
            }
            return Math.Sqrt(Math.Max(0.0, best));
        }

        // Independent L-infinity point-to-triangle distance
        public static double LinfPointTriangleDist(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, ac = c - a;
            double Best(double u, double v) {
                if (u < 0) u = 0; if (v < 0) v = 0;
                if (u + v > 1) { double s = u + v; u /= s; v /= s; }
                Vector3d q = a + u * ab + v * ac;
                return Math.Max(Math.Abs(p.x - q.x), Math.Max(Math.Abs(p.y - q.y), Math.Abs(p.z - q.z)));
            }
            double best = Math.Min(Best(0, 0), Math.Min(Best(1, 0), Best(0, 1)));
            IndPointTriDistSq(p, a, b, c, out Vector3d cp);
            double linCp = Math.Max(Math.Abs(p.x - cp.x), Math.Max(Math.Abs(p.y - cp.y), Math.Abs(p.z - cp.z)));
            if (linCp < best) best = linCp;

            const int G = 10;
            for (int iu = 0; iu <= G; ++iu)
            for (int iv = 0; iv <= G - iu; ++iv)
                best = Math.Min(best, Best((double)iu / G, (double)iv / G));
            return best;
        }

        public static double LinfSegmentSegmentDist(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            IndSegSegDistSq(a, b, c, d, out Vector3d c1, out Vector3d c2);
            Vector3d diff = c1 - c2;
            double best = Math.Max(Math.Abs(diff.x), Math.Max(Math.Abs(diff.y), Math.Abs(diff.z)));
            Vector3d ab = b - a, cd = d - c;
            const int G = 10;
            for (int iu = 0; iu <= G; ++iu)
            for (int iv = 0; iv <= G; ++iv) {
                Vector3d q = (a + ((double)iu / G) * ab) - (c + ((double)iv / G) * cd);
                best = Math.Min(best, Math.Max(Math.Abs(q.x), Math.Max(Math.Abs(q.y), Math.Abs(q.z))));
            }
            return best;
        }

        /// <summary>Independent brute-force small time-step checker for ContinuousCollision.VertexTriangle.</summary>
        public static string CheckContinuousCollisionVT(
            Vector3d p0, Vector3d a0, Vector3d b0, Vector3d c0,
            Vector3d p1, Vector3d a1, Vector3d b1, Vector3d c1,
            CcdOptions opts, CcdResult res, int steps = 500)
        {
            double tLim = opts != null ? opts.TimeLimit : 1.0;
            double sep = opts != null ? opts.MinSeparation : 0.0;

            double DistAt(double t)
            {
                Vector3d pt = (1 - t) * p0 + t * p1;
                Vector3d at = (1 - t) * a0 + t * a1;
                Vector3d bt = (1 - t) * b0 + t * b1;
                Vector3d ct = (1 - t) * c0 + t * c1;
                return LinfPointTriangleDist(pt, at, bt, ct);
            }

            // Brute-force scan on [0, tLim] + refine around any sign change of signed volume (exact plane crossing!)
            double firstContactT = double.PositiveInfinity;
            double prevVol = ((b0 - a0).Cross(c0 - a0)).Dot(p0 - a0);
            for (int i = 0; i <= steps; ++i) {
                double t = tLim * i / steps;
                if (DistAt(t) <= sep + 1e-12) { firstContactT = Math.Min(firstContactT, t); break; }
                Vector3d pt = (1 - t) * p0 + t * p1, at = (1 - t) * a0 + t * a1, bt = (1 - t) * b0 + t * b1, ct = (1 - t) * c0 + t * c1;
                double vol = ((bt - at).Cross(ct - at)).Dot(pt - at);
                if (i > 0 && ((prevVol <= 0 && vol >= 0) || (prevVol >= 0 && vol <= 0))) {
                    double lo = tLim * (i - 1) / steps, hi = t;
                    double vlo = prevVol;
                    for (int bi = 0; bi < 45; ++bi) {
                        double mid = 0.5 * (lo + hi);
                        Vector3d pm = (1 - mid) * p0 + mid * p1, am = (1 - mid) * a0 + mid * a1, bm = (1 - mid) * b0 + mid * b1, cm = (1 - mid) * c0 + mid * c1;
                        double vm = ((bm - am).Cross(cm - am)).Dot(pm - am);
                        if ((vlo <= 0 && vm >= 0) || (vlo >= 0 && vm <= 0)) hi = mid;
                        else { lo = mid; vlo = vm; }
                    }
                    double tm = 0.5 * (lo + hi);
                    if (DistAt(tm) <= sep + 1e-11) { firstContactT = Math.Min(firstContactT, tm); break; }
                }
                prevVol = vol;
            }

            if (firstContactT <= tLim) {
                if (res.Status == CcdStatus.NoCollision)
                    return $"VT FALSE NEGATIVE: brute-force contact at t={firstContactT:G9} (dist={DistAt(firstContactT):G6} <= sep={sep}), but Status=NoCollision";
                if (res.TimeOfImpact > firstContactT + 1e-9)
                    return $"VT TOI LATE: brute-force contact at t={firstContactT:G9}, but TimeOfImpact={res.TimeOfImpact:G9}";
            }
            if (res.Status == CcdStatus.Collision) {
                if (res.NearContactTime < res.TimeOfImpact - 1e-15 || res.NearContactTime > tLim + 1e-15)
                    return $"VT invalid NearContactTime={res.NearContactTime} vs TOI={res.TimeOfImpact}, tLim={tLim}";
                double tn = res.NearContactTime;
                double dNearL2 = Math.Sqrt(Math.Max(0.0, IndPointTriDistSq(
                    (1 - tn) * p0 + tn * p1, (1 - tn) * a0 + tn * a1, (1 - tn) * b0 + tn * b1, (1 - tn) * c0 + tn * c1, out _)));
                double boundL2 = Math.Sqrt(3.0) * (sep + 2.0 * res.ErrorBound + res.ToleranceReached) + 1e-7;
                if (dNearL2 > boundL2)
                    return $"VT NearContactTime={tn:G9} has L2Dist={dNearL2:G8} > bound={boundL2:G8}";
            }
            return "";
        }

        /// <summary>Independent brute-force small time-step checker for ContinuousCollision.EdgeEdge.</summary>
        public static string CheckContinuousCollisionEE(
            Vector3d a0, Vector3d b0, Vector3d c0, Vector3d d0,
            Vector3d a1, Vector3d b1, Vector3d c1, Vector3d d1,
            CcdOptions opts, CcdResult res, int steps = 500)
        {
            double tLim = opts != null ? opts.TimeLimit : 1.0;
            double sep = opts != null ? opts.MinSeparation : 0.0;

            double DistAt(double t)
            {
                Vector3d at = (1 - t) * a0 + t * a1, bt = (1 - t) * b0 + t * b1;
                Vector3d ct = (1 - t) * c0 + t * c1, dt = (1 - t) * d0 + t * d1;
                return LinfSegmentSegmentDist(at, bt, ct, dt);
            }

            double firstContactT = double.PositiveInfinity;
            double prevVol = ((b0 - a0).Cross(d0 - c0)).Dot(c0 - a0);
            for (int i = 0; i <= steps; ++i) {
                double t = tLim * i / steps;
                if (DistAt(t) <= sep + 1e-12) { firstContactT = Math.Min(firstContactT, t); break; }
                Vector3d at = (1 - t) * a0 + t * a1, bt = (1 - t) * b0 + t * b1, ct = (1 - t) * c0 + t * c1, dt = (1 - t) * d0 + t * d1;
                double vol = ((bt - at).Cross(dt - ct)).Dot(ct - at);
                if (i > 0 && ((prevVol <= 0 && vol >= 0) || (prevVol >= 0 && vol <= 0))) {
                    double lo = tLim * (i - 1) / steps, hi = t;
                    double vlo = prevVol;
                    for (int bi = 0; bi < 45; ++bi) {
                        double mid = 0.5 * (lo + hi);
                        Vector3d am = (1 - mid) * a0 + mid * a1, bm = (1 - mid) * b0 + mid * b1, cm = (1 - mid) * c0 + mid * c1, dm = (1 - mid) * d0 + mid * d1;
                        double vm = ((bm - am).Cross(dm - cm)).Dot(cm - am);
                        if ((vlo <= 0 && vm >= 0) || (vlo >= 0 && vm <= 0)) hi = mid;
                        else { lo = mid; vlo = vm; }
                    }
                    double tm = 0.5 * (lo + hi);
                    if (DistAt(tm) <= sep + 1e-11) { firstContactT = Math.Min(firstContactT, tm); break; }
                }
                prevVol = vol;
            }

            if (firstContactT <= tLim) {
                if (res.Status == CcdStatus.NoCollision)
                    return $"EE FALSE NEGATIVE: brute-force contact at t={firstContactT:G9} (dist={DistAt(firstContactT):G6} <= sep={sep}), but Status=NoCollision";
                if (res.TimeOfImpact > firstContactT + 1e-9)
                    return $"EE TOI LATE: brute-force contact at t={firstContactT:G9}, but TimeOfImpact={res.TimeOfImpact:G9}";
            }
            if (res.Status == CcdStatus.Collision) {
                if (res.NearContactTime < res.TimeOfImpact - 1e-15 || res.NearContactTime > tLim + 1e-15)
                    return $"EE invalid NearContactTime={res.NearContactTime} vs TOI={res.TimeOfImpact}, tLim={tLim}";
                double tn = res.NearContactTime;
                double dNearL2 = Math.Sqrt(Math.Max(0.0, IndSegSegDistSq(
                    (1 - tn) * a0 + tn * a1, (1 - tn) * b0 + tn * b1, (1 - tn) * c0 + tn * c1, (1 - tn) * d0 + tn * d1, out _, out _)));
                double boundL2 = Math.Sqrt(3.0) * (sep + 2.0 * res.ErrorBound + res.ToleranceReached) + 1e-7;
                if (dNearL2 > boundL2)
                    return $"EE NearContactTime={tn:G9} has L2Dist={dNearL2:G8} > bound={boundL2:G8}";
            }
            return "";
        }

        static bool SegIntersectsTri3D(Vector3d p, Vector3d q, Vector3d a, Vector3d b, Vector3d c)
        {
            int sp = ExactOrient3d(a, b, c, p);
            int sq = ExactOrient3d(a, b, c, q);
            if ((sp > 0 && sq > 0) || (sp < 0 && sq < 0)) return false;
            if (sp == 0 && sq == 0) return false;
            int s0 = ExactOrient3d(p, q, a, b);
            int s1 = ExactOrient3d(p, q, b, c);
            int s2 = ExactOrient3d(p, q, c, a);
            return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
        }

        public static bool TrisIntersect3D(Vector3d a0, Vector3d a1, Vector3d a2, Vector3d b0, Vector3d b1, Vector3d b2)
        {
            return SegIntersectsTri3D(a0, a1, b0, b1, b2) || SegIntersectsTri3D(a1, a2, b0, b1, b2) || SegIntersectsTri3D(a2, a0, b0, b1, b2)
                || SegIntersectsTri3D(b0, b1, a0, a1, a2) || SegIntersectsTri3D(b1, b2, a0, a1, a2) || SegIntersectsTri3D(b2, b0, a0, a1, a2);
        }

        /// <summary>Independent solid-angle winding number of point p w.r.t. a closed triangle mesh.</summary>
        public static double IndWindingNumber(DMesh3 mesh, Vector3d p)
        {
            double omega = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                Vector3d a = mesh.GetVertex(tv.a) - p;
                Vector3d b = mesh.GetVertex(tv.b) - p;
                Vector3d c = mesh.GetVertex(tv.c) - p;
                double la = a.Length, lb = b.Length, lc = c.Length;
                if (la == 0 || lb == 0 || lc == 0) return 0.5;
                double num = a.Dot(b.Cross(c));
                double den = la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb;
                omega += 2.0 * Math.Atan2(num, den);
            }
            return omega / (4.0 * Math.PI);
        }

        /// <summary>Independent brute-force time-stepping checker for MeshSweepCollision (two meshes).</summary>
        public static string CheckMeshSweepCollision(
            DMesh3 meshA, Vector3d[] endA, DMesh3 meshB, Vector3d[] endB, MeshSweepCollision sweep, int steps = 100)
        {
            double tLim = sweep.Options.TimeLimit;
            double sep = sweep.Options.MinSeparation;

            Vector3d PosA(int vid, double t) => (1 - t) * meshA.GetVertex(vid) + t * endA[vid];
            Vector3d PosB(int vid, double t) => (1 - t) * meshB.GetVertex(vid) + t * (endB != null ? endB[vid] : meshB.GetVertex(vid));

            // 1. Check SolidParts t=0 containment independently via winding number
            if (sweep.SolidParts) {
                int vA0 = meshA.VertexIndices().First();
                int vB0 = meshB.VertexIndices().First();
                double wA = Math.Abs(IndWindingNumber(meshB, meshA.GetVertex(vA0)));
                double wB = Math.Abs(IndWindingNumber(meshA, meshB.GetVertex(vB0)));
                if (wA > 0.7 || wB > 0.7) {
                    if (sweep.Status == MeshSweepStatus.NoCollision)
                        return $"SolidParts FALSE NEGATIVE: mesh vertex strictly inside other solid at t=0 (wA={wA:F2}, wB={wB:F2}), yet Status=NoCollision (TimeLimit={tLim})!";
                    if (sweep.EarliestTimeOfImpact > 1e-12)
                        return $"SolidParts TOI={sweep.EarliestTimeOfImpact} > 0 while solid starts strictly inside other solid!";
                }
            }

            // 2. Brute-force time-stepped triangle intersection scan on [0, tLim]
            double bfFirstT = double.PositiveInfinity;
            var tAs = meshA.TriangleIndices().Select(t => meshA.GetTriangle(t)).ToArray();
            var tBs = meshB.TriangleIndices().Select(t => meshB.GetTriangle(t)).ToArray();
            for (int si = 0; si <= steps; ++si) {
                double t = tLim * si / steps;
                bool hit = false;
                foreach (var ta in tAs) {
                    Vector3d a0 = PosA(ta.a, t), a1 = PosA(ta.b, t), a2 = PosA(ta.c, t);
                    foreach (var tb in tBs) {
                        Vector3d b0 = PosB(tb.a, t), b1 = PosB(tb.b, t), b2 = PosB(tb.c, t);
                        if (TrisIntersect3D(a0, a1, a2, b0, b1, b2)) { hit = true; break; }
                    }
                    if (hit) break;
                }
                if (hit) { bfFirstT = t; break; }
            }

            if (bfFirstT <= tLim) {
                if (sweep.Status == MeshSweepStatus.NoCollision)
                    return $"MeshSweep FALSE NEGATIVE: brute-force tri-tri intersection at t={bfFirstT:G6}, but Status=NoCollision!";
                if (sweep.EarliestTimeOfImpact > bfFirstT + 1e-9)
                    return $"MeshSweep TOI LATE: brute-force intersection at t={bfFirstT:G6}, but EarliestTimeOfImpact={sweep.EarliestTimeOfImpact:G9}";
            }

            // 3. If Status == Collision and sep == 0, verify actual near contact at EarliestNearContactTime
            if (sweep.Status == MeshSweepStatus.Collision && sep == 0 && sweep.EarliestNearContactTime <= tLim && sweep.Contacts.Count > 0) {
                double tc = sweep.EarliestNearContactTime;
                double minDist = double.MaxValue;
                foreach (var ta in tAs) {
                    Vector3d a0 = PosA(ta.a, tc), a1 = PosA(ta.b, tc), a2 = PosA(ta.c, tc);
                    foreach (var tb in tBs) {
                        Vector3d b0 = PosB(tb.a, tc), b1 = PosB(tb.b, tc), b2 = PosB(tb.c, tc);
                        double d = IndTriTriDist(a0, a1, a2, b0, b1, b2);
                        if (d < minDist) minDist = d;
                    }
                    if (minDist == 0) break;
                }
                if (minDist > 1e-2 && sweep.ExactCertification)
                    return $"MeshSweep ExactCertification claimed Collision at t={tc:G9}, yet brute-force mesh distance={minDist:G6}!";
            }
            return "";
        }

        // =========================================================================
        // 3. Group 3 Independent Checkers: PassageWrap & PolyhedralCutCellMesher
        // =========================================================================

        static double ExactSegTriDist(Vector3d p0, Vector3d p1, Vector3d a, Vector3d b, Vector3d c)
        {
            if (SegIntersectsTri3D(p0, p1, a, b, c)) return 0.0;
            double d = IndPointTriDistSq(p0, a, b, c, out _);
            d = Math.Min(d, IndPointTriDistSq(p1, a, b, c, out _));
            d = Math.Min(d, IndSegSegDistSq(p0, p1, a, b, out _, out _));
            d = Math.Min(d, IndSegSegDistSq(p0, p1, b, c, out _, out _));
            d = Math.Min(d, IndSegSegDistSq(p0, p1, c, a, out _, out _));
            return Math.Sqrt(Math.Max(0.0, d));
        }

        public static string CheckPassageWrap(DMesh3 input, IReadOnlyList<PassagePin> pins, PassageWrap wrap)
        {
            DMesh3 res = wrap.Result;
            if (res == null || res.TriangleCount == 0) return "PassageWrap Result is null or empty";

            // 1. Closed, 2-manifold, outward-oriented (positive exact volume), finite
            var edges = new Dictionary<(int, int), int>();
            foreach (int t in res.TriangleIndices()) {
                Index3i tv = res.GetTriangle(t);
                Vector3d a = res.GetVertex(tv.a), b = res.GetVertex(tv.b), c = res.GetVertex(tv.c);
                if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c)) return $"non-finite vertex in PassageWrap tri {t}";
                (int u, int v)[] es = { (tv.a, tv.b), (tv.b, tv.c), (tv.c, tv.a) };
                foreach (var e in es) {
                    if (edges.ContainsKey(e)) return $"non-manifold directed edge ({e.u},{e.v}) in PassageWrap";
                    edges[e] = t;
                }
            }
            foreach (var kv in edges)
                if (!edges.ContainsKey((kv.Key.Item2, kv.Key.Item1)))
                    return $"open boundary edge ({kv.Key.Item1},{kv.Key.Item2}) in PassageWrap";
            var (vn, vd) = ExactMeshVolume6(res);
            if (vn.Sign <= 0) return $"PassageWrap volume <= 0 ({vn}/{vd})";

            // 2. EVERY input vertex and input triangle centroid strictly inside Result (winding number == +1)
            foreach (int v in input.VertexIndices()) {
                double w = IndWindingNumber(res, input.GetVertex(v));
                if (w < 0.75) return $"input vertex {v} is NOT inside PassageWrap result (winding={w:F3})";
            }
            foreach (int t in input.TriangleIndices()) {
                Index3i tv = input.GetTriangle(t);
                Vector3d c = (input.GetVertex(tv.a) + input.GetVertex(tv.b) + input.GetVertex(tv.c)) / 3.0;
                double w = IndWindingNumber(res, c);
                if (w < 0.75) return $"input tri {t} centroid is NOT inside PassageWrap result (winding={w:F3})";
            }

            // 3. EVERY pin polyline lies strictly outside Result AND keeps clearance >= pin.Radius!
            for (int pi = 0; pi < pins.Count; ++pi) {
                var pin = pins[pi];
                var axis = pin.Axis;
                double minDist = double.MaxValue;
                for (int k = 0; k < axis.Count; ++k) {
                    double w = IndWindingNumber(res, axis[k]);
                    if (Math.Abs(w) > 0.25) return $"pin[{pi}] point {k} is INSIDE PassageWrap result (winding={w:F3})";
                    if (k + 1 < axis.Count) {
                        Vector3d mid = 0.5 * (axis[k] + axis[k + 1]);
                        double wm = IndWindingNumber(res, mid);
                        if (Math.Abs(wm) > 0.25) return $"pin[{pi}] segment {k} midpoint is INSIDE PassageWrap result (winding={wm:F3})";
                        foreach (int t in res.TriangleIndices()) {
                            Index3i tv = res.GetTriangle(t);
                            double d = ExactSegTriDist(axis[k], axis[k + 1], res.GetVertex(tv.a), res.GetVertex(tv.b), res.GetVertex(tv.c));
                            if (d < minDist) minDist = d;
                        }
                    } else if (axis.Count == 1) {
                        foreach (int t in res.TriangleIndices()) {
                            Index3i tv = res.GetTriangle(t);
                            double d = Math.Sqrt(Math.Max(0.0, IndPointTriDistSq(axis[0], res.GetVertex(tv.a), res.GetVertex(tv.b), res.GetVertex(tv.c), out _)));
                            if (d < minDist) minDist = d;
                        }
                    }
                }
                if (minDist < pin.Radius - 1e-6)
                    return $"pin[{pi}] true clearance={minDist:G8} < pin.Radius={pin.Radius:G8} (passage blocked!)";
                if (wrap.PinResults != null && pi < wrap.PinResults.Length) {
                    var pr = wrap.PinResults[pi];
                    if (minDist < pr.ClearanceLow - 1e-5 || minDist > pr.ClearanceHigh + 1e-5)
                        return $"pin[{pi}] true clearance={minDist:G8} outside reported [{pr.ClearanceLow:G8}, {pr.ClearanceHigh:G8}]";
                }
            }
            return "";
        }

        static (IndRat x, IndRat y, IndRat z) ExactPointToIndRat(ExactPoint3 p, int scaleExp)
        {
            IndRat Scale(BigInteger coord)
            {
                if (coord.IsZero) return IndRat.Zero;
                if (scaleExp >= 0) return new IndRat(coord << scaleExp, p.W);
                return new IndRat(coord, p.W << (-scaleExp));
            }
            return (Scale(p.X), Scale(p.Y), Scale(p.Z));
        }

        /// <summary>
        /// Independent exact BigInteger verifier for PolyhedralCutCellMesher:
        ///  - Recomputes exact rational 6*V and vector-area closure per cell from ExactVertices & Faces.
        ///  - Checks positive cell volumes, exact sum per material against expected volumes, and point-in-cell partitioning!
        /// </summary>
        public static string CheckPolyhedralCutCellMesher(
            PolyhedralMesh3 pm,
            Dictionary<int, double> expectedVolByMaterial,
            IReadOnlyList<(Vector3d pt, int expectedMat)> probePoints = null,
            double volRelTol = 1e-6)
        {
            if (pm == null) return "PolyhedralMesh3 is null";
            var volByMat = new Dictionary<int, IndRat>();
            var exactVerts = new (IndRat x, IndRat y, IndRat z)[pm.ExactVertices.Count];
            for (int i = 0; i < exactVerts.Length; ++i)
                exactVerts[i] = ExactPointToIndRat(pm.ExactVertices[i], pm.ScaleExponent);

            foreach (var cell in pm.Cells) {
                IndRat v6 = IndRat.Zero;
                IndRat ax = IndRat.Zero, ay = IndRat.Zero, az = IndRat.Zero;

                void AccumLoop(int[] loop, bool reverse)
                {
                    if (loop == null || loop.Length < 3) return;
                    int n = loop.Length;
                    int idx(int k) => reverse ? loop[n - 1 - k] : loop[k];
                    var p0 = exactVerts[idx(0)];
                    for (int k = 1; k + 1 < n; ++k) {
                        var p1 = exactVerts[idx(k)];
                        var p2 = exactVerts[idx(k + 1)];
                        // Cross product (p1-p0) x (p2-p0) for closure check
                        IndRat ux = p1.x - p0.x, uy = p1.y - p0.y, uz = p1.z - p0.z;
                        IndRat vx = p2.x - p0.x, vy = p2.y - p0.y, vz = p2.z - p0.z;
                        ax = ax + (uy * vz - uz * vy);
                        ay = ay + (uz * vx - ux * vz);
                        az = az + (ux * vy - uy * vx);
                        // det(p0, p1, p2) = p0 . (p1 x p2)
                        IndRat c0 = p1.y * p2.z - p1.z * p2.y;
                        IndRat c1 = p1.z * p2.x - p1.x * p2.z;
                        IndRat c2 = p1.x * p2.y - p1.y * p2.x;
                        v6 = v6 + (p0.x * c0 + p0.y * c1 + p0.z * c2);
                    }
                }

                for (int i = 0; i < cell.FaceIds.Length; ++i) {
                    var face = pm.Faces[cell.FaceIds[i]];
                    bool rev = cell.FaceReversed[i];
                    AccumLoop(face.OuterLoop, rev);
                    if (face.HoleLoops != null)
                        foreach (var hole in face.HoleLoops) AccumLoop(hole, rev);
                }

                if (ax.Sign != 0 || ay.Sign != 0 || az.Sign != 0)
                    return $"cell[{cell.CellId}] is NOT closed (vector-area residual != 0)";
                if (v6.Sign <= 0)
                    return $"cell[{cell.CellId}] exact volume <= 0 ({v6.ToDouble()})";
                double cellVol = (v6 / new IndRat(6, 1)).ToDouble();
                if (Math.Abs(cell.Volume - cellVol) > Math.Max(1e-9, 1e-6 * cellVol))
                    return $"cell[{cell.CellId}] reported Volume={cell.Volume:G9} != exact={cellVol:G9}";
                if (!volByMat.ContainsKey(cell.MaterialId)) volByMat[cell.MaterialId] = IndRat.Zero;
                volByMat[cell.MaterialId] = volByMat[cell.MaterialId] + (v6 / new IndRat(6, 1));
            }

            // Check volumes add up per material!
            if (expectedVolByMaterial != null) {
                foreach (var kv in expectedVolByMaterial) {
                    double act = volByMat.TryGetValue(kv.Key, out var r) ? r.ToDouble() : 0.0;
                    if (Math.Abs(act - kv.Value) > Math.Max(1e-7, volRelTol * Math.Max(1.0, kv.Value)))
                        return $"material[{kv.Key}] volume sum={act:G10} != expected={kv.Value:G10}";
                }
                foreach (var kv in volByMat) {
                    if (!expectedVolByMaterial.ContainsKey(kv.Key) && kv.Value.Sign > 0)
                        return $"unexpected material[{kv.Key}] with volume={kv.Value.ToDouble():G9}";
                }
            }

            // Check point-in-cell partitioning via solid-angle partition of unity:
            // For any interior point of expMat (even on an internal cut plane between cells of expMat),
            // sum of cell winding numbers for expMat == 1 and for every other material == 0, with no inverted cell.
            if (probePoints != null && probePoints.Count > 0) {
                foreach (var (pt, expMat) in probePoints) {
                    var wByMat = new Dictionary<int, double>();
                    foreach (var cell in pm.Cells) {
                        double omega = CellWindingNumber(pm, cell, pt);
                        if (omega < -0.05)
                            return $"probe {pt} sees negative winding {omega:F3} in cell[{cell.CellId}] (mat={cell.MaterialId})";
                        if (!wByMat.ContainsKey(cell.MaterialId)) wByMat[cell.MaterialId] = 0.0;
                        wByMat[cell.MaterialId] += omega;
                    }
                    if (expMat < 0) {
                        foreach (var kv in wByMat)
                            if (Math.Abs(kv.Value) > 0.1)
                                return $"exterior probe {pt} has winding {kv.Value:F3} in material[{kv.Key}]";
                    } else {
                        double expW = wByMat.TryGetValue(expMat, out var v) ? v : 0.0;
                        if (Math.Abs(expW - 1.0) > 0.1)
                            return $"interior probe {pt} (expected mat={expMat}) has total winding {expW:F3} != 1";
                        foreach (var kv in wByMat)
                            if (kv.Key != expMat && Math.Abs(kv.Value) > 0.1)
                                return $"interior probe {pt} (expected mat={expMat}) also has winding {kv.Value:F3} in material[{kv.Key}]";
                    }
                }
            }
            return "";
        }

        static double CellWindingNumber(PolyhedralMesh3 pm, PolyhedralCell cell, Vector3d p)
        {
            double omega = 0;
            void AddLoop(int[] loop, bool reverse)
            {
                if (loop == null || loop.Length < 3) return;
                int n = loop.Length;
                int idx(int k) => reverse ? loop[n - 1 - k] : loop[k];
                Vector3d a = pm.Vertices[idx(0)] - p;
                for (int k = 1; k + 1 < n; ++k) {
                    Vector3d b = pm.Vertices[idx(k)] - p;
                    Vector3d c = pm.Vertices[idx(k + 1)] - p;
                    double la = a.Length, lb = b.Length, lc = c.Length;
                    if (la == 0 || lb == 0 || lc == 0) continue;
                    double num = a.Dot(b.Cross(c));
                    double den = la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb;
                    omega += 2.0 * Math.Atan2(num, den);
                }
            }
            for (int i = 0; i < cell.FaceIds.Length; ++i) {
                var face = pm.Faces[cell.FaceIds[i]];
                bool rev = cell.FaceReversed[i];
                AddLoop(face.OuterLoop, rev);
                if (face.HoleLoops != null)
                    foreach (var hole in face.HoleLoops) AddLoop(hole, rev);
            }
            return omega / (4.0 * Math.PI);
        }

        // =========================================================================
        // 4. Group 4 Independent Checker: IntrinsicTriangulation
        // =========================================================================

        public static string CheckIntrinsicTriangulation(
            DMesh3 input, IntrinsicTriangulation intr, bool expectDelaunay, bool checkCommonSubdivision = true)
        {
            // 1. Halfedge topology & positive triangle areas & triangle inequality
            double intrArea = 0;
            var angleSums = new double[intr.VertexCount];
            for (int t = 0; t < intr.TriangleCount; ++t) {
                int h0 = 3 * t, h1 = 3 * t + 1, h2 = 3 * t + 2;
                double l0 = intr.Length(h0), l1 = intr.Length(h1), l2 = intr.Length(h2);
                if (!(l0 > 0 && l1 > 0 && l2 > 0) || !double.IsFinite(l0) || !double.IsFinite(l1) || !double.IsFinite(l2))
                    return $"intrinsic tri {t} invalid edge lengths ({l0},{l1},{l2})";
                if (l0 + l1 <= l2 - 1e-12 || l1 + l2 <= l0 - 1e-12 || l2 + l0 <= l1 - 1e-12)
                    return $"intrinsic tri {t} violates triangle inequality ({l0},{l1},{l2})";
                double s = 0.5 * (l0 + l1 + l2);
                double a2 = Math.Max(0.0, s * (s - l0) * (s - l1) * (s - l2));
                intrArea += Math.Sqrt(a2);

                // Compute independent interior angles via Law of Cosines
                double Ang(double opp, double adj1, double adj2) {
                    double cosv = Math.Max(-1.0, Math.Min(1.0, (adj1 * adj1 + adj2 * adj2 - opp * opp) / (2.0 * adj1 * adj2)));
                    return Math.Acos(cosv);
                }
                // Corner at Tail(h0) is opposite h1 (edges h0 and h2)!
                double ang0 = Ang(l1, l0, l2);
                double ang1 = Ang(l2, l1, l0);
                double ang2 = Ang(l0, l2, l1);
                angleSums[intr.Tail(h0)] += ang0;
                angleSums[intr.Tail(h1)] += ang1;
                angleSums[intr.Tail(h2)] += ang2;

                // Twin symmetry & length equality
                int[] hs = { h0, h1, h2 };
                foreach (int h in hs) {
                    int tw = intr.Twin(h);
                    if (tw >= 0) {
                        if (intr.Twin(tw) != h) return $"Twin(Twin({h})) != {h}";
                        if (Math.Abs(intr.Length(h) - intr.Length(tw)) > 1e-9 * Math.Max(1.0, intr.Length(h)))
                            return $"Twin length mismatch on h={h}: {intr.Length(h)} vs {intr.Length(tw)}";
                    }
                }
            }

            // 2. Total surface area conservation (exact when MollificationDelta == 0)
            double inArea = 0;
            var inAngleByVid = new Dictionary<int, double>();
            foreach (int t in input.TriangleIndices()) {
                Index3i tv = input.GetTriangle(t);
                Vector3d a = input.GetVertex(tv.a), b = input.GetVertex(tv.b), c = input.GetVertex(tv.c);
                inArea += 0.5 * (b - a).Cross(c - a).Length;
                void AddAng(int vid, Vector3d p, Vector3d q, Vector3d r) {
                    Vector3d u = (q - p).Normalized, v = (r - p).Normalized;
                    double ang = Math.Acos(Math.Max(-1.0, Math.Min(1.0, u.Dot(v))));
                    inAngleByVid[vid] = (inAngleByVid.TryGetValue(vid, out double cur) ? cur : 0) + ang;
                }
                AddAng(tv.a, a, b, c); AddAng(tv.b, b, c, a); AddAng(tv.c, c, a, b);
            }
            if (intr.MollificationDelta == 0) {
                if (Math.Abs(intrArea - inArea) > Math.Max(1e-7, 1e-5 * inArea))
                    return $"Total area NOT conserved: intrinsic={intrArea:G10}, input={inArea:G10}";
                // Gauss-Bonnet: angle sum at every input vertex & 2*pi at every inserted interior vertex
                for (int i = 0; i < intr.VertexCount; ++i) {
                    if (!intr.IsInserted(i)) {
                        int vid = intr.VertexID(i);
                        double expAng = inAngleByVid[vid];
                        if (Math.Abs(angleSums[i] - expAng) > 1e-4)
                            return $"Gauss-Bonnet angle sum mismatch at input vertex {i} (vid={vid}): actual={angleSums[i]:G8}, expected={expAng:G8}";
                    } else if (!intr.IsBoundaryVertex(i)) {
                        if (Math.Abs(angleSums[i] - 2.0 * Math.PI) > 1e-4)
                            return $"Inserted interior vertex {i} angle sum={angleSums[i]:G8} != 2*pi";
                    }
                }
            }

            // 3. Delaunay cotan check
            if (expectDelaunay) {
                for (int h = 0; h < intr.HalfedgeCount; ++h) {
                    int tw = intr.Twin(h);
                    if (tw < 0 || tw < h) continue;
                    double sumCot = intr.OppositeCotan(h) + intr.OppositeCotan(tw);
                    if (sumCot < -1e-6)
                        return $"Edge h={h} violates Delaunay: cotA+cotB = {sumCot:G6} < 0";
                }
            }

            // 4. TraceEdge length & endpoint verification (when MollificationDelta == 0)
            if (intr.MollificationDelta == 0 && intr.HalfedgeCount <= 600) {
                for (int h = 0; h < intr.HalfedgeCount; ++h) {
                    int tw = intr.Twin(h);
                    if (tw >= 0 && tw < h) continue;
                    var path = intr.TraceEdge(h);
                    if (path == null || path.Count < 2) return $"TraceEdge({h}) returned < 2 points";
                    Vector3d pStart = intr.VertexPosition(intr.Tail(h));
                    Vector3d pEnd = intr.VertexPosition(intr.Head(h));
                    double len = intr.Length(h);
                    double tol = Math.Max(1e-4, 1e-3 * len);
                    if ((path[0] - pStart).Length > tol) return $"TraceEdge({h}) start drift {(path[0] - pStart).Length:G5}";
                    if ((path[path.Count - 1] - pEnd).Length > tol) return $"TraceEdge({h}) end drift {(path[path.Count - 1] - pEnd).Length:G5}";
                    double polyLen = 0;
                    for (int k = 0; k + 1 < path.Count; ++k) polyLen += (path[k + 1] - path[k]).Length;
                    if (Math.Abs(polyLen - len) > Math.Max(1e-4, 1e-3 * len))
                        return $"TraceEdge({h}) 3D unfolded length={polyLen:G8} != intrinsic Length={len:G8}";
                }
            }

            // 5. Common subdivision area conservation (both per-input-tri and per-intrinsic-tri!)
            if (checkCommonSubdivision && intr.MollificationDelta == 0) {
                var cs = intr.ExtractCommonSubdivision();
                if (cs.Status != CommonSubdivisionStatus.Success)
                    return $"ExtractCommonSubdivision failed: {cs.Status} {cs.Error}";
                double sumCsArea = 0;
                var areaByInTri = new Dictionary<int, double>();
                var areaByIntrTri = new double[intr.TriangleCount];
                foreach (var f in cs.Faces) {
                    if (f.Area < -1e-12) return $"common subdivision face negative area {f.Area}";
                    sumCsArea += f.Area;
                    areaByInTri[f.InputTriangle] = (areaByInTri.TryGetValue(f.InputTriangle, out double cur) ? cur : 0) + f.Area;
                    if (f.IntrinsicTriangle >= 0 && f.IntrinsicTriangle < intr.TriangleCount)
                        areaByIntrTri[f.IntrinsicTriangle] += f.Area;
                }
                if (Math.Abs(sumCsArea - inArea) > Math.Max(1e-6, 1e-4 * inArea))
                    return $"CommonSubdivision total area={sumCsArea:G9} != input area={inArea:G9}";
                for (int t = 0; t < intr.TriangleCount; ++t) {
                    double expT = intr.TriangleArea(t);
                    if (Math.Abs(areaByIntrTri[t] - expT) > Math.Max(1e-5, 1e-3 * Math.Max(1.0, expT)))
                        return $"CommonSubdivision intrinsic tri[{t}] area sum={areaByIntrTri[t]:G8} != TriangleArea={expT:G8} (MaxIntrinsicAreaError={cs.MaxIntrinsicAreaError:G6})";
                }
            }

            return "";
        }

        static bool IsFinite(Vector3d v) => double.IsFinite(v.x) && double.IsFinite(v.y) && double.IsFinite(v.z);
    }
}
