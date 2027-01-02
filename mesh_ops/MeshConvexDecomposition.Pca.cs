// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshConvexDecomposition
    {
        internal readonly struct CuttingPlane : IEquatable<CuttingPlane>
        {
            public readonly Vector3d Normal;
            public readonly double Offset;
            public readonly double StepSize;
            public readonly bool IsConcaveEdge;
            public readonly sbyte VoidSide;

            public CuttingPlane(Vector3d normal, double offset, double stepSize, bool isConcaveEdge = false, sbyte voidSide = 0)
            {
                Normal = normal;
                Offset = offset;
                StepSize = stepSize;
                IsConcaveEdge = isConcaveEdge;
                VoidSide = voidSide;
            }

            public bool Equals(CuttingPlane other)
            {
                return Normal.x == other.Normal.x && Normal.y == other.Normal.y && Normal.z == other.Normal.z
                    && Offset == other.Offset;
            }

            public override bool Equals(object obj) => obj is CuttingPlane p && Equals(p);

            public override int GetHashCode()
            {
                unchecked {
                    int h = Normal.x.GetHashCode();
                    h = h * 31 + Normal.y.GetHashCode();
                    h = h * 31 + Normal.z.GetHashCode();
                    return h * 31 + Offset.GetHashCode();
                }
            }
        }

        internal readonly struct PcaFrameResult
        {
            public readonly Vector3d Axis0, Axis1, Axis2;
            public readonly Vector3d Eigenvalues;
            public readonly int Regime; // 1 = distinct, 2 = 1 distinct + 2D plane, 3 = 3D isotropic
            public readonly Vector3d Centroid;

            public PcaFrameResult(Vector3d a0, Vector3d a1, Vector3d a2, Vector3d evals, int regime, Vector3d centroid)
            {
                Axis0 = a0; Axis1 = a1; Axis2 = a2;
                Eigenvalues = evals;
                Regime = regime;
                Centroid = centroid;
            }
        }

        // Pure algebraic cube root (no libm Math.Pow/Cbrt) for cross-platform determinism.
        internal static double DeterministicCbrt(double x)
        {
            if (x == 0.0 || double.IsNaN(x) || double.IsInfinity(x))
                return x;
            bool neg = x < 0.0;
            double ax = neg ? -x : x;
            // Scale by 2^(3k) so m is in [1, 8)
            int exp = 0;
            while (ax >= 8.0) { ax = ExactPoint3.ScaleB(ax, -3); exp++; }
            while (ax < 1.0) { ax = ExactPoint3.ScaleB(ax, 3); exp--; }
            // Initial guess on [1, 8)
            double y = 1.0 + (ax - 1.0) / 7.0;
            // 7 Newton-Raphson iterations: y <- (2y + ax / y^2) / 3
            for (int i = 0; i < 7; ++i)
                y = (2.0 * y + ax / (y * y)) / 3.0;
            double r = ExactPoint3.ScaleB(y, exp);
            return neg ? -r : r;
        }

        static Vector3d NormalizeSafe(Vector3d v, Vector3d fallback)
        {
            double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
            double m = Math.Max(ax, Math.Max(ay, az));
            if (m == 0.0 || double.IsNaN(m) || double.IsInfinity(m))
                return fallback;
            double sx = v.x / m, sy = v.y / m, sz = v.z / m;
            double len = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            if (len == 0.0 || double.IsNaN(len))
                return fallback;
            return new Vector3d(sx / len, sy / len, sz / len);
        }

        static void CanonicalizeTriOrder(DMesh3 mesh, out List<int> sortedTids, out Vector3d[] triCentroids, out double[] triAreas, out Vector3d[] triNormals)
        {
            int tc = mesh.TriangleCount;
            sortedTids = new List<int>(tc);
            var keys = new List<(long kx, long ky, long kz, int tid)>(tc);
            // Compute tight scale for deterministic rounding of centroid keys
            AxisAlignedBox3d b = UsedBounds(mesh);
            double span = Math.Max(b.MaxDim, 1e-30);
            double invQuant = ExactPoint3.ScaleB(1.0, 20) / span; // 2^20 bins across extent

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a);
                Vector3d c = mesh.GetVertex(t.b);
                Vector3d d = mesh.GetVertex(t.c);
                Vector3d mid = (a + c + d) / 3.0;
                Vector3d rel = mid - b.Min;
                long kx = ClampToLong(rel.x * invQuant);
                long ky = ClampToLong(rel.y * invQuant);
                long kz = ClampToLong(rel.z * invQuant);
                keys.Add((kx, ky, kz, tid));
            }
            keys.Sort((p, q) => {
                int c = p.kx.CompareTo(q.kx);
                if (c != 0) return c;
                c = p.ky.CompareTo(q.ky);
                if (c != 0) return c;
                c = p.kz.CompareTo(q.kz);
                if (c != 0) return c;
                return p.tid.CompareTo(q.tid);
            });

            triCentroids = new Vector3d[tc];
            triAreas = new double[tc];
            triNormals = new Vector3d[tc];
            for (int i = 0; i < tc; ++i) {
                int tid = keys[i].tid;
                sortedTids.Add(tid);
                Index3i t = mesh.GetTriangle(tid);
                Vector3d va = mesh.GetVertex(t.a);
                Vector3d vb = mesh.GetVertex(t.b);
                Vector3d vc = mesh.GetVertex(t.c);
                triCentroids[i] = (va + vb + vc) / 3.0;
                Vector3d cr = (vb - va).Cross(vc - va);
                double len = cr.Length;
                triAreas[i] = 0.5 * len;
                triNormals[i] = len > 0.0 ? cr / len : Vector3d.Zero;
            }
        }

        static long ClampToLong(double v)
        {
            if (double.IsNaN(v) || v <= -1e15) return -1_000_000_000_000_000L;
            if (v >= 1e15) return 1_000_000_000_000_000L;
            return (long)Math.Round(v);
        }

        /// <summary>
        /// Compute deterministic area-weighted canonical PCA frame with 3-regime spectral symmetry
        /// resolution and analytic third-central-moment sign resolution (issue #3084, decision 3A).
        /// Pure algebraic IEEE-754 arithmetic (no libm Acos/Pow).
        /// </summary>
        internal static PcaFrameResult ComputeDeterministicPcaFrame(DMesh3 mesh, Vector3d[] hullVertices = null)
        {
            CanonicalizeTriOrder(mesh, out List<int> tids, out Vector3d[] centroids, out double[] areas, out Vector3d[] normals);

            double totalArea = 0.0;
            Vector3d mu = Vector3d.Zero;
            for (int i = 0; i < tids.Count; ++i) {
                double a = areas[i];
                if (a <= 0.0) continue;
                totalArea += a;
                mu += a * centroids[i];
            }
            if (totalArea <= 0.0)
                return new PcaFrameResult(Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, Vector3d.Zero, 3, Vector3d.Zero);
            mu /= totalArea;

            // Analytic surface covariance: (1/A) Σ (A_t/12) * (aa^T + bb^T + cc^T + (a+b+c)(a+b+c)^T)
            double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
            for (int i = 0; i < tids.Count; ++i) {
                double area = areas[i];
                if (area <= 0.0) continue;
                Index3i t = mesh.GetTriangle(tids[i]);
                Vector3d a = mesh.GetVertex(t.a) - mu;
                Vector3d b = mesh.GetVertex(t.b) - mu;
                Vector3d c = mesh.GetVertex(t.c) - mu;
                Vector3d s = a + b + c;
                double w = area / 12.0;
                c00 += w * (a.x * a.x + b.x * b.x + c.x * c.x + s.x * s.x);
                c01 += w * (a.x * a.y + b.x * b.y + c.x * c.y + s.x * s.y);
                c02 += w * (a.x * a.z + b.x * b.z + c.x * c.z + s.x * s.z);
                c11 += w * (a.y * a.y + b.y * b.y + c.y * c.y + s.y * s.y);
                c12 += w * (a.y * a.z + b.y * b.z + c.y * c.z + s.y * s.z);
                c22 += w * (a.z * a.z + b.z * b.z + c.z * c.z + s.z * s.z);
            }
            c00 /= totalArea; c01 /= totalArea; c02 /= totalArea;
            c11 /= totalArea; c12 /= totalArea; c22 /= totalArea;

            Jacobi3x3(c00, c01, c02, c11, c12, c22, out double[] evals, out Vector3d[] evecs);
            double trace = Math.Max(0.0, evals[0] + evals[1] + evals[2]);
            double deltaEig = 0.02 * trace;

            if (trace <= 0.0)
                return new PcaFrameResult(Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, Vector3d.Zero, 3, mu);

            bool g01 = (evals[0] - evals[1]) <= deltaEig;
            bool g12 = (evals[1] - evals[2]) <= deltaEig;

            int regime;
            Vector3d u0, u1, u2;
            double lam0 = evals[0], lam1 = evals[1];

            if (!g01 && !g12) {
                // Regime 1: all three eigenvalues distinct.
                regime = 1;
                u0 = evecs[0];
                u1 = evecs[1];
                u2 = evecs[2];
            } else if (g01 && g12) {
                // Regime 3: 3D isotropic — try dominant orthogonal face-normal triad, else world axes.
                regime = 3;
                if (TryDominantNormalTriad(areas, normals, totalArea, out Vector3d t0, out Vector3d t1)) {
                    u0 = t0;
                    u1 = t1;
                } else {
                    u0 = Vector3d.AxisX;
                    u1 = Vector3d.AxisY;
                }
                u2 = NormalizeSafe(u0.Cross(u1), Vector3d.AxisZ);
            } else {
                // Regime 2: 1 distinct axis + 1 degenerate 2D plane.
                regime = 2;
                Vector3d uUniq = g01 ? evecs[2] : evecs[0];
                double lamUniq = g01 ? evals[2] : evals[0];
                double lamPlane = g01 ? 0.5 * (evals[0] + evals[1]) : 0.5 * (evals[1] + evals[2]);

                // Orient uUniq deterministically before deriving in-plane frame.
                uUniq = ResolveAxisSign(mesh, tids, areas, mu, totalArea, uUniq, lamUniq);

                Vector3d uA;
                if (!TryPlaneNormalAxis(areas, normals, uUniq, out uA)) {
                    if (!TryMinBox2Axis(hullVertices, mesh, uUniq, out uA)) {
                        uA = SmallestDotWorldAxisPerp(uUniq);
                    }
                }
                Vector3d uB = NormalizeSafe(uUniq.Cross(uA), Vector3d.AxisZ);
                u0 = uUniq;
                u1 = uA;
                u2 = uB;
                lam0 = lamUniq;
                lam1 = lamPlane;
            }

            if (regime != 2) {
                u0 = ResolveAxisSign(mesh, tids, areas, mu, totalArea, u0, lam0);
                u1 = ResolveAxisSign(mesh, tids, areas, mu, totalArea, u1, lam1);
            } else {
                u1 = ResolveAxisSign(mesh, tids, areas, mu, totalArea, u1, lam1);
            }
            // Enforce right-handed orthonormal triad.
            u1 = NormalizeSafe(u1 - u0.Dot(u1) * u0, SmallestDotWorldAxisPerp(u0));
            u2 = NormalizeSafe(u0.Cross(u1), Vector3d.AxisZ);

            return new PcaFrameResult(u0, u1, u2, new Vector3d(evals[0], evals[1], evals[2]), regime, mu);
        }

        // Fixed-order cyclic 3×3 Jacobi eigensolver (pure +, -, *, /, sqrt).
        static void Jacobi3x3(
            double c00, double c01, double c02, double c11, double c12, double c22,
            out double[] evals, out Vector3d[] evecs)
        {
            double[,] a = {
                { c00, c01, c02 },
                { c01, c11, c12 },
                { c02, c12, c22 }
            };
            double[,] v = {
                { 1, 0, 0 },
                { 0, 1, 0 },
                { 0, 0, 1 }
            };
            double trace = Math.Abs(c00) + Math.Abs(c11) + Math.Abs(c22);
            double tol = 1e-15 * trace;
            int[] ps = { 0, 0, 1 };
            int[] qs = { 1, 2, 2 };

            for (int sweep = 0; sweep < 50; ++sweep) {
                double maxOff = Math.Max(Math.Abs(a[0, 1]), Math.Max(Math.Abs(a[0, 2]), Math.Abs(a[1, 2])));
                if (maxOff <= tol)
                    break;
                for (int k = 0; k < 3; ++k) {
                    int p = ps[k], q = qs[k];
                    double apq = a[p, q];
                    if (Math.Abs(apq) <= tol)
                        continue;
                    double app = a[p, p], aqq = a[q, q];
                    double tau = (aqq - app) / (2.0 * apq);
                    double t = tau >= 0.0
                        ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau))
                        : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));
                    double c = 1.0 / Math.Sqrt(1.0 + t * t);
                    double s = t * c;

                    a[p, p] = app - t * apq;
                    a[q, q] = aqq + t * apq;
                    a[p, q] = 0.0;
                    a[q, p] = 0.0;

                    int r = 3 - p - q;
                    double arp = a[r, p], arq = a[r, q];
                    a[r, p] = a[p, r] = c * arp - s * arq;
                    a[r, q] = a[q, r] = s * arp + c * arq;

                    for (int row = 0; row < 3; ++row) {
                        double vrp = v[row, p], vrq = v[row, q];
                        v[row, p] = c * vrp - s * vrq;
                        v[row, q] = s * vrp + c * vrq;
                    }
                }
            }

            evals = new[] { a[0, 0], a[1, 1], a[2, 2] };
            evecs = new[] {
                NormalizeSafe(new Vector3d(v[0, 0], v[1, 0], v[2, 0]), Vector3d.AxisX),
                NormalizeSafe(new Vector3d(v[0, 1], v[1, 1], v[2, 1]), Vector3d.AxisY),
                NormalizeSafe(new Vector3d(v[0, 2], v[1, 2], v[2, 2]), Vector3d.AxisZ)
            };

            // Sort descending by eigenvalue (stable deterministic 3-element sort).
            for (int i = 0; i < 2; ++i) {
                for (int j = i + 1; j < 3; ++j) {
                    if (evals[j] > evals[i]) {
                        double te = evals[i]; evals[i] = evals[j]; evals[j] = te;
                        Vector3d tv = evecs[i]; evecs[i] = evecs[j]; evecs[j] = tv;
                    }
                }
            }
            for (int i = 0; i < 3; ++i) {
                if (evals[i] < 0.0) evals[i] = 0.0;
            }
        }

        // Analytic area-weighted third central moment sign rule + lexicographic coordinate fallback.
        static Vector3d ResolveAxisSign(
            DMesh3 mesh, List<int> tids, double[] areas, Vector3d mu, double totalArea, Vector3d axis, double lambda)
        {
            double m3 = 0.0;
            for (int i = 0; i < tids.Count; ++i) {
                double area = areas[i];
                if (area <= 0.0) continue;
                Index3i t = mesh.GetTriangle(tids[i]);
                double sa = (mesh.GetVertex(t.a) - mu).Dot(axis);
                double sb = (mesh.GetVertex(t.b) - mu).Dot(axis);
                double sc = (mesh.GetVertex(t.c) - mu).Dot(axis);
                m3 += (area / 10.0) * ((sa + sb + sc) * (sa * sa + sb * sb + sc * sc) + sa * sb * sc);
            }
            m3 /= totalArea;
            double thresh = lambda > 0.0 ? 1e-3 * lambda * Math.Sqrt(lambda) : 0.0;
            if (Math.Abs(m3) > thresh && thresh > 0.0)
                return m3 > 0.0 ? axis : -axis;

            // Centrosymmetric fallback: orient largest-magnitude component positive (1e-12 tie-break x, y, z).
            double ax = Math.Abs(axis.x), ay = Math.Abs(axis.y), az = Math.Abs(axis.z);
            double max = Math.Max(ax, Math.Max(ay, az));
            const double tie = 1e-12;
            if (ax >= max - tie * max) return axis.x >= 0.0 ? axis : -axis;
            if (ay >= max - tie * max) return axis.y >= 0.0 ? axis : -axis;
            return axis.z >= 0.0 ? axis : -axis;
        }

        static Vector3d SmallestDotWorldAxisPerp(Vector3d u)
        {
            double ax = Math.Abs(u.x), ay = Math.Abs(u.y), az = Math.Abs(u.z);
            Vector3d pick = (ax <= ay && ax <= az) ? Vector3d.AxisX
                          : (ay <= az) ? Vector3d.AxisY : Vector3d.AxisZ;
            return NormalizeSafe(pick - pick.Dot(u) * u, Vector3d.AxisX);
        }

        struct NormalCluster
        {
            public Vector3d SumNormal;
            public double Area;
        }

        static bool TryDominantNormalTriad(double[] areas, Vector3d[] normals, double totalArea, out Vector3d u0, out Vector3d u1)
        {
            u0 = Vector3d.AxisX;
            u1 = Vector3d.AxisY;
            const double cos1Deg = 0.9998476951563913;
            const double cos85Deg = 0.08715574274765817; // |dot| <= cos(85°) => within 5° of orthogonal

            var clusters = ClusterAntipodalNormals(areas, normals, cos1Deg, 0.0);
            if (clusters.Count < 2)
                return false;
            clusters.Sort((a, b) => b.Area.CompareTo(a.Area));
            if (clusters[0].Area < 0.10 * totalArea)
                return false;

            Vector3d n0 = NormalizeSafe(clusters[0].SumNormal, Vector3d.AxisX);
            for (int i = 1; i < clusters.Count; ++i) {
                if (clusters[i].Area < 0.10 * totalArea)
                    break;
                Vector3d ni = NormalizeSafe(clusters[i].SumNormal, Vector3d.AxisY);
                if (Math.Abs(n0.Dot(ni)) <= cos85Deg) {
                    u0 = n0;
                    u1 = NormalizeSafe(ni - ni.Dot(n0) * n0, SmallestDotWorldAxisPerp(n0));
                    return true;
                }
            }
            return false;
        }

        static bool TryPlaneNormalAxis(double[] areas, Vector3d[] normals, Vector3d uUniq, out Vector3d uA)
        {
            uA = Vector3d.AxisX;
            const double cos1Deg = 0.9998476951563913;
            const double cos85Deg = 0.08715574274765817;

            var clusters = new List<NormalCluster>();
            double projTotal = 0.0;
            for (int i = 0; i < areas.Length; ++i) {
                double a = areas[i];
                if (a <= 0.0) continue;
                Vector3d n = normals[i];
                Vector3d proj = n - n.Dot(uUniq) * uUniq;
                double plen = proj.Length;
                if (plen < 0.5) continue;
                Vector3d pn = proj / plen;
                projTotal += a;
                AddToCluster(clusters, pn, a, cos1Deg);
            }
            if (projTotal <= 0.0 || clusters.Count == 0)
                return false;
            clusters.Sort((x, y) => y.Area.CompareTo(x.Area));
            if (clusters[0].Area < 0.10 * projTotal)
                return false;
            Vector3d n0 = NormalizeSafe(clusters[0].SumNormal, SmallestDotWorldAxisPerp(uUniq));
            double secondNonOrth = 0.0;
            for (int i = 1; i < clusters.Count; ++i) {
                Vector3d ni = NormalizeSafe(clusters[i].SumNormal, n0);
                if (Math.Abs(n0.Dot(ni)) > cos85Deg) {
                    secondNonOrth = clusters[i].Area;
                    break;
                }
            }
            // Spec §4: dominant cluster area must exceed the second non-orthogonal cluster by >= 5% of total projected area.
            if (clusters[0].Area - secondNonOrth < 0.05 * projTotal)
                return false;
            uA = n0;
            return true;
        }

        static List<NormalCluster> ClusterAntipodalNormals(double[] areas, Vector3d[] normals, double cosTol, double minLen)
        {
            var clusters = new List<NormalCluster>();
            for (int i = 0; i < areas.Length; ++i) {
                double a = areas[i];
                if (a <= 0.0) continue;
                Vector3d n = normals[i];
                if (n.LengthSquared <= minLen * minLen) continue;
                AddToCluster(clusters, n, a, cosTol);
            }
            return clusters;
        }

        static void AddToCluster(List<NormalCluster> clusters, Vector3d n, double area, double cosTol)
        {
            int bestIdx = -1;
            double bestAbsDot = cosTol;
            double bestSign = 1.0;
            for (int i = 0; i < clusters.Count; ++i) {
                Vector3d cn = NormalizeSafe(clusters[i].SumNormal, n);
                double dot = cn.Dot(n);
                double ad = Math.Abs(dot);
                if (ad >= bestAbsDot) {
                    bestAbsDot = ad;
                    bestIdx = i;
                    bestSign = dot >= 0.0 ? 1.0 : -1.0;
                }
            }
            if (bestIdx >= 0) {
                NormalCluster c = clusters[bestIdx];
                c.SumNormal += bestSign * area * n;
                c.Area += area;
                clusters[bestIdx] = c;
            } else {
                clusters.Add(new NormalCluster { SumNormal = area * n, Area = area });
            }
        }

        static bool TryMinBox2Axis(Vector3d[] hullVertices, DMesh3 mesh, Vector3d uUniq, out Vector3d uA)
        {
            uA = Vector3d.AxisX;
            Vector3d e1 = SmallestDotWorldAxisPerp(uUniq);
            Vector3d e2 = NormalizeSafe(uUniq.Cross(e1), Vector3d.AxisY);

            var pts2 = new List<Vector2d>();
            if (hullVertices != null && hullVertices.Length >= 3) {
                for (int i = 0; i < hullVertices.Length; ++i)
                    pts2.Add(new Vector2d(hullVertices[i].Dot(e1), hullVertices[i].Dot(e2)));
            } else {
                foreach (int vid in UsedVertexIdsSorted(mesh)) {
                    Vector3d v = mesh.GetVertex(vid);
                    pts2.Add(new Vector2d(v.Dot(e1), v.Dot(e2)));
                }
            }
            if (pts2.Count < 3)
                return false;

            var mb = new ContMinBox2(pts2, 1e-12, QueryNumberType.QT_DOUBLE, false);
            double ex = mb.MinBox.Extent.x, ey = mb.MinBox.Extent.y;
            double maxE = Math.Max(ex, ey), minE = Math.Min(ex, ey);
            if (minE <= 0.0 || maxE / minE < 1.02)
                return false;
            Vector2d ax2 = ex >= ey ? mb.MinBox.AxisX : mb.MinBox.AxisY;
            uA = NormalizeSafe(ax2.x * e1 + ax2.y * e2, e1);
            return true;
        }

        /// <summary>
        /// Extract top-K rotation-equivariant concave-edge cutting planes (Thul et al. 2018 / issue #3084 3A):
        /// interior edges whose dihedral exceeds π + 10° (reflex certified via ExactPredicates.Orient3d).
        /// Proposes both incident face planes and the dihedral bisector plane, deduplicated and ranked by
        /// summed reflex-edge length.
        /// </summary>
        internal static List<CuttingPlane> ExtractConcaveEdgePlanes(DMesh3 mesh, double refScale, int maxPlanes = 12)
        {
            var result = new List<CuttingPlane>();
            if (mesh == null || mesh.TriangleCount == 0 || maxPlanes <= 0)
                return result;

            const double cos170 = -0.984807753012208; // cos(170°) -> dihedral > 190° => dot(n0, n1) < cos(10°) = 0.9848
            const double cos10 = 0.984807753012208;
            const double cos2Deg = 0.9993908270190958;
            double offsetTol = 1e-3 * refScale;
            double stepSize = 0.05 * refScale;

            var table = new ConcavePlaneTable(cos2Deg, offsetTol);
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                Vector3d a = mesh.GetVertex(ev.a);
                Vector3d b = mesh.GetVertex(ev.b);
                Index3i t0 = mesh.GetTriangle(et.a);
                Index3i t1 = mesh.GetTriangle(et.b);

                // Find vertex of t1 opposite edge (ev.a, ev.b)
                int opp1 = t1.a != ev.a && t1.a != ev.b ? t1.a : (t1.b != ev.a && t1.b != ev.b ? t1.b : t1.c);
                // Orient3d > 0 means opp1 is strictly in front of t0's plane => concave / reflex edge!
                if (ExactPredicates.Orient3d(mesh.GetVertex(t0.a), mesh.GetVertex(t0.b), mesh.GetVertex(t0.c), mesh.GetVertex(opp1)) <= 0)
                    continue;

                Vector3d n0 = NormalizeSafe((mesh.GetVertex(t0.b) - mesh.GetVertex(t0.a)).Cross(mesh.GetVertex(t0.c) - mesh.GetVertex(t0.a)), Vector3d.Zero);
                Vector3d n1 = NormalizeSafe((mesh.GetVertex(t1.b) - mesh.GetVertex(t1.a)).Cross(mesh.GetVertex(t1.c) - mesh.GetVertex(t1.a)), Vector3d.Zero);
                if (n0 == Vector3d.Zero || n1 == Vector3d.Zero)
                    continue;
                // Reflex dihedral > pi + 10° <=> angle between outward normals > 10° <=> dot(n0, n1) < cos(10°).
                double nd = n0.Dot(n1);
                if (nd > cos10 || nd < cos170)
                    continue;

                double edgeLen = a.Distance(b);
                if (edgeLen <= 0.0) continue;

                table.Add(n0, n0.Dot(a), edgeLen, voidSide: 1);
                table.Add(n1, n1.Dot(a), edgeLen, voidSide: 1);
                // Bisector plane through edge tangent and n0 + n1
                Vector3d edgeDir = NormalizeSafe(b - a, Vector3d.AxisX);
                Vector3d avgN = NormalizeSafe(n0 + n1, Vector3d.Zero);
                if (avgN != Vector3d.Zero) {
                    Vector3d bisectorN = NormalizeSafe(edgeDir.Cross(avgN), Vector3d.Zero);
                    if (bisectorN != Vector3d.Zero)
                        table.Add(bisectorN, bisectorN.Dot(a), edgeLen, voidSide: 0);
                }
            }

            var raw = table.Entries;
            raw.Sort((x, y) => {
                int c = y.Weight.CompareTo(x.Weight);
                if (c != 0) return c;
                c = x.Normal.x.CompareTo(y.Normal.x);
                if (c != 0) return c;
                c = x.Normal.y.CompareTo(y.Normal.y);
                if (c != 0) return c;
                return x.Normal.z.CompareTo(y.Normal.z);
            });

            int take = Math.Min(maxPlanes, raw.Count);
            for (int i = 0; i < take; ++i)
                result.Add(new CuttingPlane(raw[i].Normal, raw[i].Offset, stepSize, isConcaveEdge: true, voidSide: raw[i].VoidSide));
            return result;
        }

        /// <summary>
        /// Offset-bucketed plane deduplicator that is bit-identical to a linear first-match scan:
        /// always merges into the lowest matching index across neighboring positive and mirrored
        /// offset buckets (plus overflow), preserving insertion order, weights, and void-side flags.
        /// </summary>
        internal sealed class ConcavePlaneTable
        {
            private readonly double _cosTol;
            private readonly double _offsetTol;
            private readonly double _bucketWidth;
            private readonly bool _useBuckets;
            private readonly Dictionary<int, List<int>> _buckets;
            private readonly List<int> _overflow;
            private readonly List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)> _list;

            public List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)> Entries => _list;

            public ConcavePlaneTable(double cosTol, double offsetTol)
            {
                _cosTol = cosTol;
                _offsetTol = offsetTol;
                // 0.1% wider than offsetTol guarantees |a - b| <= offsetTol => |floor(a/h) - floor(b/h)| <= 1
                // for all finite a, b with |x/h| < 1e9, including IEEE-754 rounding.
                double h = offsetTol * 1.001;
                _useBuckets = offsetTol > 0.0 && !double.IsInfinity(h) && !double.IsNaN(h) && h > offsetTol;
                _bucketWidth = h;
                _buckets = _useBuckets ? new Dictionary<int, List<int>>() : null;
                _overflow = new List<int>();
                _list = new List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)>();
            }

            public void Add(Vector3d n, double offset, double weight, sbyte voidSide)
            {
                // Canonicalize sign of n (largest-magnitude component positive)
                double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
                if ((ax >= ay && ax >= az && n.x < 0) ||
                    (ay > ax && ay >= az && n.y < 0) ||
                    (az > ax && az > ay && n.z < 0)) {
                    n = -n;
                    offset = -offset;
                    voidSide = (sbyte)(-voidSide);
                }

                double qPos = _useBuckets ? offset / _bucketWidth : double.NaN;
                bool inRange = _useBuckets && Math.Abs(qPos) < 1e9;

                if (!inRange) {
                    for (int i = 0; i < _list.Count; ++i) {
                        var item = _list[i];
                        double dot = item.Normal.Dot(n);
                        if (dot >= _cosTol && Math.Abs(item.Offset - offset) <= _offsetTol) {
                            sbyte vs = item.VoidSide != 0 ? item.VoidSide : voidSide;
                            _list[i] = (item.Normal, item.Offset, item.Weight + weight, vs);
                            return;
                        }
                        if (dot <= -_cosTol && Math.Abs(item.Offset + offset) <= _offsetTol) {
                            sbyte vs = item.VoidSide != 0 ? item.VoidSide : (sbyte)(-voidSide);
                            _list[i] = (item.Normal, item.Offset, item.Weight + weight, vs);
                            return;
                        }
                    }
                    int newIdx = _list.Count;
                    _list.Add((n, offset, weight, voidSide));
                    if (_useBuckets)
                        _overflow.Add(newIdx);
                    return;
                }

                int bPos = (int)Math.Floor(qPos);
                int bNeg = (int)Math.Floor(-qPos);

                int bestIdx = int.MaxValue;
                bool bestMirrored = false;

                SearchBucket(bPos - 1, n, offset, ref bestIdx, ref bestMirrored);
                SearchBucket(bPos, n, offset, ref bestIdx, ref bestMirrored);
                SearchBucket(bPos + 1, n, offset, ref bestIdx, ref bestMirrored);

                for (int k = bNeg - 1; k <= bNeg + 1; ++k) {
                    if (k < bPos - 1 || k > bPos + 1)
                        SearchBucket(k, n, offset, ref bestIdx, ref bestMirrored);
                }

                if (_overflow.Count > 0)
                    SearchIndices(_overflow, n, offset, ref bestIdx, ref bestMirrored);

                if (bestIdx < _list.Count) {
                    var item = _list[bestIdx];
                    sbyte vs = item.VoidSide != 0 ? item.VoidSide : (bestMirrored ? (sbyte)(-voidSide) : voidSide);
                    _list[bestIdx] = (item.Normal, item.Offset, item.Weight + weight, vs);
                    return;
                }

                int idx = _list.Count;
                _list.Add((n, offset, weight, voidSide));
                if (!_buckets.TryGetValue(bPos, out List<int> bucket)) {
                    bucket = new List<int>();
                    _buckets[bPos] = bucket;
                }
                bucket.Add(idx);
            }

            private void SearchBucket(int key, Vector3d n, double offset, ref int bestIdx, ref bool bestMirrored)
            {
                if (_buckets.TryGetValue(key, out List<int> indices))
                    SearchIndices(indices, n, offset, ref bestIdx, ref bestMirrored);
            }

            private void SearchIndices(List<int> indices, Vector3d n, double offset, ref int bestIdx, ref bool bestMirrored)
            {
                for (int k = 0; k < indices.Count; ++k) {
                    int i = indices[k];
                    if (i >= bestIdx)
                        break;
                    var item = _list[i];
                    double dot = item.Normal.Dot(n);
                    if (dot >= _cosTol && Math.Abs(item.Offset - offset) <= _offsetTol) {
                        bestIdx = i;
                        bestMirrored = false;
                        break;
                    }
                    if (dot <= -_cosTol && Math.Abs(item.Offset + offset) <= _offsetTol) {
                        bestIdx = i;
                        bestMirrored = true;
                        break;
                    }
                }
            }
        }

        static List<int> UsedVertexIdsSorted(DMesh3 mesh)
        {
            int maxV = mesh.MaxVertexID;
            var used = new bool[maxV];
            var list = new List<int>(mesh.VertexCount);
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                if (!used[t.a]) { used[t.a] = true; list.Add(t.a); }
                if (!used[t.b]) { used[t.b] = true; list.Add(t.b); }
                if (!used[t.c]) { used[t.c] = true; list.Add(t.c); }
            }
            list.Sort();
            return list;
        }

        static AxisAlignedBox3d UsedBounds(DMesh3 mesh)
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            int maxV = mesh.MaxVertexID;
            var used = new bool[maxV];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                if (!used[t.a]) { used[t.a] = true; b.Contain(mesh.GetVertex(t.a)); }
                if (!used[t.b]) { used[t.b] = true; b.Contain(mesh.GetVertex(t.b)); }
                if (!used[t.c]) { used[t.c] = true; b.Contain(mesh.GetVertex(t.c)); }
            }
            return b;
        }
    }
}
