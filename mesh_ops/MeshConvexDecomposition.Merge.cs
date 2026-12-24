// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    public partial class MeshConvexDecomposition
    {
        // Certified boundary Hausdorff distance between a closed part and its convex hull using
        // MeshHausdorffDistance (Sacht & Jacobson SGP 2024, CertifiedUpper = true, StopAboveLowerBound).
        internal static bool VerifyConcavityCertified(
            DMesh3 part,
            DMesh3 hullMesh,
            double hullVol,
            double partVol,
            double volumeWeight,
            double tauWork,
            double rootDiameterWork,
            out double hbLow,
            out double hbHigh,
            out double rv,
            out double concavity,
            out bool withinThreshold,
            Func<bool> cancelF = null)
        {
            double dVol = Math.Max(0.0, hullVol - partVol);
            rv = DeterministicCbrt(3.0 * dVol / (4.0 * Math.PI));
            double weightedRv = volumeWeight * rv;
            if (weightedRv > tauWork) {
                // Already exceeds threshold via exact volume surrogate — skip expensive Hausdorff!
                hbLow = 0.0;
                hbHigh = double.NaN;
                concavity = weightedRv;
                withinThreshold = false;
                return true;
            }

            double tolerance = Math.Max(1e-7 * rootDiameterWork, 0.02 * Math.Max(tauWork, 1e-12 * rootDiameterWork));

            // (#3130) a part beyond the threshold mostly shows it from the hull's side after a few hundred subdivisions, while the other
            // direction uses up its whole limit first on a part whose faces lie on the hull
            if (RejectFromHullSide(part, hullMesh, tauWork, tolerance, cancelF, out hbLow, out hbHigh)) {
                concavity = Math.Max(hbHigh, weightedRv);
                withinThreshold = false;
                return true;
            }

            var hd = new MeshHausdorffDistance(part, hullMesh) {
                Symmetric = true,
                CertifiedUpper = true,
                Tolerance = tolerance,
                RelativeTolerance = 1e-4,
                StopAboveLowerBound = tauWork,
                MaxSubdivisions = 500000
            };
            if (cancelF != null)
                hd.CancelF = cancelF;

            if (!hd.Compute()) {
                hbLow = double.NaN;
                hbHigh = double.NaN;
                concavity = double.NaN;
                withinThreshold = false;
                return false;
            }

            hbLow = hd.LowerBound;
            hbHigh = hd.UpperBound;
            concavity = Math.Max(hbHigh, weightedRv);
            // If lower bound exceeded tauWork, definitely not within threshold;
            // if certified upper bound <= tauWork, definitely within threshold.
            // If not converged and hbLow <= tauWork < hbHigh, treat conservatively as exceeding threshold.
            withinThreshold = concavity <= tauWork;
            return true;
        }

        // the direction hull to part finds its point within a few hundred subdivisions, the coarse run of the other one needs some thousands
        const int RejectHullSideSubdivisions = 1024, RejectPartSideSubdivisions = 16384;

        // True if the part is shown to be farther than tauWork from its hull, with [low, high] a certified interval of the symmetric
        // distance: that of the direction hull to part. A coarse run of the other direction has to show that it stays within tauWork,
        // else the symmetric distance would stop in that direction and report its values.
        static bool RejectFromHullSide(
            DMesh3 part, DMesh3 hullMesh, double tauWork, double tolerance, Func<bool> cancelF, out double low, out double high)
        {
            low = high = double.NaN;
            var fromHull = new MeshHausdorffDistance(hullMesh, part) {
                Symmetric = false, CertifiedUpper = true, Tolerance = tolerance, RelativeTolerance = 1e-4,
                StopAboveLowerBound = tauWork, MaxSubdivisions = RejectHullSideSubdivisions
            };
            if (cancelF != null)
                fromHull.CancelF = cancelF;
            if (!fromHull.Compute() || !(fromHull.LowerBound > tauWork))
                return false;

            var fromPart = new MeshHausdorffDistance(part, hullMesh) {
                Symmetric = false, CertifiedUpper = true, Tolerance = 0.5 * tauWork, RelativeTolerance = 1e-4,
                MaxSubdivisions = RejectPartSideSubdivisions
            };
            if (cancelF != null)
                fromPart.CancelF = cancelF;
            if (!fromPart.Compute() || !(fromPart.UpperBound <= tauWork))
                return false;

            low = fromHull.LowerBound;
            high = fromHull.UpperBound;
            return true;
        }

        /// <summary>
        /// Exact interior-overlap test between two convex hulls via the Separating Axis Theorem:
        /// tests all facet normals of A and B plus all unique edge-edge cross products.
        /// Touching faces/edges/vertices return <c>false</c> (not interior-overlapping).
        /// </summary>
        internal static bool HullsOverlapInteriorExact(ConvexHull3 a, ConvexHull3 b)
        {
            if (a == null || b == null || a.Status != ConvexHull3.HullStatus.Success || b.Status != ConvexHull3.HullStatus.Success)
                return false;

            // Fast AABB reject (strict inequality allows boundary touch)
            AxisAlignedBox3d ba = PointsBounds(a.HullVertices);
            AxisAlignedBox3d bb = PointsBounds(b.HullVertices);
            if (ba.Max.x <= bb.Min.x || bb.Max.x <= ba.Min.x ||
                ba.Max.y <= bb.Min.y || bb.Max.y <= ba.Min.y ||
                ba.Max.z <= bb.Min.z || bb.Max.z <= ba.Min.z)
                return false;

            // Test all facet planes of A: if every vertex of B is on or in front of a facet of A, separated!
            if (HasSeparatingFacet(a, b) || HasSeparatingFacet(b, a))
                return false;

            // Test edge-edge cross-product separating axes
            var edgesA = ExtractUniqueEdges(a);
            var edgesB = ExtractUniqueEdges(b);
            for (int i = 0; i < edgesA.Count; ++i) {
                Vector3d da = a.HullVertices[edgesA[i].b] - a.HullVertices[edgesA[i].a];
                for (int j = 0; j < edgesB.Count; ++j) {
                    Vector3d db = b.HullVertices[edgesB[j].b] - b.HullVertices[edgesB[j].a];
                    Vector3d axis = da.Cross(db);
                    if (axis.x == 0.0 && axis.y == 0.0 && axis.z == 0.0)
                        continue;
                    if (IsSeparatingAxisExact(a.HullVertices, b.HullVertices, da, db))
                        return false;
                }
            }

            return true;
        }

        /// <summary>
        /// Interior-overlap test between two convex hulls with a contact separation tolerance.
        /// Returns <c>false</c> when the hulls are separated within <paramref name="contactTol"/>
        /// along any facet normal or edge-edge cross-product unit axis.
        /// </summary>
        internal static bool HullsOverlapInterior(ConvexHull3 a, ConvexHull3 b, double contactTol, bool commonPointShortcut = true)
        {
            if (contactTol <= 0.0)
                return HullsOverlapInteriorExact(a, b);
            if (a == null || b == null || a.Status != ConvexHull3.HullStatus.Success || b.Status != ConvexHull3.HullStatus.Success)
                return false;

            AxisAlignedBox3d ba = PointsBounds(a.HullVertices);
            AxisAlignedBox3d bb = PointsBounds(b.HullVertices);
            if (ba.Max.x <= bb.Min.x + contactTol || bb.Max.x <= ba.Min.x + contactTol ||
                ba.Max.y <= bb.Min.y + contactTol || bb.Max.y <= ba.Min.y + contactTol ||
                ba.Max.z <= bb.Min.z + contactTol || bb.Max.z <= ba.Min.z + contactTol)
                return false;

            if (HasSeparatingFacetTol(a, b, contactTol) || HasSeparatingFacetTol(b, a, contactTol))
                return false;

            // Overlapping pairs are the expensive case below: every edge pair is projected before the answer is known.
            if (commonPointShortcut && HaveDeepCommonPoint(a, b, ba, bb, contactTol))
                return true;

            var edgesA = ExtractUniqueEdges(a);
            var edgesB = ExtractUniqueEdges(b);
            var extremes = new Index4i(0, 0, 0, 0);
            for (int i = 0; i < edgesA.Count; ++i) {
                Vector3d da = a.HullVertices[edgesA[i].b] - a.HullVertices[edgesA[i].a];
                for (int j = 0; j < edgesB.Count; ++j) {
                    Vector3d db = b.HullVertices[edgesB[j].b] - b.HullVertices[edgesB[j].a];
                    double sinTheta = ScaleNormalizedCross(da, db, out Vector3d sAxis);
                    if (sinTheta <= 1e-12)
                        continue;
                    double sLen = sAxis.Length;
                    if (sLen <= 0.0)
                        continue;
                    if (IsSeparatedOnUnitAxis(a.HullVertices, b.HullVertices, sAxis / sLen, contactTol, ref extremes))
                        return false;
                }
            }
            return true;
        }

        const int DeepPointIterations = 1024;
        const double NeedleSine = 1e-6;

        /// <summary>
        /// True when an octahedron of half-width <c>4 * contactTol</c> (it holds a ball of radius
        /// <c>2.3 * contactTol</c>) lies inside both hulls, checked with exact orientation tests. Then the projections
        /// of the hulls on every unit axis overlap by more than <paramref name="contactTol"/>, so no axis separates
        /// them. <c>false</c> says nothing: the search for the point is heuristic.
        /// </summary>
        internal static bool HaveDeepCommonPoint(
            ConvexHull3 a, ConvexHull3 b, AxisAlignedBox3d ba, AxisAlignedBox3d bb, double contactTol)
        {
            int nA = a.HullFacets.Length, n = nA + b.HullFacets.Length;
            var tri = new Vector3d[3 * n];
            var normals = new Vector3d[n];
            var offsets = new double[n];
            var bounds = new bool[n];
            FacetTriangles(a, tri, normals, offsets, bounds, 0);
            FacetTriangles(b, tri, normals, offsets, bounds, nA);

            // Search in doubles: over-relaxed projection onto the most violated facet plane.
            // (halved before the sum: near the top of the double range the sum would overflow)
            var p = new Vector3d(
                0.5 * Math.Max(ba.Min.x, bb.Min.x) + 0.5 * Math.Min(ba.Max.x, bb.Max.x),
                0.5 * Math.Max(ba.Min.y, bb.Min.y) + 0.5 * Math.Min(ba.Max.y, bb.Max.y),
                0.5 * Math.Max(ba.Min.z, bb.Min.z) + 0.5 * Math.Min(ba.Max.z, bb.Max.z));
            double half = 4.0 * contactTol;
            bool found = false;
            for (int iter = 0; iter < DeepPointIterations && !found; ++iter) {
                double worst = double.NegativeInfinity;
                int wi = 0;
                for (int i = 0; i < n; ++i) {
                    double v = normals[i].Dot(p) - offsets[i];
                    if (v > worst) { worst = v; wi = i; }
                }
                if (worst <= -2.0 * half)
                    found = true;
                else
                    p -= (1.5 * (worst + 3.0 * half)) * normals[wi];
            }
            // (an overflowed plane distance leaves p not finite, which the exact predicate rejects)
            if (!found || !IsFinite(p))
                return false;

            // Certificate: the six octahedron corners are inside every facet of both hulls.
            for (int c = 0; c < 6; ++c) {
                Vector3d q = p;
                q[c / 2] += (c & 1) == 0 ? half : -half;
                if (q[c / 2] == p[c / 2])
                    return false;
                for (int i = 0; i < n; ++i) {
                    if (bounds[i] && ExactPredicates.Orient3d(tri[3 * i], tri[3 * i + 1], tri[3 * i + 2], q) >= 0)
                        return false;
                }
            }
            return true;
        }

        // For each facet polygon its best conditioned fan triangle and the unit plane of it.
        static void FacetTriangles(ConvexHull3 hull, Vector3d[] tri, Vector3d[] normals, double[] offsets, bool[] bounds, int first)
        {
            Vector3d[] v = hull.HullVertices;
            for (int fi = 0; fi < hull.HullFacets.Length; ++fi) {
                int[] f = hull.HullFacets[fi];
                Vector3d p0 = v[f[0]];
                double best = 0.0;
                int bestK = 0;
                Vector3d bestCross = Vector3d.Zero;
                for (int k = 1; k + 1 < f.Length; ++k) {
                    double sinTheta = ScaleNormalizedCross(v[f[k]] - p0, v[f[k + 1]] - p0, out Vector3d cross);
                    if (sinTheta > best) { best = sinTheta; bestK = k; bestCross = cross; }
                    if (best > 0.1)
                        break;
                }
                int i = first + fi;
                if (bestK == 0) {
                    // No area in doubles. On one line exactly, the facet bounds nothing; else any triangle with an area is its plane.
                    for (int k = 1; k + 1 < f.Length && bestK == 0; ++k)
                        if (!AreCollinear(p0, v[f[k]], v[f[k + 1]]))
                            bestK = k;
                    if (bestK == 0) {
                        normals[i] = Vector3d.Zero;
                        offsets[i] = double.PositiveInfinity;
                        bounds[i] = false;
                        continue;
                    }
                }
                bounds[i] = true;
                tri[3 * i] = p0;
                tri[3 * i + 1] = v[f[bestK]];
                tri[3 * i + 2] = v[f[bestK + 1]];
                // (the normal of a needle is noise and would push the search point out: leave it to the exact certificate)
                bool needle = best < NeedleSine;
                normals[i] = needle ? Vector3d.Zero : bestCross / bestCross.Length;
                offsets[i] = needle ? double.PositiveInfinity : normals[i].Dot(p0);
            }
        }

        // Exact: collinear in space means collinear in all three coordinate planes.
        static bool AreCollinear(Vector3d a, Vector3d b, Vector3d c)
            => ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) == 0
            && ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z)) == 0
            && ExactPredicates.Orient2d(new Vector2d(a.z, a.x), new Vector2d(b.z, b.x), new Vector2d(c.z, c.x)) == 0;

        static double ScaleNormalizedCross(Vector3d a, Vector3d b, out Vector3d cross)
        {
            double ma = Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z)));
            double mb = Math.Max(Math.Abs(b.x), Math.Max(Math.Abs(b.y), Math.Abs(b.z)));
            if (ma == 0.0 || mb == 0.0 || !IsFinite(ma) || !IsFinite(mb)) {
                cross = Vector3d.Zero;
                return 0.0;
            }
            Vector3d sa = a / ma;
            Vector3d sb = b / mb;
            cross = sa.Cross(sb);
            double len = cross.Length;
            double prodLen = sa.Length * sb.Length;
            return prodLen > 0.0 ? len / prodLen : 0.0;
        }

        static bool HasSeparatingFacetTol(ConvexHull3 src, ConvexHull3 other, double contactTol)
        {
            Vector3d[] sv = src.HullVertices;
            Vector3d[] ov = other.HullVertices;
            for (int fi = 0; fi < src.HullFacets.Length; ++fi) {
                int[] f = src.HullFacets[fi];
                Vector3d p0 = sv[f[0]], p1 = sv[f[1]], p2 = sv[f[2]];
                double sinTheta = ScaleNormalizedCross(p1 - p0, p2 - p0, out Vector3d sNormal);
                if (sinTheta <= 1e-15)
                    continue;
                double len = sNormal.Length;
                if (len <= 0.0)
                    continue;
                Vector3d un = sNormal / len;
                double d = un.Dot(p0);
                bool allFront = true;
                for (int vi = 0; vi < ov.Length; ++vi) {
                    if (un.Dot(ov[vi]) - d < -contactTol) {
                        allFront = false;
                        break;
                    }
                }
                if (allFront)
                    return true;
            }
            return false;
        }

        // extremes: (min of A, max of A, min of B, max of B), vertex indices from the previous axis. If these already overlap by more than
        // the tolerance, the full projections do too, since they only reach farther: the answer is the one of the full scan.
        internal static bool IsSeparatedOnUnitAxis(Vector3d[] va, Vector3d[] vb, Vector3d u, double contactTol, ref Index4i extremes)
        {
            if (va[extremes.b].Dot(u) > vb[extremes.c].Dot(u) + contactTol && vb[extremes.d].Dot(u) > va[extremes.a].Dot(u) + contactTol)
                return false;
            ProjectedRange(va, u, out double minA, out double maxA, out extremes.a, out extremes.b);
            ProjectedRange(vb, u, out double minB, out double maxB, out extremes.c, out extremes.d);
            return maxA <= minB + contactTol || maxB <= minA + contactTol;
        }

        static void ProjectedRange(Vector3d[] points, Vector3d u, out double min, out double max, out int minI, out int maxI)
        {
            min = double.PositiveInfinity;
            max = double.NegativeInfinity;
            minI = maxI = 0;
            for (int i = 0; i < points.Length; ++i) {
                double d = points[i].Dot(u);
                if (d < min) { min = d; minI = i; }
                if (d > max) { max = d; maxI = i; }
            }
        }

        static bool HasSeparatingFacet(ConvexHull3 src, ConvexHull3 other)
        {
            Vector3d[] sv = src.HullVertices;
            Vector3d[] ov = other.HullVertices;
            for (int fi = 0; fi < src.HullFacets.Length; ++fi) {
                int[] f = src.HullFacets[fi];
                Vector3d p0 = sv[f[0]], p1 = sv[f[1]], p2 = sv[f[2]];
                // All of src has Orient3d(p0, p1, p2, v) <= 0.
                // If all of other has Orient3d(p0, p1, p2, v) >= 0, this facet separates interiors!
                bool allFrontOrOn = true;
                for (int vi = 0; vi < ov.Length; ++vi) {
                    if (ExactPredicates.Orient3d(p0, p1, p2, ov[vi]) < 0) {
                        allFrontOrOn = false;
                        break;
                    }
                }
                if (allFrontOrOn)
                    return true;
            }
            return false;
        }

        // Exact test for whether axis = da × db separates the interiors of va and vb:
        // separated iff max(va·n) <= min(vb·n) or max(vb·n) <= min(va·n).
        static bool IsSeparatingAxisExact(Vector3d[] va, Vector3d[] vb, Vector3d da, Vector3d db)
        {
            Vector3d n = da.Cross(db);
            // Fast double filter first with rigorous cross-product cancellation and overflow bounds
            double maxCrossMag = Math.Max(
                Math.Abs(da.y * db.z) + Math.Abs(da.z * db.y),
                Math.Max(
                    Math.Abs(da.z * db.x) + Math.Abs(da.x * db.z),
                    Math.Abs(da.x * db.y) + Math.Abs(da.y * db.x)));
            double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
            double maxN = Math.Max(ax, Math.Max(ay, az));
            if (maxCrossMag > 0.0 && maxCrossMag < 1e140 && maxN > 1e-100 && maxN < 1e140
                && !double.IsNaN(maxCrossMag) && !double.IsNaN(maxN)) {
                double dirErr = 8.0 * ExactPredicates.Epsilon * (maxCrossMag / maxN);
                if (dirErr < 1e-3) {
                    double inv = 1.0 / maxN;
                    Vector3d nu = new Vector3d(n.x * inv, n.y * inv, n.z * inv);
                    double maxL1A = 0.0, maxL1B = 0.0;
                    double minA = double.PositiveInfinity, maxA = double.NegativeInfinity;
                    double minB = double.PositiveInfinity, maxB = double.NegativeInfinity;
                    bool filterOk = true;
                    for (int i = 0; i < va.Length; ++i) {
                        double l1 = Math.Abs(va[i].x) + Math.Abs(va[i].y) + Math.Abs(va[i].z);
                        if (double.IsNaN(l1) || l1 >= 1e140) { filterOk = false; break; }
                        if (l1 > maxL1A) maxL1A = l1;
                        double d = va[i].Dot(nu);
                        if (d < minA) minA = d;
                        if (d > maxA) maxA = d;
                    }
                    if (filterOk) {
                        for (int i = 0; i < vb.Length; ++i) {
                            double l1 = Math.Abs(vb[i].x) + Math.Abs(vb[i].y) + Math.Abs(vb[i].z);
                            if (double.IsNaN(l1) || l1 >= 1e140) { filterOk = false; break; }
                            if (l1 > maxL1B) maxL1B = l1;
                            double d = vb[i].Dot(nu);
                            if (d < minB) minB = d;
                            if (d > maxB) maxB = d;
                        }
                    }
                    if (filterOk && maxL1A + maxL1B > 1e-200) {
                        double slack = (32.0 * ExactPredicates.Epsilon + 4.0 * dirErr) * (maxL1A + maxL1B);
                        if (maxA + slack < minB || maxB + slack < minA)
                            return true;
                        if (maxA - slack > minB && maxB - slack > minA)
                            return false;
                    }
                }
            }

            // Exact BigInteger fallback via Det3(da, db, v - ref)
            ExactPoint3.Decompose(da.x, out BigInteger daxm, out int daxe);
            ExactPoint3.Decompose(da.y, out BigInteger daym, out int daye);
            ExactPoint3.Decompose(da.z, out BigInteger dazm, out int daze);
            ExactPoint3.Decompose(db.x, out BigInteger dbxm, out int dbxe);
            ExactPoint3.Decompose(db.y, out BigInteger dbym, out int dbye);
            ExactPoint3.Decompose(db.z, out BigInteger dbzm, out int dbze);

            int eA = MinExp(daxm, daxe, daym, daye, dazm, daze);
            int eB = MinExp(dbxm, dbxe, dbym, dbye, dbzm, dbze);
            BigInteger dax = Shift(daxm, daxe, eA), day = Shift(daym, daye, eA), daz = Shift(dazm, daze, eA);
            BigInteger dbx = Shift(dbxm, dbxe, eB), dby = Shift(dbym, dbye, eB), dbz = Shift(dbzm, dbze, eB);

            BigInteger nx = day * dbz - daz * dby;
            BigInteger ny = daz * dbx - dax * dbz;
            BigInteger nz = dax * dby - day * dbx;
            if (nx.IsZero && ny.IsZero && nz.IsZero)
                return false;

            int eV = int.MaxValue;
            for (int i = 0; i < va.Length; ++i) eV = Math.Min(eV, MinExpVec(va[i]));
            for (int i = 0; i < vb.Length; ++i) eV = Math.Min(eV, MinExpVec(vb[i]));
            if (eV == int.MaxValue) return false;

            BigInteger eminA = DotExact(va[0], nx, ny, nz, eV), emaxA = eminA;
            for (int i = 1; i < va.Length; ++i) {
                BigInteger d = DotExact(va[i], nx, ny, nz, eV);
                if (d < eminA) eminA = d;
                if (d > emaxA) emaxA = d;
            }
            BigInteger eminB = DotExact(vb[0], nx, ny, nz, eV), emaxB = eminB;
            for (int i = 1; i < vb.Length; ++i) {
                BigInteger d = DotExact(vb[i], nx, ny, nz, eV);
                if (d < eminB) eminB = d;
                if (d > emaxB) emaxB = d;
            }
            return emaxA <= eminB || emaxB <= eminA;
        }

        static int MinExp(BigInteger xm, int xe, BigInteger ym, int ye, BigInteger zm, int ze)
        {
            int e = int.MaxValue;
            if (!xm.IsZero && xe < e) e = xe;
            if (!ym.IsZero && ye < e) e = ye;
            if (!zm.IsZero && ze < e) e = ze;
            return e == int.MaxValue ? 0 : e;
        }

        static int MinExpVec(Vector3d v)
        {
            ExactPoint3.Decompose(v.x, out BigInteger xm, out int xe);
            ExactPoint3.Decompose(v.y, out BigInteger ym, out int ye);
            ExactPoint3.Decompose(v.z, out BigInteger zm, out int ze);
            return MinExp(xm, xe, ym, ye, zm, ze);
        }

        static BigInteger Shift(BigInteger m, int e, int eBase) => m.IsZero ? BigInteger.Zero : (m << (e - eBase));

        static BigInteger DotExact(Vector3d v, BigInteger nx, BigInteger ny, BigInteger nz, int eBase)
        {
            ExactPoint3.Decompose(v.x, out BigInteger xm, out int xe);
            ExactPoint3.Decompose(v.y, out BigInteger ym, out int ye);
            ExactPoint3.Decompose(v.z, out BigInteger zm, out int ze);
            return Shift(xm, xe, eBase) * nx + Shift(ym, ye, eBase) * ny + Shift(zm, ze, eBase) * nz;
        }

        static List<Index2i> ExtractUniqueEdges(ConvexHull3 h)
        {
            var set = new HashSet<long>(EdgeKeyComparer.Instance);
            var list = new List<Index2i>();
            for (int fi = 0; fi < h.HullFacets.Length; ++fi) {
                int[] f = h.HullFacets[fi];
                for (int k = 0; k < f.Length; ++k) {
                    int u = f[k], v = f[(k + 1) % f.Length];
                    int a = u < v ? u : v, b = u < v ? v : u;
                    long key = MakeDirectedEdgeKey(a, b);
                    if (set.Add(key))
                        list.Add(new Index2i(a, b));
                }
            }
            return list;
        }

        internal sealed class WorkingPiece
        {
            public DMesh3 Part;
            public ConvexHull3 HullObj;
            public DMesh3 HullMesh;
            public double PartVolume;
            public double HullVolume;
            public double Concavity;
            public double HbLow;
            public double HbHigh;
            public double Rv;
            public bool Certified;
            public int Depth;
            public int Body;    // index of the input solid it was cut from
            public AxisAlignedBox3d Bounds;
            public int Version;
            public bool Alive = true;
            public WorkingPiece Clone() => (WorkingPiece)MemberwiseClone();
        }

        sealed class MergePairCache
        {
            public int VerI;
            public int VerJ;
            public bool Valid;
            public double Conc;
            public double HbLow;
            public double HbHigh;
            public double Rv;
            public bool Cert;
            public ConvexHull3 HullObj;
            public DMesh3 MergedPart;
            public double MergedVol;
        }

        // Provable lower bound on H_b(P_i ∪ P_j, CH(P_i ∪ P_j)):
        // any vertex of P_i outside P_j's expanded bounds (or vice versa) cannot lie on a shared internal cap,
        // so its minimum distance to the outward facet planes of CH is a valid lower bound on H_b.
        static bool ExceedsHullPlaneLowerBound(
            DMesh3 part, AxisAlignedBox3d otherExpandedBounds, Vector3d[] fNormals, double[] fOffsets, double limit)
        {
            int nF = fNormals.Length;
            int lastF = 0;
            var usedVerts = UsedVertexIdsSorted(part);
            for (int vi = 0; vi < usedVerts.Count; ++vi) {
                Vector3d v = part.GetVertex(usedVerts[vi]);
                if (otherExpandedBounds.Contains(v))
                    continue;
                double minDist = fOffsets[lastF] - fNormals[lastF].Dot(v);
                if (minDist < 0.0) minDist = 0.0;
                if (minDist <= limit) continue;
                for (int f = 0; f < nF; ++f) {
                    if (f == lastF) continue;
                    double d = fOffsets[f] - fNormals[f].Dot(v);
                    if (d < 0.0) d = 0.0;
                    if (d < minDist) {
                        minDist = d;
                        lastF = f;
                        if (minDist <= limit) break;
                    }
                }
                if (minDist > limit)
                    return true;
            }
            return false;
        }

        // CoACD §6.5 greedy pairwise merge preserving concavity <= tauWork, watertight parts,
        // and (when PreventHullOverlap) zero pairwise interior hull overlaps.
        internal int MergePass(List<WorkingPiece> leaves, double tauWork, double rootDiameterWork, out bool cancelled)
            => MergePass(leaves, tauWork, rootDiameterWork, out cancelled, out _, out _);

        internal int MergePass(
            List<WorkingPiece> leaves, double tauWork, double rootDiameterWork,
            out bool cancelled, out int unionAttempts, out bool unionCapHit)
        {
            cancelled = false;
            unionAttempts = 0;
            unionCapHit = false;
            int merges = 0;
            if (leaves.Count <= 1)
                return 0;

            int maxMergeUnions = Math.Max(256, 8 * leaves.Count);
            var pairCache = new Dictionary<long, MergePairCache>(EdgeKeyComparer.Instance);
            double contactTol = 1e-9 * rootDiameterWork;
            double lbTol = tauWork + 1e-9 * rootDiameterWork;

            bool improved = true;
            while (improved && !unionCapHit) {
                if (IsCancelled()) {
                    cancelled = true;
                    return merges;
                }
                improved = false;
                double bestCost = double.PositiveInfinity;
                int bestI = -1, bestJ = -1;
                ConvexHull3 bestHull = null;
                DMesh3 bestMergedPart = null;
                double bestMergedVol = 0.0;
                double bestHbLow = 0, bestHbHigh = 0, bestRv = 0, bestConc = 0;
                bool bestCert = false;

                double pad = 0.02 * Math.Max(tauWork, 1e-4 * rootDiameterWork);
                for (int i = 0; i < leaves.Count && !unionCapHit; ++i) {
                    if (!leaves[i].Alive) continue;
                    AxisAlignedBox3d bi = leaves[i].Bounds;
                    bi.Expand(pad);
                    AxisAlignedBox3d near = leaves[i].Bounds;
                    // Parts of one solid also merge across a gap, eg the tips of letters cut off by one plane. Across more than 2 tau the
                    // middle of the hull is farther than tau from both.
                    near.Expand(Math.Max(pad, 2.0 * tauWork));
                    for (int j = i + 1; j < leaves.Count && !unionCapHit; ++j) {
                        if (!leaves[j].Alive) continue;
                        if (IsCancelled()) {
                            cancelled = true;
                            return merges;
                        }
                        if (!(leaves[i].Body == leaves[j].Body ? near : bi).Intersects(leaves[j].Bounds))
                            continue;

                        long key = MakeDirectedEdgeKey(i, j);
                        if (pairCache.TryGetValue(key, out MergePairCache cached) &&
                            cached.VerI == leaves[i].Version && cached.VerJ == leaves[j].Version) {
                            if (!cached.Valid)
                                continue;
                            if (PreventHullOverlap) {
                                bool overlapsThird = false;
                                for (int k = 0; k < leaves.Count; ++k) {
                                    if (!leaves[k].Alive || k == i || k == j) continue;
                                    if (HullsOverlapInterior(cached.HullObj, leaves[k].HullObj, contactTol)) {
                                        overlapsThird = true;
                                        break;
                                    }
                                }
                                if (overlapsThird)
                                    continue;
                            }
                            if (cached.Conc < bestCost) {
                                bestCost = cached.Conc;
                                bestI = i;
                                bestJ = j;
                                bestHull = cached.HullObj;
                                bestMergedPart = cached.MergedPart;
                                bestMergedVol = cached.MergedVol;
                                bestHbLow = cached.HbLow;
                                bestHbHigh = cached.HbHigh;
                                bestRv = cached.Rv;
                                bestConc = cached.Conc;
                                bestCert = cached.Cert;
                            }
                            continue;
                        }

                        var entry = new MergePairCache { VerI = leaves[i].Version, VerJ = leaves[j].Version, Valid = false };
                        pairCache[key] = entry;

                        // Fast combined hull without mesh first for volume & lower-bound rejection.
                        var combVerts = new List<Vector3d>(leaves[i].HullObj.HullVertices.Length + leaves[j].HullObj.HullVertices.Length);
                        combVerts.AddRange(leaves[i].HullObj.HullVertices);
                        combVerts.AddRange(leaves[j].HullObj.HullVertices);
                        var chFast = new ConvexHull3(combVerts) { BuildMesh = false, MergeCoplanarFaces = true };
                        if (!chFast.Compute())
                            continue;

                        double combVol = leaves[i].PartVolume + leaves[j].PartVolume;
                        double dVol = Math.Max(0.0, chFast.Volume - combVol);
                        double rv = DeterministicCbrt(3.0 * dVol / (4.0 * Math.PI));
                        if (VolumeWeight * rv > tauWork)
                            continue;

                        // Provable lower bound on H_b before calling ExactMeshBoolean.Union.
                        if (chFast.HullFacets.Length >= 4) {
                            int nF = chFast.HullFacets.Length;
                            var fNormalsList = new List<Vector3d>(nF);
                            var fOffsetsList = new List<double>(nF);
                            bool allFacetsValid = true;
                            for (int fi = 0; fi < nF; ++fi) {
                                int[] f = chFast.HullFacets[fi];
                                Vector3d a = chFast.HullVertices[f[0]];
                                Vector3d bestN = Vector3d.Zero;
                                double bestCond = 0.0;
                                for (int k = 1; k + 1 < f.Length; ++k) {
                                    Vector3d e1 = chFast.HullVertices[f[k]] - a;
                                    Vector3d e2 = chFast.HullVertices[f[k + 1]] - a;
                                    Vector3d cr = e1.Cross(e2);
                                    double crLen = cr.Length;
                                    double scaleBound = e1.Length * e2.Length;
                                    if (IsFinite(crLen) && scaleBound > 0.0) {
                                        double cond = crLen / scaleBound;
                                        if (cond > bestCond) {
                                            bestCond = cond;
                                            bestN = cr / crLen;
                                        }
                                    }
                                }
                                if (bestCond > 1e-6 && IsFinite(bestN)) {
                                    fNormalsList.Add(bestN);
                                    fOffsetsList.Add(bestN.Dot(a));
                                } else {
                                    allFacetsValid = false;
                                    break;
                                }
                            }
                            if (allFacetsValid && fNormalsList.Count >= 4) {
                                Vector3d[] fNormals = fNormalsList.ToArray();
                                double[] fOffsets = fOffsetsList.ToArray();
                                AxisAlignedBox3d bj = leaves[j].Bounds;
                                bj.Expand(pad);
                                if (ExceedsHullPlaneLowerBound(leaves[i].Part, bj, fNormals, fOffsets, lbTol) ||
                                    ExceedsHullPlaneLowerBound(leaves[j].Part, bi, fNormals, fOffsets, lbTol))
                                    continue;
                            }
                        }

                        // Enforce no overlap against any third live hull before running expensive union/Hausdorff.
                        if (PreventHullOverlap) {
                            bool overlapsThird = false;
                            for (int k = 0; k < leaves.Count; ++k) {
                                if (!leaves[k].Alive || k == i || k == j) continue;
                                if (HullsOverlapInterior(chFast, leaves[k].HullObj, contactTol)) {
                                    overlapsThird = true;
                                    break;
                                }
                            }
                            if (overlapsThird) {
                                // Monotonicity invariant: during MergePass, third hulls H_k only ever grow
                                // (CH(H_k ∪ H_m) ⊇ H_k). If CH(H_i ∪ H_j) overlaps H_k's interior at (VerI, VerJ),
                                // it stays overlapping unless k merges into i or j (which bumps VerI/VerJ and invalidates this entry).
                                continue;
                            }
                        }

                        if (unionAttempts >= maxMergeUnions) {
                            unionCapHit = true;
                            break;
                        }
                        unionAttempts++;
                        var ch = new ConvexHull3(chFast.HullVertices) { BuildMesh = true, MergeCoplanarFaces = true };
                        if (!ch.Compute() || ch.Result == null)
                            continue;

                        // Remove shared internal cut caps via ExactMeshBoolean.Union before concavity evaluation.
                        var u = new ExactMeshBoolean(leaves[i].Part, leaves[j].Part, ExactMeshBoolean.Operations.Union) {
                            SafeRounding = true,
                            StrictRounding = true,
                            RoundingConflictSearch = false     // (a refused pair is skipped: the hulls stay as before)
                        };
                        if (!u.Compute() || !u.RoundingClean || u.Result == null ||
                            !string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(u.Result, checkSelfIntersections: true))) {
                            // Grazing seam union refused: skip this pair and keep scanning other pairs.
                            continue;
                        }
                        DMesh3 mergedCand = u.Result;
                        double mergedVol = SignedVolume(mergedCand);
                        double hbLow = 0.0, hbHigh = 0.0, conc = 0.0;
                        bool cert = false;

                        if (CertifyConcavity) {
                            bool ok = VerifyConcavityCertified(
                                mergedCand, ch.Result, ch.Volume, mergedVol,
                                VolumeWeight, tauWork, rootDiameterWork,
                                out hbLow, out hbHigh, out rv, out conc, out bool within, IsCancelled);
                            if (!ok || !within)
                                continue;
                            cert = true;
                        } else {
                            ProbePiece tp = ProbePiece.FromDMesh(mergedCand);
                            ProbeConcavityResult pr = ComputeProbeConcavity(
                                tp, VolumeWeight, Math.Min(SamplePointCount, 1024),
                                computeHb: true, computeDir2: true, hullOverride: ch, maxCutoff: tauWork);
                            if (pr.Concavity > tauWork)
                                continue;
                            hbLow = pr.BoundaryHausdorff;
                            hbHigh = pr.BoundaryHausdorff;
                            rv = pr.VolumeConcavityRv;
                            conc = pr.Concavity;
                        }

                        entry.Valid = true;
                        entry.Conc = conc;
                        entry.HbLow = hbLow;
                        entry.HbHigh = hbHigh;
                        entry.Rv = rv;
                        entry.Cert = cert;
                        entry.HullObj = ch;
                        entry.MergedPart = mergedCand;
                        entry.MergedVol = mergedVol;

                        if (conc < bestCost) {
                            bestCost = conc;
                            bestI = i;
                            bestJ = j;
                            bestHull = ch;
                            bestMergedPart = mergedCand;
                            bestMergedVol = mergedVol;
                            bestHbLow = hbLow;
                            bestHbHigh = hbHigh;
                            bestRv = rv;
                            bestConc = conc;
                            bestCert = cert;
                        }
                    }
                }

                if (bestI >= 0) {
                    WorkingPiece dst = leaves[bestI];
                    dst.Part = bestMergedPart;
                    dst.HullObj = bestHull;
                    dst.HullMesh = bestHull.Result;
                    dst.PartVolume = bestMergedVol;
                    dst.HullVolume = bestHull.Volume;
                    dst.HbLow = bestHbLow;
                    dst.HbHigh = bestHbHigh;
                    dst.Rv = bestRv;
                    dst.Concavity = bestConc;
                    dst.Certified = bestCert;
                    dst.Depth = Math.Max(dst.Depth, leaves[bestJ].Depth);
                    dst.Bounds = PointsBounds(bestHull.HullVertices);
                    dst.Version++;
                    leaves[bestJ].Alive = false;
                    merges++;
                    improved = true;
                }
            }

            return merges;
        }

        /// <summary>
        /// Outward-conservative bounding-polyhedron half-space simplification (decision 5A):
        /// greedily removes the facet plane that causes the smallest added volume in the remaining
        /// half-space intersection, guaranteeing strict convexity and <c>part ⊆ simplifiedHull</c>.
        /// </summary>
        internal static ConvexHull3 SimplifyHullOutward(DMesh3 part, ConvexHull3 hull, int maxVertices)
        {
            if (maxVertices < 4 || hull == null || hull.Status != ConvexHull3.HullStatus.Success)
                return hull;
            if (hull.HullVertices.Length <= maxVertices)
                return hull;

            var partVids = UsedVertexIdsSorted(part);
            var partVerts = new List<Vector3d>(partVids.Count);
            AxisAlignedBox3d partBox = AxisAlignedBox3d.Empty;
            for (int i = 0; i < partVids.Count; ++i) {
                Vector3d p = part.GetVertex(partVids[i]);
                partVerts.Add(p);
                partBox.Contain(p);
            }

            AxisAlignedBox3d bb = PointsBounds(hull.HullVertices);
            double diag = bb.DiagonalLength;
            if (diag <= 0.0 || !IsFinite(diag))
                return hull;
            double padEps = 1e-6 * diag;
            bb.Expand(0.5 * diag);

            int nF = hull.HullFacets.Length;
            var rawPlanes = new List<(Vector3d N, double D)>(nF);
            for (int i = 0; i < nF; ++i) {
                int[] f = hull.HullFacets[i];
                Vector3d a = hull.HullVertices[f[0]];
                Vector3d b = hull.HullVertices[f[1]];
                Vector3d c = hull.HullVertices[f[2]];
                Vector3d n = NormalizeSafe((b - a).Cross(c - a), Vector3d.Zero);
                if (n == Vector3d.Zero) continue;
                double d = n.Dot(a);
                double maxDot = double.NegativeInfinity;
                for (int vi = 0; vi < partVerts.Count; ++vi) {
                    double dv = n.Dot(partVerts[vi]);
                    if (dv > maxDot) maxDot = dv;
                }
                rawPlanes.Add((n, Math.Max(d, maxDot) + padEps));
            }

            // Deduplicate near-parallel planes keeping the first plane's already outward-padded offset
            // so containment against that normal is strictly preserved.
            var planes = new List<(Vector3d N, double D)>(rawPlanes.Count);
            for (int i = 0; i < rawPlanes.Count; ++i) {
                var rp = rawPlanes[i];
                int dupIdx = -1;
                for (int j = 0; j < planes.Count; ++j) {
                    if (planes[j].N.Dot(rp.N) > 0.9999) {
                        dupIdx = j;
                        break;
                    }
                }
                if (dupIdx < 0)
                    planes.Add(rp);
            }

            ConvexHull3 current = hull;

            // Pre-select K well-spread planes via deterministic farthest-normal greedy selection when hull has many faces.
            if (planes.Count > Math.Max(2 * maxVertices, 24)) {
                int kTarget = Math.Min(planes.Count, Math.Max(maxVertices + 6, 16));
                var selected = new List<(Vector3d N, double D)>(kTarget);
                var used = new bool[planes.Count];
                int seedIdx = 0;
                double bestAx = -1.0;
                for (int i = 0; i < planes.Count; ++i) {
                    double ax = Math.Abs(planes[i].N.x);
                    if (ax > bestAx) { bestAx = ax; seedIdx = i; }
                }
                selected.Add(planes[seedIdx]);
                used[seedIdx] = true;

                while (selected.Count < kTarget) {
                    int bestIdx = -1;
                    double bestSpread = -1.0;
                    for (int i = 0; i < planes.Count; ++i) {
                        if (used[i]) continue;
                        double minDist = double.PositiveInfinity;
                        for (int s = 0; s < selected.Count; ++s) {
                            double dist = 1.0 - planes[i].N.Dot(selected[s].N);
                            if (dist < minDist) minDist = dist;
                        }
                        if (minDist > bestSpread) {
                            bestSpread = minDist;
                            bestIdx = i;
                        }
                    }
                    if (bestIdx < 0) break;
                    selected.Add(planes[bestIdx]);
                    used[bestIdx] = true;
                }

                if (TryIntersectHalfSpaces(selected, -1, bb, out List<Vector3d> selPts)) {
                    var chSel = new ConvexHull3(selPts) { BuildMesh = true, MergeCoplanarFaces = true };
                    if (chSel.Compute() && HullContainsMeshVertices(chSel, part)) {
                        planes = selected;
                        current = chSel;
                    }
                }
            }

            // Greedily drop the plane with minimal added volume until HullVertices.Length <= maxVertices.
            while (current.HullVertices.Length > maxVertices && planes.Count > 4) {
                int bestDrop = -1;
                double bestVol = double.PositiveInfinity;
                ConvexHull3 bestHull = null;

                int stride = planes.Count > 64 ? planes.Count / 48 : 1;
                for (int i = 0; i < planes.Count; i += stride) {
                    if (TryIntersectHalfSpaces(planes, i, bb, out List<Vector3d> pts)) {
                        var ch = new ConvexHull3(pts) { BuildMesh = true, MergeCoplanarFaces = true };
                        if (ch.Compute() && ch.Volume < bestVol && HullContainsMeshVertices(ch, part)) {
                            bestVol = ch.Volume;
                            bestDrop = i;
                            bestHull = ch;
                        }
                    }
                }
                if (bestDrop < 0)
                    break;
                planes.RemoveAt(bestDrop);
                current = bestHull;
            }

            // Guaranteed outward-conservative 8-vertex fallback when maxVertices >= 8.
            if (current.HullVertices.Length > maxVertices && maxVertices >= 8) {
                AxisAlignedBox3d padded = partBox;
                padded.Expand(padEps);
                var corners = new Vector3d[] {
                    new Vector3d(padded.Min.x, padded.Min.y, padded.Min.z),
                    new Vector3d(padded.Max.x, padded.Min.y, padded.Min.z),
                    new Vector3d(padded.Max.x, padded.Max.y, padded.Min.z),
                    new Vector3d(padded.Min.x, padded.Max.y, padded.Min.z),
                    new Vector3d(padded.Min.x, padded.Min.y, padded.Max.z),
                    new Vector3d(padded.Max.x, padded.Min.y, padded.Max.z),
                    new Vector3d(padded.Max.x, padded.Max.y, padded.Max.z),
                    new Vector3d(padded.Min.x, padded.Max.y, padded.Max.z)
                };
                var boxHull = new ConvexHull3(corners) { BuildMesh = true, MergeCoplanarFaces = true };
                if (boxHull.Compute() && HullContainsMeshVertices(boxHull, part))
                    return boxHull;
            }
            return current;
        }

        static double ScaledDistSq(Vector3d a, Vector3d b, double diag)
        {
            double dx = (a.x - b.x) / diag;
            double dy = (a.y - b.y) / diag;
            double dz = (a.z - b.z) / diag;
            return dx * dx + dy * dy + dz * dz;
        }

        // Compute the vertices of the bounded intersection of planes (skipping skipIdx) inside bounding box bb.
        static bool TryIntersectHalfSpaces(
            List<(Vector3d N, double D)> planes, int skipIdx, AxisAlignedBox3d bb, out List<Vector3d> vertices)
        {
            vertices = new List<Vector3d>();
            double diag = bb.DiagonalLength;
            if (diag <= 0.0 || !IsFinite(diag))
                return false;

            int m = planes.Count;
            var polyFaces = BoxToPolygons(bb);
            for (int i = 0; i < m; ++i) {
                if (i == skipIdx) continue;
                var pl = planes[i];
                polyFaces = ClipConvexPolyhedron(polyFaces, pl.N, pl.D, diag);
                if (polyFaces.Count < 4)
                    return false;
            }

            // Collect unique vertices from clipped faces
            var seen = new List<Vector3d>();
            for (int fi = 0; fi < polyFaces.Count; ++fi) {
                List<Vector3d> f = polyFaces[fi];
                for (int vi = 0; vi < f.Count; ++vi) {
                    Vector3d p = f[vi];
                    bool dup = false;
                    for (int k = 0; k < seen.Count; ++k) {
                        if (ScaledDistSq(seen[k], p, diag) <= 1e-20) { dup = true; break; }
                    }
                    if (!dup) seen.Add(p);
                }
            }
            if (seen.Count < 4)
                return false;
            vertices = seen;
            return true;
        }

        static List<List<Vector3d>> BoxToPolygons(AxisAlignedBox3d b)
        {
            Vector3d v000 = new Vector3d(b.Min.x, b.Min.y, b.Min.z);
            Vector3d v100 = new Vector3d(b.Max.x, b.Min.y, b.Min.z);
            Vector3d v110 = new Vector3d(b.Max.x, b.Max.y, b.Min.z);
            Vector3d v010 = new Vector3d(b.Min.x, b.Max.y, b.Min.z);
            Vector3d v001 = new Vector3d(b.Min.x, b.Min.y, b.Max.z);
            Vector3d v101 = new Vector3d(b.Max.x, b.Min.y, b.Max.z);
            Vector3d v111 = new Vector3d(b.Max.x, b.Max.y, b.Max.z);
            Vector3d v011 = new Vector3d(b.Min.x, b.Max.y, b.Max.z);
            return new List<List<Vector3d>> {
                new List<Vector3d> { v000, v010, v110, v100 }, // -Z
                new List<Vector3d> { v001, v101, v111, v011 }, // +Z
                new List<Vector3d> { v000, v100, v101, v001 }, // -Y
                new List<Vector3d> { v110, v010, v011, v111 }, // +Y
                new List<Vector3d> { v000, v001, v011, v010 }, // -X
                new List<Vector3d> { v100, v110, v111, v101 }  // +X
            };
        }

        // Sutherland-Hodgman clip of a convex polyhedron against n·x <= d, keeping cap polygon.
        static List<List<Vector3d>> ClipConvexPolyhedron(List<List<Vector3d>> faces, Vector3d n, double d, double diag)
        {
            double eps = 1e-12 * diag;
            var kept = new List<List<Vector3d>>(faces.Count + 1);
            var capPts = new List<Vector3d>();

            for (int fi = 0; fi < faces.Count; ++fi) {
                List<Vector3d> f = faces[fi];
                var outPoly = new List<Vector3d>(f.Count + 1);
                int cnt = f.Count;
                for (int i = 0; i < cnt; ++i) {
                    Vector3d a = f[i];
                    Vector3d b = f[(i + 1) % cnt];
                    double da = a.Dot(n) - d;
                    double db = b.Dot(n) - d;
                    bool inA = da <= eps;
                    bool inB = db <= eps;
                    if (inA) outPoly.Add(a);
                    if (inA != inB) {
                        double t = da / (da - db);
                        Vector3d inter = a + t * (b - a);
                        outPoly.Add(inter);
                        capPts.Add(inter);
                    } else if (Math.Abs(da) <= eps) {
                        capPts.Add(a);
                    }
                }
                if (outPoly.Count >= 3)
                    kept.Add(outPoly);
            }

            if (capPts.Count >= 3) {
                BuildOrthonormalBasis(n, out Vector3d u, out Vector3d v);
                // Deduplicate cap vertices and sort CCW around centroid
                var uniq = new List<Vector3d>();
                Vector3d c = Vector3d.Zero;
                for (int i = 0; i < capPts.Count; ++i) {
                    Vector3d p = capPts[i];
                    bool dup = false;
                    for (int k = 0; k < uniq.Count; ++k) {
                        if (ScaledDistSq(uniq[k], p, diag) <= 1e-22) { dup = true; break; }
                    }
                    if (!dup) { uniq.Add(p); c += p; }
                }
                if (uniq.Count >= 3) {
                    c /= uniq.Count;
                    uniq.Sort((p, q) => {
                        double ap = g3.CoreMathPort.CoreMath.Atan2((p - c).Dot(v), (p - c).Dot(u));
                        double aq = g3.CoreMathPort.CoreMath.Atan2((q - c).Dot(v), (q - c).Dot(u));
                        return ap.CompareTo(aq);
                    });
                    kept.Add(uniq);
                }
            }
            return kept;
        }

        static bool HullContainsMeshVertices(ConvexHull3 hull, DMesh3 mesh)
        {
            foreach (int vid in UsedVertexIdsSorted(mesh)) {
                if (hull.PointLocation(mesh.GetVertex(vid)) > 0)
                    return false;
            }
            return true;
        }

        static AxisAlignedBox3d PointsBounds(Vector3d[] pts)
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            for (int i = 0; i < pts.Length; ++i)
                b.Contain(pts[i]);
            return b;
        }
    }
}
