// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    public partial class MeshConvexDecomposition
    {
        /// <summary>
        /// Direct exact general-plane cutter (Option 1B).
        /// Splits a closed, clean, outward-oriented solid along the exact plane <c>normal · x = offset</c>
        /// without constructing a 3D arrangement or running multi-sheet coupled rounding.
        /// Returns <c>true</c> iff both halves are non-empty and clean
        /// (<see cref="MeshRobustRepair.NotCleanReason"/> == <c>""</c>).
        /// Returns <c>false</c> with <paramref name="nonSplitting"/> = <c>true</c> when the plane does not
        /// strictly separate the mesh vertices.
        /// </summary>
        internal static bool ExactPlaneCut(
            DMesh3 piece,
            Vector3d normal,
            double offset,
            out DMesh3 neg,
            out DMesh3 pos,
            out bool nonSplitting,
            out string error,
            double roundingMaxDisplacement = double.NaN,
            double roundingDegenerateArea = double.NaN)
            => ExactPlaneCut(piece, normal, offset, out neg, out pos, out nonSplitting, out error, out _,
                roundingMaxDisplacement, roundingDegenerateArea);

        /// <summary>
        /// As above; <paramref name="crossing"/> is how far the repair of thin triangles moved a vertex of a half out of the
        /// convex hull of that half (0 if it did not).
        /// </summary>
        internal static bool ExactPlaneCut(
            DMesh3 piece,
            Vector3d normal,
            double offset,
            out DMesh3 neg,
            out DMesh3 pos,
            out bool nonSplitting,
            out string error,
            out double crossing,
            double roundingMaxDisplacement = double.NaN,
            double roundingDegenerateArea = double.NaN)
        {
            // A vertex closer to the plane than MaxCutCrossing counts as on it. A cut almost through an earlier face otherwise leaves a hair of
            // that thickness on one half, and every later cut of the half meets the hair and fails or splits off dust.
            double onPlane = piece == null || piece.TriangleCount == 0 ? 0.0 : MaxCutCrossing * UsedBounds(piece).DiagonalLength * normal.Length;
            bool ok = ExactPlaneCut(piece, normal, offset, onPlane, out bool snapped, out neg, out pos, out nonSplitting, out error, out crossing,
                roundingMaxDisplacement, roundingDegenerateArea);
            if (ok || !snapped || nonSplitting)
                return ok;
            return ExactPlaneCut(piece, normal, offset, 0.0, out _, out neg, out pos, out nonSplitting, out error, out crossing,
                roundingMaxDisplacement, roundingDegenerateArea);
        }

        // onPlane: vertices with a smaller plane value are moved onto the plane in the combinatorics (not in space); snapped: there was one.
        static bool ExactPlaneCut(
            DMesh3 piece,
            Vector3d normal,
            double offset,
            double onPlane,
            out bool snapped,
            out DMesh3 neg,
            out DMesh3 pos,
            out bool nonSplitting,
            out string error,
            out double crossing,
            double roundingMaxDisplacement,
            double roundingDegenerateArea)
        {
            snapped = false;
            crossing = 0.0;
            neg = null;
            pos = null;
            nonSplitting = false;
            error = null;

            if (piece == null || piece.TriangleCount == 0) {
                error = "empty piece";
                return false;
            }
            if (!IsFinite(normal) || !IsFinite(offset)) {
                error = "non-finite cutting plane";
                return false;
            }
            if (normal.x == 0.0 && normal.y == 0.0 && normal.z == 0.0) {
                error = "zero cutting plane normal";
                return false;
            }

            // 1. Decompose plane normal and offset onto exact integers (ax*x + ay*y + az*z - d = 0)
            // and establish a single common power-of-two exponent eGrid for all vertices.
            ExactPoint3.Decompose(normal.x, out BigInteger nxm, out int nxe);
            ExactPoint3.Decompose(normal.y, out BigInteger nym, out int nye);
            ExactPoint3.Decompose(normal.z, out BigInteger nzm, out int nze);
            ExactPoint3.Decompose(offset, out BigInteger dm, out int de);

            int eNormal = int.MaxValue;
            if (!nxm.IsZero && nxe < eNormal) eNormal = nxe;
            if (!nym.IsZero && nye < eNormal) eNormal = nye;
            if (!nzm.IsZero && nze < eNormal) eNormal = nze;
            if (eNormal == int.MaxValue) {
                error = "zero cutting plane normal";
                return false;
            }

            BigInteger pAx = nxm.IsZero ? BigInteger.Zero : (nxm << (nxe - eNormal));
            BigInteger pAy = nym.IsZero ? BigInteger.Zero : (nym << (nye - eNormal));
            BigInteger pAz = nzm.IsZero ? BigInteger.Zero : (nzm << (nze - eNormal));

            int maxVertId = piece.MaxVertexID;
            var usedFlags = new bool[maxVertId];
            var usedList = new List<int>(piece.VertexCount);
            foreach (int tid in piece.TriangleIndices()) {
                Index3i t = piece.GetTriangle(tid);
                if (!usedFlags[t.a]) { usedFlags[t.a] = true; usedList.Add(t.a); }
                if (!usedFlags[t.b]) { usedFlags[t.b] = true; usedList.Add(t.b); }
                if (!usedFlags[t.c]) { usedFlags[t.c] = true; usedList.Add(t.c); }
            }
            usedList.Sort();

            int eGrid = int.MaxValue;
            if (!dm.IsZero) {
                int neededEGrid = de - eNormal;
                if (neededEGrid < eGrid) eGrid = neededEGrid;
            }
            for (int i = 0; i < usedList.Count; ++i) {
                Vector3d p = piece.GetVertex(usedList[i]);
                ExactPoint3.Decompose(p.x, out BigInteger xm, out int xe);
                ExactPoint3.Decompose(p.y, out BigInteger ym, out int ye);
                ExactPoint3.Decompose(p.z, out BigInteger zm, out int ze);
                if (!xm.IsZero && xe < eGrid) eGrid = xe;
                if (!ym.IsZero && ye < eGrid) eGrid = ye;
                if (!zm.IsZero && ze < eGrid) eGrid = ze;
            }
            if (eGrid == int.MaxValue)
                eGrid = 0;

            // normal_i = pA_i * 2^eNormal, v_i = x_i * 2^eGrid => normal·v = (pA·x) * 2^(eNormal + eGrid).
            // offset = dm * 2^de = pD * 2^(eNormal + eGrid), with de - (eNormal + eGrid) >= 0 by choice of eGrid.
            BigInteger pD = dm.IsZero ? BigInteger.Zero : (dm << (de - (eNormal + eGrid)));

            // 2. Classify vertices with fast double filter + exact BigInteger fallback.
            var side = new sbyte[maxVertId];
            bool anyNeg = false, anyPos = false;
            var exactPlaneValCache = new Dictionary<int, BigInteger>();

            // Precompute double magnitudes for filter safety
            double anx = Math.Abs(normal.x), any = Math.Abs(normal.y), anz = Math.Abs(normal.z), ad = Math.Abs(offset);
            bool planeFilterSafe =
                anx < 1e140 && any < 1e140 && anz < 1e140 && ad < 1e280 &&
                (anx == 0 || anx > 1e-140) && (any == 0 || any > 1e-140) && (anz == 0 || anz > 1e-140) &&
                (ad == 0 || ad > 1e-280);

            for (int i = 0; i < usedList.Count; ++i) {
                int vid = usedList[i];
                Vector3d p = piece.GetVertex(vid);
                sbyte s = 0;
                bool decided = false;

                if (planeFilterSafe) {
                    double px = Math.Abs(p.x), py = Math.Abs(p.y), pz = Math.Abs(p.z);
                    if (px < 1e140 && py < 1e140 && pz < 1e140 &&
                        (px == 0 || px > 1e-140) && (py == 0 || py > 1e-140) && (pz == 0 || pz > 1e-140)) {
                        double tx = normal.x * p.x;
                        double ty = normal.y * p.y;
                        double tz = normal.z * p.z;
                        double val = (tx + ty + tz) - offset;
                        double sum = Math.Abs(tx) + Math.Abs(ty) + Math.Abs(tz) + ad;
                        // IEEE-754 filter bound for val = ((n.x*p.x + n.y*p.y) + n.z*p.z) - offset (u = 2^-53):
                        // inputs lie in (1e-140, 1e140) so products avoid underflow/overflow; each term incurs at most
                        // 4 roundings (1 mul + 3 add/sub), giving |fl(val) - exact| <= gamma_4 * sum < 4.01 * u * sum << 16 * u * sum.
                        // Guarding sum > 1e-200 prevents bound underflow.
                        double bound = 16.0 * ExactPredicates.Epsilon * sum;
                        if (sum > 1e-200 && val > bound) {
                            s = 1;
                            decided = true;
                        } else if (sum > 1e-200 && val < -bound) {
                            s = -1;
                            decided = true;
                        }
                    }
                }

                if (!decided) {
                    BigInteger ev = EvalPlaneExact(p, pAx, pAy, pAz, pD, eGrid);
                    exactPlaneValCache[vid] = ev;
                    s = (sbyte)ev.Sign;
                }
                if (s != 0 && onPlane > 0.0 && Math.Abs(normal.Dot(p) - offset) <= onPlane) {
                    s = 0;
                    snapped = true;
                }

                side[vid] = s;
                if (s < 0) anyNeg = true;
                else if (s > 0) anyPos = true;
            }

            if (!anyNeg || !anyPos) {
                nonSplitting = true;
                if (anyPos && !anyNeg)
                    pos = new DMesh3(piece);
                else
                    neg = new DMesh3(piece);
                return false;
            }

            // Lazy exact vertex evaluation helper
            BigInteger GetPlaneVal(int vid)
            {
                if (exactPlaneValCache.TryGetValue(vid, out BigInteger cached))
                    return cached;
                BigInteger ev = EvalPlaneExact(piece.GetVertex(vid), pAx, pAy, pAz, pD, eGrid);
                exactPlaneValCache[vid] = ev;
                return ev;
            }

            // Shared vertex pool for the cut: [0..maxVertId-1] = original mesh vertices (lazy exact),
            // [cutVertexBase..] = exact rational edge-plane intersections.
            var origExactCache = new Dictionary<int, ExactPoint3>();
            ExactPoint3 GetOrigExact(int vid)
            {
                if (origExactCache.TryGetValue(vid, out ExactPoint3 ep))
                    return ep;
                Vector3d p = piece.GetVertex(vid);
                ExactPoint3.Decompose(p.x, out BigInteger xm, out int xe);
                ExactPoint3.Decompose(p.y, out BigInteger ym, out int ye);
                ExactPoint3.Decompose(p.z, out BigInteger zm, out int ze);
                ep = ExactPoint3.FromInteger(
                    xm.IsZero ? BigInteger.Zero : (xm << (xe - eGrid)),
                    ym.IsZero ? BigInteger.Zero : (ym << (ye - eGrid)),
                    zm.IsZero ? BigInteger.Zero : (zm << (ze - eGrid)));
                origExactCache[vid] = ep;
                return ep;
            }

            var cutVertExacts = new List<ExactPoint3>();
            var cutVertDoubles = new List<Vector3d>();
            var edgeCutMap = new Dictionary<long, int>(EdgeKeyComparer.Instance);

            int GetOrCreateEdgeCut(int u, int v)
            {
                int a = u < v ? u : v;
                int b = u < v ? v : u;
                long key = MakeDirectedEdgeKey(a, b);
                if (edgeCutMap.TryGetValue(key, out int existing))
                    return existing;

                BigInteger fa = BigInteger.Abs(GetPlaneVal(a));
                BigInteger fb = BigInteger.Abs(GetPlaneVal(b));
                ExactPoint3 ea = GetOrigExact(a);
                ExactPoint3 eb = GetOrigExact(b);
                BigInteger denom = fa + fb;
                // p = (fb * ea + fa * eb) / (fa + fb)
                ExactPoint3 ep = ExactPoint3.Create(
                    fb * ea.X + fa * eb.X,
                    fb * ea.Y + fa * eb.Y,
                    fb * ea.Z + fa * eb.Z,
                    denom);

                int newId = maxVertId + cutVertExacts.Count;
                cutVertExacts.Add(ep);
                cutVertDoubles.Add(new Vector3d(
                    ExactPoint3.ToDouble(ep.X, ep.W, eGrid),
                    ExactPoint3.ToDouble(ep.Y, ep.W, eGrid),
                    ExactPoint3.ToDouble(ep.Z, ep.W, eGrid)));
                edgeCutMap[key] = newId;
                return newId;
            }

            sbyte GetNodeSide(int id)
            {
                return id >= maxVertId ? (sbyte)0 : side[id];
            }

            ExactPoint3 GetNodeExact(int id)
            {
                return id >= maxVertId ? cutVertExacts[id - maxVertId] : GetOrigExact(id);
            }

            Vector3d GetNodeDouble(int id)
            {
                return id >= maxVertId ? cutVertDoubles[id - maxVertId] : piece.GetVertex(id);
            }

            // 3. Split triangles & collect exact cap half-edge bags.
            // When triangle groups are active (only on pieces carrying passengers), passenger triangles keep group 1
            // (PassengerTriangleGroup), while host triangles and new cut caps use group 0 (HostTriangleGroup).
            bool trackGroups = piece.HasTriangleGroups;
            var negTris = new List<Index3i>(piece.TriangleCount);
            var posTris = new List<Index3i>(piece.TriangleCount);
            var negGroups = trackGroups ? new List<int>(piece.TriangleCount) : null;
            var posGroups = trackGroups ? new List<int>(piece.TriangleCount) : null;
            var negCapBag = new DirectedEdgeBag();
            var posCapBag = new DirectedEdgeBag();

            void AddSideTri(bool toNeg, int a, int b, int c, int gid)
            {
                if (toNeg) {
                    negTris.Add(new Index3i(a, b, c));
                    if (trackGroups) negGroups.Add(gid);
                    if (GetNodeSide(a) == 0 && GetNodeSide(b) == 0) negCapBag.Toggle(b, a);
                    if (GetNodeSide(b) == 0 && GetNodeSide(c) == 0) negCapBag.Toggle(c, b);
                    if (GetNodeSide(c) == 0 && GetNodeSide(a) == 0) negCapBag.Toggle(a, c);
                } else {
                    posTris.Add(new Index3i(a, b, c));
                    if (trackGroups) posGroups.Add(gid);
                    if (GetNodeSide(a) == 0 && GetNodeSide(b) == 0) posCapBag.Toggle(b, a);
                    if (GetNodeSide(b) == 0 && GetNodeSide(c) == 0) posCapBag.Toggle(c, b);
                    if (GetNodeSide(c) == 0 && GetNodeSide(a) == 0) posCapBag.Toggle(a, c);
                }
            }

            foreach (int tid in piece.TriangleIndices()) {
                Index3i t = piece.GetTriangle(tid);
                int gid = trackGroups ? piece.GetTriangleGroup(tid) : 0;
                sbyte sa = side[t.a], sb = side[t.b], sc = side[t.c];

                if (sa == 0 && sb == 0 && sc == 0) {
                    // Coplanar triangle: assign to the side whose outward normal agrees with its face normal.
                    ExactPoint3 ea = GetOrigExact(t.a);
                    ExactPoint3 eb = GetOrigExact(t.b);
                    ExactPoint3 ec = GetOrigExact(t.c);
                    BigInteger ux = eb.X - ea.X, uy = eb.Y - ea.Y, uz = eb.Z - ea.Z;
                    BigInteger vx = ec.X - ea.X, vy = ec.Y - ea.Y, vz = ec.Z - ea.Z;
                    BigInteger nxT = uy * vz - uz * vy;
                    BigInteger nyT = uz * vx - ux * vz;
                    BigInteger nzT = ux * vy - uy * vx;
                    int dotSign = (nxT * pAx + nyT * pAy + nzT * pAz).Sign;
                    if (dotSign > 0)
                        AddSideTri(true, t.a, t.b, t.c, gid);
                    else if (dotSign < 0)
                        AddSideTri(false, t.a, t.b, t.c, gid);
                    continue;
                }

                if (sa <= 0 && sb <= 0 && sc <= 0) {
                    AddSideTri(true, t.a, t.b, t.c, gid);
                    continue;
                }
                if (sa >= 0 && sb >= 0 && sc >= 0) {
                    AddSideTri(false, t.a, t.b, t.c, gid);
                    continue;
                }

                // Rotate indices so a is the isolated vertex (if 1+2) or the zero vertex (if 1+1+1).
                int a = t.a, b = t.b, c = t.c;
                int zeroCount = (sa == 0 ? 1 : 0) + (sb == 0 ? 1 : 0) + (sc == 0 ? 1 : 0);
                if (zeroCount == 1) {
                    if (sb == 0) { a = t.b; b = t.c; c = t.a; sa = sb; sb = side[b]; sc = side[c]; }
                    else if (sc == 0) { a = t.c; b = t.a; c = t.b; sa = sc; sb = side[b]; sc = side[c]; }
                    int m = GetOrCreateEdgeCut(b, c);
                    AddSideTri(sb < 0, a, b, m, gid);
                    AddSideTri(sc < 0, a, m, c, gid);
                } else {
                    // 1 vertex strictly on one side, 2 vertices strictly on the opposite side.
                    int negCount = (sa < 0 ? 1 : 0) + (sb < 0 ? 1 : 0) + (sc < 0 ? 1 : 0);
                    sbyte isoSide = negCount == 1 ? (sbyte)-1 : (sbyte)1;
                    if (sb == isoSide) { a = t.b; b = t.c; c = t.a; sa = sb; }
                    else if (sc == isoSide) { a = t.c; b = t.a; c = t.b; sa = sc; }
                    int mab = GetOrCreateEdgeCut(a, b);
                    int mac = GetOrCreateEdgeCut(a, c);
                    AddSideTri(isoSide < 0, a, mab, mac, gid);
                    bool pairToNeg = isoSide > 0;
                    // Deterministic quad split (mab, b, c, mac) using smaller endpoint id diagonal
                    if (b < c) {
                        AddSideTri(pairToNeg, mab, b, c, gid);
                        AddSideTri(pairToNeg, mab, c, mac, gid);
                    } else {
                        AddSideTri(pairToNeg, mab, b, mac, gid);
                        AddSideTri(pairToNeg, b, c, mac, gid);
                    }
                }
            }

            if (negTris.Count == 0 || posTris.Count == 0) {
                nonSplitting = true;
                if (posTris.Count > 0) pos = new DMesh3(piece);
                else neg = new DMesh3(piece);
                return false;
            }

            // 4. Exact 2D cap triangulation via ExactTriangulation2.
            BigInteger absAx = BigInteger.Abs(pAx), absAy = BigInteger.Abs(pAy), absAz = BigInteger.Abs(pAz);
            int dropAxis = (absAx >= absAy && absAx >= absAz) ? 0 : (absAy >= absAz ? 1 : 2);
            int axU, axV, projSign;
            if (dropAxis == 0) { axU = 1; axV = 2; projSign = pAx.Sign; }
            else if (dropAxis == 1) { axU = 2; axV = 0; projSign = pAy.Sign; }
            else { axU = 0; axV = 1; projSign = pAz.Sign; }

            if (negCapBag.Count > 0 || posCapBag.Count > 0) {
                bool exactOpposite = BagsAreExactReverse(negCapBag, posCapBag);
                if (exactOpposite) {
                    if (!TriangulateCapBagExact(negCapBag, maxVertId, GetNodeExact, GetNodeDouble, axU, axV, projSign, out List<Index3i> capTris, out error))
                        return false;
                    for (int i = 0; i < capTris.Count; ++i) {
                        Index3i ct = capTris[i];
                        negTris.Add(ct);
                        posTris.Add(new Index3i(ct.a, ct.c, ct.b));
                        if (trackGroups) {
                            negGroups.Add(HostTriangleGroup);
                            posGroups.Add(HostTriangleGroup);
                        }
                    }
                } else {
                    if (negCapBag.Count > 0) {
                        if (!TriangulateCapBagExact(negCapBag, maxVertId, GetNodeExact, GetNodeDouble, axU, axV, projSign, out List<Index3i> negCap, out error))
                            return false;
                        negTris.AddRange(negCap);
                        if (trackGroups) for (int i = 0; i < negCap.Count; ++i) negGroups.Add(HostTriangleGroup);
                    }
                    if (posCapBag.Count > 0) {
                        if (!TriangulateCapBagExact(posCapBag, maxVertId, GetNodeExact, GetNodeDouble, axU, axV, -projSign, out List<Index3i> posCap, out error))
                            return false;
                        posTris.AddRange(posCap);
                        if (trackGroups) for (int i = 0; i < posCap.Count; ++i) posGroups.Add(HostTriangleGroup);
                    }
                }
            }

            // 5. Assemble compact meshes (preserving original double positions) & verify / repair single shell.
            // MeshRoundingRepair.MaxDisplacement and DegenerateArea are already dimensionless factors relative to diag/diag^2.
            double effMaxDisp = IsFinite(roundingMaxDisplacement) && roundingMaxDisplacement >= 0.0
                ? roundingMaxDisplacement
                : 1e-5;
            double effDegenArea = IsFinite(roundingDegenerateArea) && roundingDegenerateArea >= 0.0
                ? roundingDegenerateArea
                : 1e-12;

            neg = BuildHalfMesh(negTris, negGroups, maxVertId, GetNodeDouble, out bool[] negOrig);
            pos = BuildHalfMesh(posTris, posGroups, maxVertId, GetNodeDouble, out bool[] posOrig);

            if (!EnsureCleanHalf(ref neg, negOrig, effMaxDisp, effDegenArea, out double negBeyond, out error)) {
                error = "neg half not clean: " + error;
                return false;
            }
            if (!EnsureCleanHalf(ref pos, posOrig, effMaxDisp, effDegenArea, out double posBeyond, out error)) {
                error = "pos half not clean: " + error;
                return false;
            }

            crossing = Math.Max(negBeyond, posBeyond);
            return true;
        }

        // Repairs the thin triangles of a half, first with moves that stay in its convex hull: the hulls of the two halves touch in the
        // cut plane, and the hull of the piece touches those of its neighbours in the planes of earlier cuts, so a vertex pushed out
        // of the hull makes hulls overlap there. If that leaves a defect, without this limit.
        // beyondHull: how far a vertex of the result lies outside of the hull.
        static bool EnsureCleanHalf(ref DMesh3 half, bool[] isOrig, double maxDisp, double degenArea, out double beyondHull, out string error)
        {
            beyondHull = 0.0;
            error = null;
            if (string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(half, checkSelfIntersections: true)))
                return true;
            double limit = 0.1 * MaxCutCrossing * half.CachedBounds.DiagonalLength;
            Func<Vector3d, double> distance = DistanceBeyondHull(half);
            if (distance != null) {
                var kept = new DMesh3(half);
                RepairHalf(kept, isOrig, maxDisp, degenArea, (v, p) => distance(p) <= limit);
                if (KeepsVertices(kept, isOrig) && string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(kept, checkSelfIntersections: true))) {
                    half = kept;
                    return true;
                }
            }
            RepairHalf(half, isOrig, maxDisp, degenArea, null);
            error = MeshRobustRepair.NotCleanReason(half, checkSelfIntersections: true);
            if (string.IsNullOrEmpty(error) && !KeepsVertices(half, isOrig))
                error = "the repair removed a vertex of the piece";
            if (!string.IsNullOrEmpty(error))
                return false;
            error = null;
            if (distance == null) {
                beyondHull = double.PositiveInfinity;
                return true;
            }
            foreach (int vid in half.VertexIndices())
                beyondHull = Math.Max(beyondHull, distance(half.GetVertex(vid)));
            return true;
        }

        // Signed distance of a point to the farthest facet plane of the convex hull of the mesh (positive: outside); null if it has no hull.
        static Func<Vector3d, double> DistanceBeyondHull(DMesh3 mesh)
        {
            var hull = new ConvexHull3(mesh) { BuildMesh = false, MergeCoplanarFaces = true };
            if (!hull.Compute() || hull.HullFacets == null)
                return null;
            // (At the end of a rod thinner than about 2e-5 of its length HullPlanes has no plane: a vertex pushed out there is not reported,
            // and the overlap test of the hulls has to find it.)
            HullPlanes(hull, out List<Vector3d> normals, out List<double> offsets);
            return p => {
                double max = double.NegativeInfinity;
                for (int i = 0; i < normals.Count; ++i)
                    max = Math.Max(max, normals[i].Dot(p) - offsets[i]);
                return max;
            };
        }

        // The vertices of the piece stay in place, and a separate small part of the half is not a defect: a result without them has lost volume.
        static bool KeepsVertices(DMesh3 half, bool[] isOrig)
        {
            for (int v = 0; v < isOrig.Length; ++v)
                if (isOrig[v] && !half.IsVertex(v))
                    return false;
            return true;
        }

        static void RepairHalf(DMesh3 half, bool[] isOrig, double maxDisp, double degenArea, Func<int, Vector3d, bool> allowed)
        {
            new MeshRoundingRepair(half) {
                SharedPositionsTouch = true,
                RemoveTinyComponents = false,
                FixedVertexF = v => v < isOrig.Length && isOrig[v],
                ExactVertexF = v => v < isOrig.Length && isOrig[v],
                AllowedPositionF = allowed,
                FixedWhereCoarse = false,
                UlpFactor = 0,
                AbsoluteTolerance = 0,
                MaxDisplacement = maxDisp,
                DegenerateArea = degenArea
            }.Apply();
        }

        static DMesh3 BuildHalfMesh(List<Index3i> tris, List<int> groups, int origMaxVertId, Func<int, Vector3d> getPos, out bool[] isOrig)
        {
            var mesh = DMesh3.WithoutNormals();
            if (groups != null)
                mesh.EnableTriangleGroups(0);
            var remap = new Dictionary<int, int>();
            var origList = new List<bool>();
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                int a = MapV(t.a), b = MapV(t.b), c = MapV(t.c);
                if (a != b && b != c && c != a) {
                    if (groups != null)
                        mesh.AppendTriangle(a, b, c, groups[i]);
                    else
                        mesh.AppendTriangle(a, b, c);
                }
            }
            isOrig = origList.ToArray();
            return mesh;

            int MapV(int nodeId)
            {
                if (remap.TryGetValue(nodeId, out int vid))
                    return vid;
                vid = mesh.AppendVertex(getPos(nodeId));
                remap[nodeId] = vid;
                origList.Add(nodeId < origMaxVertId);
                return vid;
            }
        }

        static BigInteger EvalPlaneExact(Vector3d p, BigInteger pAx, BigInteger pAy, BigInteger pAz, BigInteger pD, int eGrid)
        {
            ExactPoint3.Decompose(p.x, out BigInteger xm, out int xe);
            ExactPoint3.Decompose(p.y, out BigInteger ym, out int ye);
            ExactPoint3.Decompose(p.z, out BigInteger zm, out int ze);
            BigInteger x = xm.IsZero ? BigInteger.Zero : (xm << (xe - eGrid));
            BigInteger y = ym.IsZero ? BigInteger.Zero : (ym << (ye - eGrid));
            BigInteger z = zm.IsZero ? BigInteger.Zero : (zm << (ze - eGrid));
            return pAx * x + pAy * y + pAz * z - pD;
        }

        static long MakeDirectedEdgeKey(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        sealed class DirectedEdgeBag
        {
            public readonly Dictionary<long, int> Counts = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            public readonly List<long> Keys = new List<long>();
            public int Count => Counts.Count;

            public void Toggle(int u, int v)
            {
                if (u == v) return;
                long rev = MakeDirectedEdgeKey(v, u);
                if (Counts.TryGetValue(rev, out int rc) && rc > 0) {
                    if (rc == 1) Counts.Remove(rev);
                    else Counts[rev] = rc - 1;
                } else {
                    long fwd = MakeDirectedEdgeKey(u, v);
                    if (!Counts.TryGetValue(fwd, out int fc))
                        Keys.Add(fwd);
                    Counts[fwd] = fc + 1;
                }
            }
        }

        static bool BagsAreExactReverse(DirectedEdgeBag a, DirectedEdgeBag b)
        {
            if (a.Count != b.Count)
                return false;
            foreach (var kv in a.Counts) {
                int u = (int)(kv.Key >> 32);
                int v = (int)(uint)kv.Key;
                long rev = MakeDirectedEdgeKey(v, u);
                if (!b.Counts.TryGetValue(rev, out int bc) || bc != kv.Value)
                    return false;
            }
            return true;
        }

        readonly struct ExactPoint2Key : IEquatable<ExactPoint2Key>
        {
            public readonly BigInteger U, V, W;
            public ExactPoint2Key(BigInteger u, BigInteger v, BigInteger w) { U = u; V = v; W = w; }
            public bool Equals(ExactPoint2Key other) => U == other.U && V == other.V && W == other.W;
            public override bool Equals(object obj) => obj is ExactPoint2Key k && Equals(k);
            public override int GetHashCode()
            {
                unchecked {
                    int h = U.GetHashCode();
                    h = h * 31 + V.GetHashCode();
                    return h * 31 + W.GetHashCode();
                }
            }
        }

        static ExactPoint2Key Reduce2D(BigInteger u, BigInteger v, BigInteger w)
        {
            if (w.Sign < 0) { u = -u; v = -v; w = -w; }
            if (!w.IsOne) {
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(u), BigInteger.Abs(v));
                g = BigInteger.GreatestCommonDivisor(g, w);
                if (!g.IsOne && !g.IsZero) {
                    u /= g; v /= g; w /= g;
                }
            }
            return new ExactPoint2Key(u, v, w);
        }

        static bool TriangulateCapBagExact(
            DirectedEdgeBag bag,
            int maxVertId,
            Func<int, ExactPoint3> getExact,
            Func<int, Vector3d> getDouble,
            int axU, int axV, int projSign,
            out List<Index3i> capTris,
            out string error)
        {
            capTris = new List<Index3i>();
            error = null;
            if (bag.Count == 0)
                return true;

            // Collect unique cap points by exact reduced 2D coordinates (bijective on the plane).
            var keyToLocal = new Dictionary<ExactPoint2Key, int>();
            var nodeToLocal = new Dictionary<int, int>();
            var localToNode = new List<int>();
            var ptsU = new List<BigInteger>();
            var ptsV = new List<BigInteger>();
            var ptsW = new List<BigInteger>();
            var ptsDbl = new List<Vector2d>();
            var isExactDouble = new List<bool>();

            int MapCapPoint(int nodeId)
            {
                bool origExact = nodeId < maxVertId;
                if (nodeToLocal.TryGetValue(nodeId, out int li))
                    return li;
                ExactPoint3 ep = getExact(nodeId);
                BigInteger u = ep[axU];
                BigInteger v = ep[axV];
                BigInteger w = ep.W;
                ExactPoint2Key k = Reduce2D(u, v, w);
                if (keyToLocal.TryGetValue(k, out li)) {
                    nodeToLocal[nodeId] = li;
                    if (origExact && !isExactDouble[li]) {
                        Vector3d dOrig = getDouble(nodeId);
                        ptsDbl[li] = new Vector2d(
                            axU == 0 ? dOrig.x : (axU == 1 ? dOrig.y : dOrig.z),
                            axV == 0 ? dOrig.x : (axV == 1 ? dOrig.y : dOrig.z));
                        isExactDouble[li] = true;
                    }
                    return li;
                }
                li = localToNode.Count;
                keyToLocal[k] = li;
                nodeToLocal[nodeId] = li;
                localToNode.Add(nodeId);
                ptsU.Add(k.U);
                ptsV.Add(k.V);
                ptsW.Add(k.W);
                Vector3d d = getDouble(nodeId);
                double du = axU == 0 ? d.x : (axU == 1 ? d.y : d.z);
                double dv = axV == 0 ? d.x : (axV == 1 ? d.y : d.z);
                ptsDbl.Add(new Vector2d(du, dv));
                isExactDouble.Add(origExact);
                return li;
            }

            // Build local directed edge multiset (remapped to deduplicated cap vertex indices).
            var dirCounts = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            foreach (var kv in bag.Counts) {
                if (kv.Value <= 0) continue;
                int nu = (int)(kv.Key >> 32);
                int nv = (int)(uint)kv.Key;
                int lu = MapCapPoint(nu);
                int lv = MapCapPoint(nv);
                if (lu == lv) continue;
                // Flip edge direction if projSign < 0 so CCW in projected (U, V) matches outward cap normal.
                int ea = projSign > 0 ? lu : lv;
                int eb = projSign > 0 ? lv : lu;
                long dk = MakeDirectedEdgeKey(ea, eb);
                dirCounts.TryGetValue(dk, out int prev);
                dirCounts[dk] = prev + kv.Value;
                long rk = MakeDirectedEdgeKey(eb, ea);
                if (dirCounts.TryGetValue(rk, out int rc) && rc > 0) {
                    int m = Math.Min(dirCounts[dk], rc);
                    if (dirCounts[dk] == m) dirCounts.Remove(dk);
                    else dirCounts[dk] -= m;
                    if (rc == m) dirCounts.Remove(rk);
                    else dirCounts[rk] -= m;
                }
            }

            int nIn = localToNode.Count;
            if (nIn < 3 || dirCounts.Count < 3)
                return true;

            // Compute exact integer super-triangle strictly enclosing all cap points.
            BigInteger minUi = FloorRatio(ptsU[0], ptsW[0]);
            BigInteger maxUi = CeilRatio(ptsU[0], ptsW[0]);
            BigInteger minVi = FloorRatio(ptsV[0], ptsW[0]);
            BigInteger maxVi = CeilRatio(ptsV[0], ptsW[0]);
            for (int i = 1; i < nIn; ++i) {
                BigInteger fu = FloorRatio(ptsU[i], ptsW[i]);
                BigInteger cu = CeilRatio(ptsU[i], ptsW[i]);
                BigInteger fv = FloorRatio(ptsV[i], ptsW[i]);
                BigInteger cv = CeilRatio(ptsV[i], ptsW[i]);
                if (fu < minUi) minUi = fu;
                if (cu > maxUi) maxUi = cu;
                if (fv < minVi) minVi = fv;
                if (cv > maxVi) maxVi = cv;
            }
            BigInteger spanU = maxUi - minUi;
            BigInteger spanV = maxVi - minVi;
            BigInteger span = spanU > spanV ? spanU : spanV;
            if (span < BigInteger.One) span = BigInteger.One;
            BigInteger midU = (minUi + maxUi) / 2;
            BigInteger midV = (minVi + maxVi) / 2;
            BigInteger sSize = span * 16 + 16;

            int s0 = nIn, s1 = nIn + 1, s2 = nIn + 2;
            ptsU.Add(midU - sSize * 2); ptsV.Add(midV - sSize); ptsW.Add(BigInteger.One);
            ptsU.Add(midU + sSize * 2); ptsV.Add(midV - sSize); ptsW.Add(BigInteger.One);
            ptsU.Add(midU);             ptsV.Add(midV + sSize * 3); ptsW.Add(BigInteger.One);

            int Orient2dExact(int a, int b, int c)
            {
                // Homogeneous 3x3 determinant with W > 0:
                // | u_a  v_a  w_a |
                // | u_b  v_b  w_b |
                // | u_c  v_c  w_c |
                // Only use the double filter when all three points are original exact double vertices;
                // edge-plane intersections can reduce to W == 1 with >53-bit numerators whose double is rounded.
                if (a < nIn && b < nIn && c < nIn && isExactDouble[a] && isExactDouble[b] && isExactDouble[c]) {
                    int fo = ExactPredicates.Orient2dFilter(
                        ptsDbl[b].x - ptsDbl[a].x, ptsDbl[b].y - ptsDbl[a].y,
                        ptsDbl[c].x - ptsDbl[a].x, ptsDbl[c].y - ptsDbl[a].y);
                    if (fo != 0) return fo;
                }
                BigInteger ua = ptsU[a], va = ptsV[a], wa = ptsW[a];
                BigInteger ub = ptsU[b], vb = ptsV[b], wb = ptsW[b];
                BigInteger uc = ptsU[c], vc = ptsV[c], wc = ptsW[c];
                BigInteger det =
                    ua * (vb * wc - vc * wb) -
                    va * (ub * wc - uc * wb) +
                    wa * (ub * vc - uc * vb);
                return det.Sign;
            }

            int InCircleExact(int a, int b, int c, int d)
            {
                BigInteger ud = ptsU[d], vd = ptsV[d], wd = ptsW[d];
                BigInteger wa = ptsW[a], wb = ptsW[b], wc = ptsW[c];

                BigInteger dax = ptsU[a] * wd - ud * wa;
                BigInteger day = ptsV[a] * wd - vd * wa;
                BigInteger dbx = ptsU[b] * wd - ud * wb;
                BigInteger dby = ptsV[b] * wd - vd * wb;
                BigInteger dcx = ptsU[c] * wd - ud * wc;
                BigInteger dcy = ptsV[c] * wd - vd * wc;

                BigInteger sa = dax * dax + day * day;
                BigInteger sb = dbx * dbx + dby * dby;
                BigInteger sc = dcx * dcx + dcy * dcy;

                BigInteger r00 = dax * wa, r01 = day * wa;
                BigInteger r10 = dbx * wb, r11 = dby * wb;
                BigInteger r20 = dcx * wc, r21 = dcy * wc;

                BigInteger det =
                    r00 * (r11 * sc - sb * r21) -
                    r01 * (r10 * sc - sb * r20) +
                    sa * (r10 * r21 - r11 * r20);
                return det.Sign;
            }

            // Split any constraint segment that passes strictly through another cap vertex.
            var splitDirCounts = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var segList = new List<(int u, int v, int count)>(dirCounts.Count);
            foreach (var kv in dirCounts) {
                segList.Add(((int)(kv.Key >> 32), (int)(uint)kv.Key, kv.Value));
            }
            segList.Sort((x, y) => x.u != y.u ? x.u.CompareTo(y.u) : x.v.CompareTo(y.v));

            for (int si = 0; si < segList.Count; ++si) {
                int u = segList[si].u, v = segList[si].v, cnt = segList[si].count;
                BigInteger ux = ptsU[u], uy = ptsV[u], uw = ptsW[u];
                BigInteger vx = ptsU[v], vy = ptsV[v], vw = ptsW[v];
                int cmpU = (ux * vw).CompareTo(vx * uw);
                int cmpV = (uy * vw).CompareTo(vy * uw);
                bool orderByU = cmpU != 0;
                int dirSign = orderByU ? cmpU : cmpV;

                List<int> interior = null;
                for (int p = 0; p < nIn; ++p) {
                    if (p == u || p == v) continue;
                    // Quick scale-relative double AABB reject
                    double minPx = Math.Min(ptsDbl[u].x, ptsDbl[v].x);
                    double maxPx = Math.Max(ptsDbl[u].x, ptsDbl[v].x);
                    double minPy = Math.Min(ptsDbl[u].y, ptsDbl[v].y);
                    double maxPy = Math.Max(ptsDbl[u].y, ptsDbl[v].y);
                    double magX = Math.Max(Math.Abs(minPx), Math.Max(Math.Abs(maxPx), Math.Abs(ptsDbl[p].x)));
                    double magY = Math.Max(Math.Abs(minPy), Math.Max(Math.Abs(maxPy), Math.Abs(ptsDbl[p].y)));
                    double epsX = 1e-12 * magX;
                    double epsY = 1e-12 * magY;
                    if (ptsDbl[p].x < minPx - epsX || ptsDbl[p].x > maxPx + epsX ||
                        ptsDbl[p].y < minPy - epsY || ptsDbl[p].y > maxPy + epsY)
                        continue;

                    if (Orient2dExact(u, v, p) != 0)
                        continue;

                    int cpU = CompareCoord(ptsU[p], ptsW[p], ux, uw);
                    int cpV = CompareCoord(ptsV[p], ptsW[p], uy, uw);
                    int cvU = CompareCoord(ptsU[p], ptsW[p], vx, vw);
                    int cvV = CompareCoord(ptsV[p], ptsW[p], vy, vw);
                    int c1 = orderByU ? cpU : cpV;
                    int c2 = orderByU ? cvU : cvV;
                    // Strictly between u and v along directed u->v
                    if (dirSign < 0) {
                        if (c1 > 0 && c2 < 0) {
                            if (interior == null) interior = new List<int>();
                            interior.Add(p);
                        }
                    } else {
                        if (c1 < 0 && c2 > 0) {
                            if (interior == null) interior = new List<int>();
                            interior.Add(p);
                        }
                    }
                }

                if (interior == null) {
                    AddDirected(splitDirCounts, u, v, cnt);
                } else {
                    interior.Sort((p1, p2) => {
                        int c = orderByU
                            ? CompareCoord(ptsU[p1], ptsW[p1], ptsU[p2], ptsW[p2])
                            : CompareCoord(ptsV[p1], ptsW[p1], ptsV[p2], ptsW[p2]);
                        return dirSign < 0 ? c : -c;
                    });
                    int prev = u;
                    for (int k = 0; k < interior.Count; ++k) {
                        AddDirected(splitDirCounts, prev, interior[k], cnt);
                        prev = interior[k];
                    }
                    AddDirected(splitDirCounts, prev, v, cnt);
                }
            }

            if (splitDirCounts.Count < 3)
                return true;

            try {
                var cdt = new ExactTriangulation2(s0, s1, s2, Orient2dExact, InCircleExact, nIn);
                for (int i = 0; i < nIn; ++i)
                    cdt.InsertPoint(i);
                var insertKeys = new List<long>(splitDirCounts.Keys);
                insertKeys.Sort();
                for (int i = 0; i < insertKeys.Count; ++i) {
                    long dk = insertKeys[i];
                    cdt.InsertConstraint((int)(dk >> 32), (int)(uint)dk);
                }
                cdt.MakeDelaunay();

                var allTris = new List<Index3i>();
                var edgeToTri = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                foreach (Index3i t in cdt.Triangles()) {
                    int ti = allTris.Count;
                    allTris.Add(t);
                    edgeToTri[MakeDirectedEdgeKey(t.a, t.b)] = ti;
                    edgeToTri[MakeDirectedEdgeKey(t.b, t.c)] = ti;
                    edgeToTri[MakeDirectedEdgeKey(t.c, t.a)] = ti;
                }

                // BFS winding depth starting from triangles touching the super-triangle (depth = 0).
                var visited = new bool[allTris.Count];
                var depth = new int[allTris.Count];
                var queue = new Queue<int>();
                for (int ti = 0; ti < allTris.Count; ++ti) {
                    Index3i t = allTris[ti];
                    if (t.a >= nIn || t.b >= nIn || t.c >= nIn) {
                        visited[ti] = true;
                        depth[ti] = 0;
                        queue.Enqueue(ti);
                    }
                }

                while (queue.Count > 0) {
                    int ti = queue.Dequeue();
                    Index3i t = allTris[ti];
                    int d = depth[ti];
                    VisitNeighbor(t.a, t.b, d);
                    VisitNeighbor(t.b, t.c, d);
                    VisitNeighbor(t.c, t.a, d);
                }

                void VisitNeighbor(int a, int b, int curDepth)
                {
                    if (!edgeToTri.TryGetValue(MakeDirectedEdgeKey(b, a), out int nb))
                        return;
                    if (visited[nb])
                        return;
                    splitDirCounts.TryGetValue(MakeDirectedEdgeKey(a, b), out int fwd);
                    splitDirCounts.TryGetValue(MakeDirectedEdgeKey(b, a), out int rev);
                    depth[nb] = curDepth - fwd + rev;
                    visited[nb] = true;
                    queue.Enqueue(nb);
                }

                for (int ti = 0; ti < allTris.Count; ++ti) {
                    Index3i t = allTris[ti];
                    if (t.a >= nIn || t.b >= nIn || t.c >= nIn)
                        continue;
                    if (depth[ti] <= 0)
                        continue;
                    int na = localToNode[t.a], nb = localToNode[t.b], nc = localToNode[t.c];
                    if (projSign > 0)
                        capTris.Add(new Index3i(na, nb, nc));
                    else
                        capTris.Add(new Index3i(na, nc, nb));
                }
                return true;
            } catch (Exception ex) {
                error = "cap CDT failed: " + ex.Message;
                return false;
            }
        }

        static void AddDirected(Dictionary<long, int> dict, int u, int v, int count)
        {
            if (u == v || count <= 0) return;
            long fwd = MakeDirectedEdgeKey(u, v);
            long rev = MakeDirectedEdgeKey(v, u);
            if (dict.TryGetValue(rev, out int rc) && rc > 0) {
                if (rc > count) {
                    dict[rev] = rc - count;
                    return;
                }
                dict.Remove(rev);
                count -= rc;
                if (count == 0) return;
            }
            dict.TryGetValue(fwd, out int fc);
            dict[fwd] = fc + count;
        }

        static int CompareCoord(BigInteger numA, BigInteger denA, BigInteger numB, BigInteger denB)
        {
            return (numA * denB).CompareTo(numB * denA);
        }

        static BigInteger FloorRatio(BigInteger num, BigInteger den)
        {
            BigInteger q = BigInteger.DivRem(num, den, out BigInteger r);
            if (r.Sign < 0) q -= BigInteger.One;
            return q;
        }

        static BigInteger CeilRatio(BigInteger num, BigInteger den)
        {
            BigInteger q = BigInteger.DivRem(num, den, out BigInteger r);
            if (r.Sign > 0) q += BigInteger.One;
            return q;
        }

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);
        static bool IsFinite(Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
    }
}
