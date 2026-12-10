using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Exact BigInteger 3D Voronoi-cone feasibility solver (zero tolerance) and read-only
    /// measurement spike harness for PR #2497 (GX brainstorm: C1 Voronoi-cone corners at mixed
    /// vertices, exact P_v = {0} saddle classification, lost saddle miter fill, and sliver drift).
    /// Zero library code changes in mesh_ops/.
    /// </summary>
    public static partial class MiteredOffsetC1Spike
    {
        public const double CoplanarDotThreshold = 1.0 - 1e-10;

        // =====================================================================
        // 1. Exact BigInteger 3D Voronoi-Cone Solver (P_v = {q : u_i . q <= 0})
        // =====================================================================

        public readonly struct ExactVec3
        {
            public readonly BigInteger X, Y, Z;

            public ExactVec3(BigInteger x, BigInteger y, BigInteger z)
            {
                X = x; Y = y; Z = z;
            }

            public bool IsZero => X.IsZero && Y.IsZero && Z.IsZero;

            public static ExactVec3 operator -(ExactVec3 v) => new ExactVec3(-v.X, -v.Y, -v.Z);
            public static ExactVec3 operator +(ExactVec3 a, ExactVec3 b) => new ExactVec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

            public static BigInteger Dot(ExactVec3 a, ExactVec3 b) =>
                a.X * b.X + a.Y * b.Y + a.Z * b.Z;

            public static ExactVec3 Cross(ExactVec3 a, ExactVec3 b) =>
                new ExactVec3(
                    a.Y * b.Z - a.Z * b.Y,
                    a.Z * b.X - a.X * b.Z,
                    a.X * b.Y - a.Y * b.X);

            public static BigInteger Det(ExactVec3 a, ExactVec3 b, ExactVec3 c) =>
                Dot(Cross(a, b), c);

            /// <summary>
            /// Converts a finite IEEE-754 double Vector3d bit-exactly into an integer vector
            /// scaled by a strictly positive power of two (preserving all homogeneous signs).
            /// </summary>
            public static ExactVec3 FromDoubleExact(Vector3d v)
            {
                DoubleToDyadic(v.x, out BigInteger nx, out int sx);
                DoubleToDyadic(v.y, out BigInteger ny, out int sy);
                DoubleToDyadic(v.z, out BigInteger nz, out int sz);
                int minShift = Math.Min(sx, Math.Min(sy, sz));
                BigInteger x = nx.IsZero ? BigInteger.Zero : (nx << (sx - minShift));
                BigInteger y = ny.IsZero ? BigInteger.Zero : (ny << (sy - minShift));
                BigInteger z = nz.IsZero ? BigInteger.Zero : (nz << (sz - minShift));
                return new ExactVec3(x, y, z);
            }

            /// <summary>
            /// Exact difference b - a of two finite IEEE-754 double Vector3d points, scaled by a
            /// strictly positive power of two (no intermediate floating-point subtraction rounding).
            /// </summary>
            public static ExactVec3 ExactDiff(Vector3d b, Vector3d a)
            {
                DoubleToDyadic(b.x, out BigInteger bnx, out int bsx);
                DoubleToDyadic(b.y, out BigInteger bny, out int bsy);
                DoubleToDyadic(b.z, out BigInteger bnz, out int bsz);
                DoubleToDyadic(a.x, out BigInteger anx, out int asx);
                DoubleToDyadic(a.y, out BigInteger any, out int asy);
                DoubleToDyadic(a.z, out BigInteger anz, out int asz);
                int minShift = Math.Min(
                    Math.Min(bsx, Math.Min(bsy, bsz)),
                    Math.Min(asx, Math.Min(asy, asz)));
                BigInteger dx = (bnx.IsZero ? BigInteger.Zero : (bnx << (bsx - minShift)))
                              - (anx.IsZero ? BigInteger.Zero : (anx << (asx - minShift)));
                BigInteger dy = (bny.IsZero ? BigInteger.Zero : (bny << (bsy - minShift)))
                              - (any.IsZero ? BigInteger.Zero : (any << (asy - minShift)));
                BigInteger dz = (bnz.IsZero ? BigInteger.Zero : (bnz << (bsz - minShift)))
                              - (anz.IsZero ? BigInteger.Zero : (anz << (asz - minShift)));
                return new ExactVec3(dx, dy, dz);
            }

            static void DoubleToDyadic(double d, out BigInteger mantissa, out int shift)
            {
                if (!MathUtil.IsFinite(d))
                    throw new ArgumentException("ExactVec3 requires finite coordinates.", nameof(d));
                if (d == 0.0) {
                    mantissa = BigInteger.Zero;
                    shift = 0;
                    return;
                }
                long bits = BitConverter.DoubleToInt64Bits(d);
                bool neg = (bits >> 63) != 0;
                int exp = (int)((bits >> 52) & 0x7FFL);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                long sig;
                if (exp == 0) {
                    sig = frac;
                    shift = -1074;
                } else {
                    sig = (1L << 52) | frac;
                    shift = exp - 1075;
                }
                mantissa = neg ? new BigInteger(-sig) : new BigInteger(sig);
            }
        }

        public sealed class ExactVoronoiResult
        {
            public int Rank;
            public bool IsZeroOnly;
            public bool HasStrictInterior;
            public bool HasSubspaceRay;
            public bool HasPositiveSideRay;
            public int ExtremeRayCount;
            public bool FarkasCertified;
        }

        /// <summary>
        /// Decides with 100% exact BigInteger signs (zero tolerance) whether the 3D Voronoi cone
        /// P_v = {q in R^3 : u_i . q &lt;= 0 for all i} is {0}, has boundary rays only, or has
        /// non-empty interior. Whenever P_v = {0}, verifies an exact Farkas dual certificate
        /// proving 0 lies in the strict interior of conv{u_i}.
        /// </summary>
        public static ExactVoronoiResult ClassifyVoronoiConeExact(IReadOnlyList<ExactVec3> uList, ExactVec3 sideNormal)
        {
            var res = new ExactVoronoiResult();
            int m = uList.Count;

            // 1. Determine exact rank of {u_0, ..., u_{m-1}}.
            int rank = 0;
            ExactVec3 basis0 = default, basisCross = default;
            for (int i = 0; i < m; ++i) {
                if (uList[i].IsZero) continue;
                if (rank == 0) {
                    basis0 = uList[i];
                    rank = 1;
                } else if (rank == 1) {
                    ExactVec3 c = ExactVec3.Cross(basis0, uList[i]);
                    if (!c.IsZero) {
                        basisCross = c;
                        rank = 2;
                    }
                } else if (rank == 2) {
                    if (!ExactVec3.Dot(basisCross, uList[i]).IsZero) {
                        rank = 3;
                        break;
                    }
                }
            }
            res.Rank = rank;

            if (rank == 0) {
                // P_v = R^3.
                res.IsZeroOnly = false;
                res.HasStrictInterior = true;
                res.HasSubspaceRay = true;
                res.HasPositiveSideRay = !sideNormal.IsZero;
                return res;
            }

            if (rank == 1) {
                res.IsZeroOnly = false;
                res.HasSubspaceRay = true;
                bool hasOpposite = false;
                for (int i = 0; i < m; ++i) {
                    if (uList[i].IsZero) continue;
                    if (ExactVec3.Dot(basis0, uList[i]).Sign < 0) {
                        hasOpposite = true;
                        break;
                    }
                }
                if (hasOpposite) {
                    // P_v = {q : basis0 . q == 0} (2D plane).
                    res.HasStrictInterior = false;
                    res.HasPositiveSideRay = !ExactVec3.Cross(basis0, sideNormal).IsZero;
                } else {
                    // P_v = {q : basis0 . q <= 0} (3D half-space).
                    res.HasStrictInterior = true;
                    bool sideIsPosMultipleOfBasis0 = !sideNormal.IsZero
                        && ExactVec3.Cross(basis0, sideNormal).IsZero
                        && ExactVec3.Dot(basis0, sideNormal).Sign > 0;
                    res.HasPositiveSideRay = !sideNormal.IsZero && !sideIsPosMultipleOfBasis0;
                }
                return res;
            }

            if (rank == 2) {
                // Kernel span(basisCross) is contained in P_v. Analyze the 2D cross-section in span(u).
                res.IsZeroOnly = false;
                res.HasSubspaceRay = true;
                var inPlaneRays = new List<ExactVec3>();
                for (int i = 0; i < m; ++i) {
                    if (uList[i].IsZero) continue;
                    ExactVec3 perp = ExactVec3.Cross(basisCross, uList[i]);
                    if (perp.IsZero) continue;
                    CheckCandidateRay(perp, uList, inPlaneRays);
                    CheckCandidateRay(-perp, uList, inPlaneRays);
                }
                res.ExtremeRayCount = inPlaneRays.Count;
                if (inPlaneRays.Count > 0) {
                    ExactVec3 sum2d = new ExactVec3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero);
                    for (int a = 0; a < inPlaneRays.Count; ++a) {
                        sum2d = sum2d + inPlaneRays[a];
                        if (ExactVec3.Dot(inPlaneRays[a], sideNormal).Sign > 0)
                            res.HasPositiveSideRay = true;
                    }
                    bool strict2d = true;
                    for (int k = 0; k < m; ++k) {
                        if (uList[k].IsZero) continue;
                        if (ExactVec3.Dot(uList[k], sum2d).Sign >= 0) {
                            strict2d = false;
                            break;
                        }
                    }
                    res.HasStrictInterior = strict2d;
                }
                if (!ExactVec3.Dot(basisCross, sideNormal).IsZero)
                    res.HasPositiveSideRay = true;
                return res;
            }

            // 2. Rank = 3 => P_v is a pointed polyhedral cone in R^3.
            //    By Minkowski-Weyl, P_v != {0} iff at least one candidate ray r = +/- (u_i x u_j)
            //    satisfies u_k . r <= 0 for every k.
            var rays = new List<ExactVec3>();
            for (int i = 0; i < m; ++i) {
                for (int j = i + 1; j < m; ++j) {
                    ExactVec3 c = ExactVec3.Cross(uList[i], uList[j]);
                    if (c.IsZero) continue;
                    CheckCandidateRay(c, uList, rays);
                    CheckCandidateRay(-c, uList, rays);
                }
            }

            res.ExtremeRayCount = rays.Count;
            if (rays.Count == 0) {
                res.IsZeroOnly = true;
                res.FarkasCertified = VerifyFarkasZeroCertificate(uList);
                if (!res.FarkasCertified)
                    throw new InvalidOperationException("Internal error: ExactVoronoiCone reported P_v={0} without a Farkas dual certificate.");
                return res;
            }

            res.IsZeroOnly = false;
            ExactVec3 sum = new ExactVec3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero);
            for (int a = 0; a < rays.Count; ++a) {
                sum = sum + rays[a];
                if (ExactVec3.Dot(rays[a], sideNormal).Sign > 0)
                    res.HasPositiveSideRay = true;
            }
            bool strict = true;
            for (int k = 0; k < m; ++k) {
                if (uList[k].IsZero) continue;
                if (ExactVec3.Dot(uList[k], sum).Sign >= 0) {
                    strict = false;
                    break;
                }
            }
            res.HasStrictInterior = strict;
            return res;
        }

        static void CheckCandidateRay(ExactVec3 r, IReadOnlyList<ExactVec3> uList, List<ExactVec3> rays)
        {
            for (int k = 0; k < uList.Count; ++k) {
                if (ExactVec3.Dot(uList[k], r).Sign > 0)
                    return;
            }
            for (int a = 0; a < rays.Count; ++a) {
                if (ExactVec3.Cross(rays[a], r).IsZero && ExactVec3.Dot(rays[a], r).Sign > 0)
                    return;
            }
            rays.Add(r);
        }

        /// <summary>
        /// Verifies an exact BigInteger Farkas dual certificate that 0 is strictly inside conv{u_i}
        /// (implying u_i . q &lt;= 0 for all i =&gt; q = 0):
        /// either 4 vectors with strict same-sign Cramer weights summing to 0, or 3 coplanar vectors
        /// strictly spanning 0 in their plane together with 2 vectors strictly straddling that plane.
        /// </summary>
        static bool VerifyFarkasZeroCertificate(IReadOnlyList<ExactVec3> u)
        {
            int m = u.Count;
            // Case A: 4 vectors (a, b, c, d) with strictly positive weights w_a*u_a + w_b*u_b + w_c*u_c + w_d*u_d = 0.
            for (int a = 0; a < m; ++a) {
                for (int b = a + 1; b < m; ++b) {
                    ExactVec3 ab = ExactVec3.Cross(u[a], u[b]);
                    for (int c = b + 1; c < m; ++c) {
                        BigInteger detABC = ExactVec3.Dot(ab, u[c]);
                        if (detABC.IsZero) continue;
                        int wantSign = -detABC.Sign; // w_d = -det(a, b, c)
                        for (int d = c + 1; d < m; ++d) {
                            BigInteger wA = ExactVec3.Det(u[b], u[c], u[d]);
                            if (wA.Sign != wantSign) continue;
                            BigInteger wB = -ExactVec3.Det(u[a], u[c], u[d]);
                            if (wB.Sign != wantSign) continue;
                            BigInteger wC = ExactVec3.Det(u[a], u[b], u[d]);
                            if (wC.Sign != wantSign) continue;
                            // Exact algebraic identity check:
                            BigInteger sx = wA * u[a].X + wB * u[b].X + wC * u[c].X + (-detABC) * u[d].X;
                            BigInteger sy = wA * u[a].Y + wB * u[b].Y + wC * u[c].Y + (-detABC) * u[d].Y;
                            BigInteger sz = wA * u[a].Z + wB * u[b].Z + wC * u[c].Z + (-detABC) * u[d].Z;
                            if (sx.IsZero && sy.IsZero && sz.IsZero)
                                return true;
                        }
                    }
                }
            }
            // Case B: 3 coplanar vectors positively spanning 0 in plane N, plus vectors on both sides of N.
            for (int a = 0; a < m; ++a) {
                for (int b = a + 1; b < m; ++b) {
                    ExactVec3 N = ExactVec3.Cross(u[a], u[b]);
                    if (N.IsZero) continue;
                    bool hasPos = false, hasNeg = false;
                    for (int k = 0; k < m; ++k) {
                        int s = ExactVec3.Dot(N, u[k]).Sign;
                        if (s > 0) hasPos = true;
                        else if (s < 0) hasNeg = true;
                    }
                    if (!hasPos || !hasNeg) continue;
                    for (int c = b + 1; c < m; ++c) {
                        if (!ExactVec3.Dot(N, u[c]).IsZero) continue;
                        BigInteger sBC = ExactVec3.Dot(ExactVec3.Cross(u[b], u[c]), N);
                        BigInteger sCA = ExactVec3.Dot(ExactVec3.Cross(u[c], u[a]), N);
                        BigInteger sAB = ExactVec3.Dot(N, N); // > 0
                        if (sBC.Sign > 0 && sCA.Sign > 0 && sAB.Sign > 0)
                            return true;
                    }
                }
            }
            // Case C & D: 2 antiparallel vectors (u_a + lambda u_b = 0) spanning a line, plus remaining vectors
            // positively spanning the orthogonal 2D plane (either 3 vectors, or 2 antiparallel projected + 2 straddling).
            for (int a = 0; a < m; ++a) {
                for (int b = a + 1; b < m; ++b) {
                    if (!ExactVec3.Cross(u[a], u[b]).IsZero || ExactVec3.Dot(u[a], u[b]).Sign >= 0)
                        continue;
                    var proj = new List<ExactVec3>(m);
                    for (int k = 0; k < m; ++k) {
                        if (k == a || k == b) continue;
                        ExactVec3 pk = ExactVec3.Cross(u[a], u[k]);
                        if (!pk.IsZero) proj.Add(pk);
                    }
                    if (VerifyPositiveSpan2DInPlane(proj, u[a]))
                        return true;
                }
            }
            return false;
        }

        static bool VerifyPositiveSpan2DInPlane(IReadOnlyList<ExactVec3> p, ExactVec3 planeNormal)
        {
            int n = p.Count;
            // 2D Case 1: 3 vectors positively spanning 0 in the plane.
            for (int i = 0; i < n; ++i) {
                for (int j = i + 1; j < n; ++j) {
                    BigInteger ij = ExactVec3.Dot(ExactVec3.Cross(p[i], p[j]), planeNormal);
                    if (ij.IsZero) continue;
                    int want = ij.Sign;
                    for (int k = j + 1; k < n; ++k) {
                        BigInteger jk = ExactVec3.Dot(ExactVec3.Cross(p[j], p[k]), planeNormal);
                        BigInteger ki = ExactVec3.Dot(ExactVec3.Cross(p[k], p[i]), planeNormal);
                        if (jk.Sign == want && ki.Sign == want)
                            return true;
                    }
                }
            }
            // 2D Case 2: 2 antiparallel vectors in the plane + vectors strictly on both sides of their line.
            for (int i = 0; i < n; ++i) {
                for (int j = i + 1; j < n; ++j) {
                    if (!ExactVec3.Cross(p[i], p[j]).IsZero || ExactVec3.Dot(p[i], p[j]).Sign >= 0)
                        continue;
                    bool hasPos = false, hasNeg = false;
                    for (int k = 0; k < n; ++k) {
                        int s = ExactVec3.Dot(ExactVec3.Cross(p[i], p[k]), planeNormal).Sign;
                        if (s > 0) hasPos = true;
                        else if (s < 0) hasNeg = true;
                    }
                    if (hasPos && hasNeg)
                        return true;
                }
            }
            return false;
        }

        // =====================================================================
        // ---- Internal Work-Frame Representation (exact mirror of MeshMiteredOffset) ----

        public struct HalfEdgeInc
        {
            public int tri, u, v, opp;
        }

        public struct SimConvexEdge
        {
            public long edgeKey;
            public int otherVert;
            public int triA, triB;
            public Vector3d n1, n2; // side-signed normals at v
            public Vector3d dirFromV;
            public double lenNorm;
            public (Vector3d n, double rhs)? bevelPlane;
            public List<Vector3d> profileWorkOffsets; // exact emit_edge_wedge profile offsets (in work units)
        }

        public sealed class WorkFrameContext
        {
            public DMesh3 InputMesh;
            public MeshMiteredOffset.OffsetModes Mode;
            public double Distance;
            public double MiterLimit;
            public int ScaleExp;
            public Vector3d Origin;
            public double DWork;
            public Vector3d[] WorkVerts;
            public List<Index3i> Tris;
            public DMesh3 WorkMesh;
            public bool[] FaceValid;
            public Vector3d[] RawFaceNormal;
            public Vector3d[] FaceNormal;
            public int[] PatchId;
            public List<long> EdgeKeys;
            public Dictionary<long, List<HalfEdgeInc>> EdgeInc;
            public List<List<int>>[] VertUmbrellas;
            public Dictionary<long, int> VertTriToUmb;
            public List<(int tri, int otherVert, int oppVert)>[] VertBoundaryEdges;
            public bool[] HasNonManifoldEdge;
            public List<SimConvexEdge>[] VertPosConvex;
            public List<SimConvexEdge>[] VertNegConvex;
            public List<(long key, int other, int triA, int triB)>[] VertPosReflex;
            public List<(long key, int other, int triA, int triB)>[] VertNegReflex;
            public bool DoPos, DoNeg;
        }

        public static WorkFrameContext BuildWorkFrame(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double distance, double miterLimit)
        {
            var ctx = new WorkFrameContext {
                InputMesh = mesh,
                Mode = mode,
                Distance = distance,
                MiterLimit = miterLimit,
                DoPos = mode == MeshMiteredOffset.OffsetModes.Outward || mode == MeshMiteredOffset.OffsetModes.DoubleSided,
                DoNeg = mode == MeshMiteredOffset.OffsetModes.Inward || mode == MeshMiteredOffset.OffsetModes.DoubleSided
            };

            var posToIdx = new Dictionary<Vector3d, int>();
            var vertsOrig = new List<Vector3d>(mesh.VertexCount);
            var tris = new List<Index3i>(mesh.TriangleCount);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (!IsFiniteVec(a) || !IsFiniteVec(b) || !IsFiniteVec(c)) continue;
                int ia = MapVertPos(a, posToIdx, vertsOrig, ref box);
                int ib = MapVertPos(b, posToIdx, vertsOrig, ref box);
                int ic = MapVertPos(c, posToIdx, vertsOrig, ref box);
                if (ia == ib || ib == ic || ic == ia) continue;
                tris.Add(new Index3i(ia, ib, ic));
            }

            double extent = Math.Max(box.Width, Math.Max(box.Height, box.Depth));
            int scaleExp = Pow2Exp(extent);
            Vector3d origin = new Vector3d(
                MeshMiteredOffset.ExactOriginAxis(vertsOrig, 0, box.Min.x, box.Max.x),
                MeshMiteredOffset.ExactOriginAxis(vertsOrig, 1, box.Min.y, box.Max.y),
                MeshMiteredOffset.ExactOriginAxis(vertsOrig, 2, box.Min.z, box.Max.z));
            double dWork = ExactPoint3.ScaleB(distance, -scaleExp);

            int nv = vertsOrig.Count;
            int nt = tris.Count;
            var workVerts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i)
                workVerts[i] = ScaleVec(vertsOrig[i] - origin, -scaleExp);

            var workMesh = new DMesh3();
            for (int i = 0; i < nv; ++i) workMesh.AppendVertex(workVerts[i]);
            for (int t = 0; t < nt; ++t) workMesh.AppendTriangle(tris[t].a, tris[t].b, tris[t].c);

            var faceValid = new bool[nt];
            var rawFaceNormal = new Vector3d[nt];
            var faceNormal = new Vector3d[nt];
            for (int t = 0; t < nt; ++t) {
                Index3i f = tris[t];
                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                Vector3d e1 = b - a, e2 = c - a, e3 = c - b;
                double maxEdgeComp = Math.Max(MaxAbs(e1), Math.Max(MaxAbs(e2), MaxAbs(e3)));
                if (!(maxEdgeComp > 0)) continue;
                int eExp = Pow2Exp(maxEdgeComp);
                Vector3d se1 = ScaleVec(e1, -eExp), se2 = ScaleVec(e2, -eExp), se3 = ScaleVec(e3, -eExp);
                double maxEdgeSq = Math.Max(se1.LengthSquared, Math.Max(se2.LengthSquared, se3.LengthSquared));
                Vector3d n = se1.Cross(se2);
                double len = n.Length;
                if (!MathUtil.IsFinite(len) || !(len > 1e-12 * maxEdgeSq)) continue;
                Vector3d unitN = n / len;
                Vector3d off = dWork * unitN;
                if (ctx.DoPos && ExactPredicates.Orient3d(a, b, c, a + off) <= 0) continue;
                if (ctx.DoNeg && ExactPredicates.Orient3d(a - off, b - off, c - off, a) <= 0) continue;
                faceNormal[t] = unitN;
                rawFaceNormal[t] = unitN;
                faceValid[t] = true;
            }

            if (mode == MeshMiteredOffset.OffsetModes.DoubleSided) {
                OrientManifoldComponents(tris, faceValid, faceNormal);
                Array.Copy(faceNormal, rawFaceNormal, nt);
            }

            var edgeInc = new Dictionary<long, List<HalfEdgeInc>>(PairKeys.Comparer);
            var vertTris = new List<int>[nv];
            for (int i = 0; i < nv; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
                AddEdgeInc(edgeInc, f.a, f.b, f.c, t);
                AddEdgeInc(edgeInc, f.b, f.c, f.a, t);
                AddEdgeInc(edgeInc, f.c, f.a, f.b, t);
            }
            var edgeKeys = new List<long>(edgeInc.Keys);
            edgeKeys.Sort();

            var patchId = CanonicalizeCoplanarNormals(nt, workVerts, tris, faceValid, faceNormal, edgeKeys, edgeInc);

            var vertTriAdj = new Dictionary<long, List<int>>(PairKeys.Comparer);
            var vertBoundaryEdges = mode == MeshMiteredOffset.OffsetModes.DoubleSided
                ? new List<(int tri, int otherVert, int oppVert)>[nv]
                : null;
            var hasNonManifoldEdge = new bool[nv];

            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count == 1 && vertBoundaryEdges != null) {
                    var e = inc[0];
                    AddBoundaryEdge(vertBoundaryEdges, e.u, e.tri, e.v, e.opp);
                    AddBoundaryEdge(vertBoundaryEdges, e.v, e.tri, e.u, e.opp);
                } else if (inc.Count == 2) {
                    var e0 = inc[0];
                    var e1 = inc[1];
                    if (e0.u == e1.v && e0.v == e1.u) {
                        LinkUmbrellaTris(vertTriAdj, e0.u, e0.tri, e1.tri);
                        LinkUmbrellaTris(vertTriAdj, e0.v, e0.tri, e1.tri);
                    } else {
                        hasNonManifoldEdge[e0.u] = true;
                        hasNonManifoldEdge[e0.v] = true;
                    }
                } else if (inc.Count > 2) {
                    hasNonManifoldEdge[inc[0].u] = true;
                    hasNonManifoldEdge[inc[0].v] = true;
                }
            }

            var vertUmbrellas = new List<List<int>>[nv];
            var vertTriToUmb = new Dictionary<long, int>(PairKeys.Comparer);
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                var umbs = PartitionVertexUmbrellas(v, vertTris[v], vertTriAdj);
                vertUmbrellas[v] = umbs;
                for (int ui = 0; ui < umbs.Count; ++ui) {
                    var umb = umbs[ui];
                    for (int j = 0; j < umb.Count; ++j)
                        vertTriToUmb[VtKey(v, umb[j])] = ui;
                }
            }

            ctx.ScaleExp = scaleExp;
            ctx.Origin = origin;
            ctx.DWork = dWork;
            ctx.WorkVerts = workVerts;
            ctx.Tris = tris;
            ctx.WorkMesh = workMesh;
            ctx.FaceValid = faceValid;
            ctx.RawFaceNormal = rawFaceNormal;
            ctx.FaceNormal = faceNormal;
            ctx.PatchId = patchId;
            ctx.EdgeKeys = edgeKeys;
            ctx.EdgeInc = edgeInc;
            ctx.VertUmbrellas = vertUmbrellas;
            ctx.VertTriToUmb = vertTriToUmb;
            ctx.VertBoundaryEdges = vertBoundaryEdges;
            ctx.HasNonManifoldEdge = hasNonManifoldEdge;
            ctx.VertPosConvex = ctx.DoPos ? new List<SimConvexEdge>[nv] : null;
            ctx.VertNegConvex = ctx.DoNeg ? new List<SimConvexEdge>[nv] : null;
            ctx.VertPosReflex = ctx.DoPos ? new List<(long, int, int, int)>[nv] : null;
            ctx.VertNegReflex = ctx.DoNeg ? new List<(long, int, int, int)>[nv] : null;
            return ctx;
        }

        // Exact mirror of emit_edge_wedge profile calculation (same function, same normal order as MeshMiteredOffset.cs:2788-2858).
        static bool ComputeExactEdgeWedgeProfile(Vector3d pa, Vector3d pb, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit,
            out List<Vector3d> profile, out (Vector3d n, double rhs)? bevelPlane)
        {
            bevelPlane = null;
            profile = new List<Vector3d>(5) { Vector3d.Zero, d * n1 };

            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            if (sumLen > 1e-12) {
                Vector3d u = sum / sumLen;
                bool swapped = n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z)));
                Vector3d m1 = swapped ? n2 : n1;
                double cosAlpha = MathUtil.Clamp(u.Dot(m1), 1e-15, 1.0);
                double miterRatio = 1.0 / cosAlpha;
                if (miterRatio <= miterLimit) {
                    profile.Add((d * miterRatio) * u);
                } else {
                    double sinAlpha = Math.Sqrt(Math.Max(0.0, 1.0 - cosAlpha * cosAlpha));
                    Vector3d w = m1 - cosAlpha * u;
                    double wLen = w.Length;
                    double s = sinAlpha > 1e-12 ? (1.0 - miterLimit * cosAlpha) / sinAlpha : 0.0;
                    if (sinAlpha > 1e-12 && wLen > 1e-12 && s > Math.Min(1e-7 * miterLimit, 1e-6)) {
                        w /= wLen;
                        Vector3d bSmall = d * (miterLimit * u + s * w);
                        Vector3d bLarge = d * (miterLimit * u - s * w);
                        Vector3d b1 = swapped ? bLarge : bSmall;
                        Vector3d b2 = swapped ? bSmall : bLarge;
                        Vector3d a0Chk = pa + profile[0], b0Chk = pb + profile[0];
                        int s0 = ExactPredicates.Orient3d(a0Chk, pa + profile[1], pa + b1, b0Chk);
                        int s1 = ExactPredicates.Orient3d(a0Chk, pa + b1, pa + b2, b0Chk);
                        int s2 = ExactPredicates.Orient3d(a0Chk, pa + b2, pa + d * n2, b0Chk);
                        int s0b = ExactPredicates.Orient3d(b0Chk, pb + b1, pb + profile[1], a0Chk);
                        int s1b = ExactPredicates.Orient3d(b0Chk, pb + b2, pb + b1, a0Chk);
                        int s2b = ExactPredicates.Orient3d(b0Chk, pb + d * n2, pb + b2, a0Chk);
                        bevelPlane = (u, miterLimit * d);
                        if (s0 != 0 && s1 == s0 && s2 == s0 && s0b == s0 && s1b == s0 && s2b == s0) {
                            profile.Add(b1);
                            profile.Add(b2);
                        } else {
                            profile.Add((d * miterLimit) * u);
                        }
                    } else {
                        bevelPlane = (u, miterLimit * d);
                        profile.Add((d * miterLimit) * u);
                    }
                }
            } else {
                if (!SafeNormalize(pb - pa, out Vector3d edgeUnit, out _))
                    return false;
                Vector3d outDir = (n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z))) ? n2 : n1).Cross(edgeUnit);
                double oLen = outDir.Length;
                if (!(oLen > 1e-12))
                    return false;
                Vector3d u = outDir / oLen;
                if (u.Dot(pc0 - pa) > 0)
                    u = -u;
                Vector3d b1 = d * (n1 + miterLimit * u);
                Vector3d b2 = d * (n2 + miterLimit * u);
                bevelPlane = (u, miterLimit * d);
                profile.Add(b1);
                profile.Add(b2);
            }
            profile.Add(d * n2);

            int k = profile.Count;
            Vector3d a0 = pa + profile[0], b0 = pb + profile[0];
            int firstSign = ExactPredicates.Orient3d(a0, pa + profile[1], pa + profile[2], b0);
            if (firstSign == 0 || ExactPredicates.Orient3d(b0, pb + profile[2], pb + profile[1], a0) != firstSign)
                return false;
            for (int i = 2; i < k - 1; ++i) {
                if (ExactPredicates.Orient3d(a0, pa + profile[i], pa + profile[i + 1], b0) != firstSign
                    || ExactPredicates.Orient3d(b0, pb + profile[i + 1], pb + profile[i], a0) != firstSign)
                    return false;
            }
            return true;
        }

        // =====================================================================
        public static int LexCompareVec(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }

        // =====================================================================
        // 7. Edge Wedge Emission & Corner Classification Helpers
        // =====================================================================

        public static void PopulateEdgeClassifications(
            WorkFrameContext ctx, DMesh3 dst, List<byte> dstKinds, out int wedgePolys, ref bool nonPos)
        {
            wedgePolys = 0;
            bool emitWedges = dst != null;
            var scratch = emitWedges ? null : new DMesh3();
            bool dummyNonPos = false;
            int nv = ctx.WorkVerts.Length;

            foreach (long key in ctx.EdgeKeys) {
                var inc = ctx.EdgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0];
                var e1 = inc[1];
                if (e0.u != e1.v || e0.v != e1.u) continue;
                if (ctx.PatchId[e0.tri] == ctx.PatchId[e1.tri]) continue;

                Vector3d n0 = ctx.FaceNormal[e0.tri];
                Vector3d n1 = ctx.FaceNormal[e1.tri];
                Vector3d pa = ctx.WorkVerts[e0.u];
                Vector3d pb = ctx.WorkVerts[e0.v];
                Vector3d pc0 = ctx.WorkVerts[e0.opp];
                Vector3d pc1 = ctx.WorkVerts[e1.opp];
                Vector3d edgeVec = pb - pa;
                double edgeLen = edgeVec.Length;
                if (!(edgeLen > 0)) continue;
                Vector3d edgeDir = edgeVec / edgeLen;

                int orient = ExactPredicates.Orient3d(pa, pb, pc0, pc1);
                if (orient == 0) {
                    if (n0.Dot(n1) < -0.5) {
                        if (ctx.DoPos) {
                            bool ok = ComputeExactEdgeWedgeProfile(pa, pb, pc0, n0, n1, ctx.DWork, ctx.MiterLimit,
                                out var profile, out var bevel);
                            bool emitted = emitWedges
                                ? MeshMiteredOffset.emit_edge_wedge(dst, pa, pb, e0.u, e0.v, pc0, n0, n1,
                                    ctx.DWork, ctx.MiterLimit, isNegSide: false, e0.tri, e1.tri,
                                    ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref nonPos)
                                : MeshMiteredOffset.emit_edge_wedge(scratch, pa, pb, e0.u, e0.v, pc0, n0, n1,
                                    ctx.DWork, ctx.MiterLimit, isNegSide: false, e0.tri, e1.tri,
                                    ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref dummyNonPos);
                            if (emitted) {
                                if (emitWedges) wedgePolys++;
                                RecordSimConvex(ctx.VertPosConvex, e0.u, e0.v, key, e0.tri, e1.tri, n0, n1, edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                                RecordSimConvex(ctx.VertPosConvex, e0.v, e0.u, key, e0.tri, e1.tri, n0, n1, -edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                            }
                        } else if (ctx.DoNeg) {
                            bool ok = ComputeExactEdgeWedgeProfile(pb, pa, pc0, -n0, -n1, ctx.DWork, ctx.MiterLimit,
                                out var profile, out var bevel);
                            bool emitted = emitWedges
                                ? MeshMiteredOffset.emit_edge_wedge(dst, pb, pa, e0.v, e0.u, pc0, -n0, -n1,
                                    ctx.DWork, ctx.MiterLimit, isNegSide: true, e0.tri, e1.tri,
                                    ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref nonPos)
                                : MeshMiteredOffset.emit_edge_wedge(scratch, pb, pa, e0.v, e0.u, pc0, -n0, -n1,
                                    ctx.DWork, ctx.MiterLimit, isNegSide: true, e0.tri, e1.tri,
                                    ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref dummyNonPos);
                            if (emitted) {
                                if (emitWedges) wedgePolys++;
                                RecordSimConvex(ctx.VertNegConvex, e0.u, e0.v, key, e0.tri, e1.tri, -n0, -n1, edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                                RecordSimConvex(ctx.VertNegConvex, e0.v, e0.u, key, e0.tri, e1.tri, -n0, -n1, -edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                            }
                        }
                    }
                    continue;
                }

                if (orient < 0) {
                    if (ctx.DoPos) {
                        bool ok = ComputeExactEdgeWedgeProfile(pa, pb, pc0, n0, n1, ctx.DWork, ctx.MiterLimit,
                            out var profile, out var bevel);
                        bool emitted = emitWedges
                            ? MeshMiteredOffset.emit_edge_wedge(dst, pa, pb, e0.u, e0.v, pc0, n0, n1,
                                ctx.DWork, ctx.MiterLimit, isNegSide: false, e0.tri, e1.tri,
                                ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref nonPos)
                            : MeshMiteredOffset.emit_edge_wedge(scratch, pa, pb, e0.u, e0.v, pc0, n0, n1,
                                ctx.DWork, ctx.MiterLimit, isNegSide: false, e0.tri, e1.tri,
                                ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref dummyNonPos);
                        if (emitted) {
                            if (emitWedges) wedgePolys++;
                            RecordSimConvex(ctx.VertPosConvex, e0.u, e0.v, key, e0.tri, e1.tri, n0, n1, edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                            RecordSimConvex(ctx.VertPosConvex, e0.v, e0.u, key, e0.tri, e1.tri, n0, n1, -edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                        }
                    }
                    if (ctx.DoNeg) {
                        RecordSimReflex(ctx.VertNegReflex, e0.u, e0.v, key, e0.tri, e1.tri);
                        RecordSimReflex(ctx.VertNegReflex, e0.v, e0.u, key, e0.tri, e1.tri);
                    }
                } else {
                    if (ctx.DoNeg) {
                        bool ok = ComputeExactEdgeWedgeProfile(pb, pa, pc0, -n0, -n1, ctx.DWork, ctx.MiterLimit,
                            out var profile, out var bevel);
                        bool emitted = emitWedges
                            ? MeshMiteredOffset.emit_edge_wedge(dst, pb, pa, e0.v, e0.u, pc0, -n0, -n1,
                                ctx.DWork, ctx.MiterLimit, isNegSide: true, e0.tri, e1.tri,
                                ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref nonPos)
                            : MeshMiteredOffset.emit_edge_wedge(scratch, pb, pa, e0.v, e0.u, pc0, -n0, -n1,
                                ctx.DWork, ctx.MiterLimit, isNegSide: true, e0.tri, e1.tri,
                                ctx.VertUmbrellas, ctx.VertTriToUmb, ctx.FaceNormal, out bevel, ref dummyNonPos);
                        if (emitted) {
                            if (emitWedges) wedgePolys++;
                            RecordSimConvex(ctx.VertNegConvex, e0.u, e0.v, key, e0.tri, e1.tri, -n0, -n1, edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                            RecordSimConvex(ctx.VertNegConvex, e0.v, e0.u, key, e0.tri, e1.tri, -n0, -n1, -edgeDir, edgeLen / ctx.DWork, bevel, ok ? profile : null);
                        }
                    }
                    if (ctx.DoPos) {
                        RecordSimReflex(ctx.VertPosReflex, e0.u, e0.v, key, e0.tri, e1.tri);
                        RecordSimReflex(ctx.VertPosReflex, e0.v, e0.u, key, e0.tri, e1.tri);
                    }
                }
            }
        }

        static void RecordSimConvex(List<SimConvexEdge>[] arr, int v, int other, long key, int triA, int triB,
            Vector3d n1, Vector3d n2, Vector3d dirFromV, double lenNorm, (Vector3d n, double rhs)? bevel, List<Vector3d> profile)
        {
            if (arr[v] == null) arr[v] = new List<SimConvexEdge>(4);
            arr[v].Add(new SimConvexEdge {
                edgeKey = key,
                otherVert = other,
                triA = triA,
                triB = triB,
                n1 = n1,
                n2 = n2,
                dirFromV = dirFromV,
                lenNorm = lenNorm,
                bevelPlane = bevel,
                profileWorkOffsets = profile
            });
        }

        static void RecordSimReflex(List<(long key, int other, int triA, int triB)>[] arr,
            int v, int other, long key, int triA, int triB)
        {
            if (arr[v] == null) arr[v] = new List<(long, int, int, int)>(4);
            arr[v].Add((key, other, triA, triB));
        }

        public static int CollectUmbrellaConvexEdges(List<SimConvexEdge> list, HashSet<int> umbSet, out List<(Vector3d n, double rhs)> extraPlanes)
        {
            extraPlanes = null;
            if (list == null) return 0;
            int count = 0;
            for (int i = 0; i < list.Count; ++i) {
                var e = list[i];
                if (!umbSet.Contains(e.triA) && !umbSet.Contains(e.triB)) continue;
                count++;
                if (e.bevelPlane.HasValue) {
                    if (extraPlanes == null) extraPlanes = new List<(Vector3d, double)>(2);
                    extraPlanes.Add(e.bevelPlane.Value);
                }
            }
            return count;
        }

        public static OffsetCornerClass ClassifyCornerForSpike(
            WorkFrameContext ctx, int v, List<int> umbrella, HashSet<int> umbSet, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            out bool legacyEmitted, out Vector3d nAvgOut)
        {
            legacyEmitted = false;
            nAvgOut = Vector3d.Zero;
            double d = ctx.DWork;
            double miterLimit = ctx.MiterLimit;
            Vector3d vPos = ctx.WorkVerts[v];

            var normals = new List<Vector3d>(umbrella.Count);
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            Vector3d normalSum = Vector3d.Zero;
            for (int i = 0; i < umbrella.Count; ++i) {
                Vector3d n = side * ctx.FaceNormal[umbrella[i]];
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j)
                    if (normals[j].Dot(n) > CoplanarDotThreshold) { dup = true; break; }
                if (!dup) { normals.Add(n); planes.Add((n, 1.0)); normalSum += n; }
            }
            if (normals.Count < 3) return OffsetCornerClass.Other;

            var edgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(umbrella.Count + 2);
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = ctx.Tris[umbrella[i]];
                AddUniqueEdgePlane(edgePlanes, vPos, f.a == v ? ctx.WorkVerts[f.b] : ctx.WorkVerts[f.a], d, 0.02);
                AddUniqueEdgePlane(edgePlanes, vPos, f.c == v ? ctx.WorkVerts[f.b] : ctx.WorkVerts[f.c], d, 0.02);
            }

            bool hasBackStop = TryStrictConeAxis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < edgePlanes.Count; ++i) negEdgeSum -= edgePlanes[i].dir;
                hasBackStop = TryStrictConeAxis(normals, negEdgeSum, out nAvg);
            }
            if (!hasBackStop) {
                var dualCone = MeshMiteredOffset.ConvexPolyhedron.CreateBox(1.0);
                bool feasible = true;
                for (int i = 0; i < normals.Count; ++i)
                    if (!dualCone.Clip(-normals[i], 0.0, 1e-12)) { feasible = false; break; }
                if (feasible) {
                    var coneUsed = dualCone.CollectUsedVertexIndices();
                    Vector3d centroid = Vector3d.Zero;
                    for (int i = 0; i < coneUsed.Count; ++i) centroid += dualCone.Verts[coneUsed[i]];
                    hasBackStop = TryStrictConeAxis(normals, centroid, out nAvg);
                }
            }
            nAvgOut = nAvg;

            if (extraPlanes != null) {
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    double normRhs = double.IsNaN(extraPlanes[i].rhs) ? 1.0 : extraPlanes[i].rhs / d;
                    AddUniquePlaneNorm(planes, extraPlanes[i].n, normRhs);
                }
            }

            bool isRim = false;
            List<Vector3d> rimPlanes = null;
            if (bndAtV != null) {
                for (int i = 0; i < bndAtV.Count; ++i) {
                    var be = bndAtV[i];
                    if (!umbSet.Contains(be.tri)) continue;
                    isRim = true;
                    if (!SafeNormalize(ctx.WorkVerts[be.otherVert] - vPos, out Vector3d edgeUnit, out _)) continue;
                    Vector3d nFace = side * ctx.FaceNormal[be.tri];
                    if (!SafeNormalize(nFace.Cross(edgeUnit), out Vector3d rimOut, out _)) continue;
                    if (rimOut.Dot(ctx.WorkVerts[be.oppVert] - vPos) > 0) rimOut = -rimOut;
                    if (RimCutsUmbrella(rimOut, v, vPos, umbrella, ctx.WorkVerts, ctx.Tris)) continue;
                    if (rimPlanes == null) rimPlanes = new List<Vector3d>(2);
                    bool dup = false;
                    for (int j = 0; j < rimPlanes.Count; ++j)
                        if (rimPlanes[j].Dot(rimOut) > CoplanarDotThreshold) { dup = true; break; }
                    if (!dup) rimPlanes.Add(rimOut);
                }
            }

            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(B);
            for (int i = 0; i < planes.Count; ++i)
                if (!poly.Clip(planes[i].n, planes[i].rhs, clipEps)) return OffsetCornerClass.Other;
            if (hasBackStop) {
                double backStopRhs = 0.01;
                for (int i = 0; i < edgePlanes.Count; ++i)
                    backStopRhs = Math.Min(backStopRhs, 0.25 * edgePlanes[i].maxLenNorm);
                if (!poly.Clip(-nAvg, backStopRhs, clipEps)) return OffsetCornerClass.Other;
            }
            if (rimPlanes != null) {
                for (int i = 0; i < rimPlanes.Count; ++i)
                    if (!poly.Clip(rimPlanes[i], 0.0, clipEps)) return OffsetCornerClass.Other;
            }

            bool appliedBevelCap = false;
            var outerApices = new List<Vector3d>(8);
            if (hasBackStop) {
                var preUsed = poly.CollectUsedVertexIndices();
                bool exceedsAlongAxis = false;
                for (int i = 0; i < preUsed.Count; ++i) {
                    if (nAvg.Dot(poly.Verts[preUsed[i]]) > miterLimit * (1.0 + 1e-5)) {
                        exceedsAlongAxis = true;
                        break;
                    }
                }
                if (exceedsAlongAxis) {
                    if (!poly.Clip(nAvg, miterLimit, clipEps)) return OffsetCornerClass.Other;
                    AddUniquePlaneNorm(planes, nAvg, miterLimit);
                    appliedBevelCap = true;
                    preUsed = poly.CollectUsedVertexIndices();
                } else {
                    double clampThresh = miterLimit * (1.0 + 1e-5);
                    var clipDirs = new List<Vector3d>(4);
                    for (int i = 0; i < preUsed.Count; ++i) {
                        Vector3d p = poly.Verts[preUsed[i]];
                        if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) continue;
                        if (!IsTrueOuterApex(normals, planes, p)) continue;
                        double plen = p.Length;
                        if (plen > clampThresh) AddUniqueDir(clipDirs, p / plen);
                    }
                    if (clipDirs.Count > 0) {
                        for (int i = 0; i < clipDirs.Count; ++i) {
                            if (!poly.Clip(clipDirs[i], miterLimit, clipEps)) return OffsetCornerClass.Other;
                            AddUniquePlaneNorm(planes, clipDirs[i], miterLimit);
                        }
                        appliedBevelCap = true;
                        preUsed = poly.CollectUsedVertexIndices();
                    }
                }
                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) continue;
                    if (!IsTrueOuterApex(normals, planes, p)) continue;
                    outerApices.Add(p);
                    for (int e = 0; e < edgePlanes.Count; ++e) {
                        double proj = edgePlanes[e].dir.Dot(p);
                        if (proj > edgePlanes[e].rhs) {
                            double relaxed = Math.Min(edgePlanes[e].maxLenNorm, proj + 0.02);
                            if (relaxed > edgePlanes[e].rhs)
                                edgePlanes[e] = (edgePlanes[e].dir, relaxed, edgePlanes[e].maxLenNorm);
                        }
                    }
                }
            }

            for (int i = 0; i < edgePlanes.Count; ++i)
                if (!poly.Clip(edgePlanes[i].dir, edgePlanes[i].rhs, clipEps)) return OffsetCornerClass.Other;
            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4) return OffsetCornerClass.Other;
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit) return OffsetCornerClass.Other;
            }
            if (!appliedBevelCap) {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh) AddUniqueDir(clipDirs, p / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i)
                    if (!poly.Clip(clipDirs[i], miterLimit, clipEps)) return OffsetCornerClass.Other;
            }
            if (!HasPositiveClosedVolume(poly, 1e-12)) return OffsetCornerClass.Other;
            legacyEmitted = true;

            if (isRim) return OffsetCornerClass.Rim;
            if (ctx.VertUmbrellas[v].Count > 1 || ctx.HasNonManifoldEdge[v] || !hasBackStop) return OffsetCornerClass.Other;

            var convAtV = side > 0 ? ctx.VertPosConvex[v] : ctx.VertNegConvex[v];
            var reflAtV = side > 0 ? ctx.VertPosReflex[v] : ctx.VertNegReflex[v];
            int reflCount = 0;
            if (reflAtV != null) {
                for (int i = 0; i < reflAtV.Count; ++i)
                    if (umbSet.Contains(reflAtV[i].triA) && umbSet.Contains(reflAtV[i].triB)) reflCount++;
            }

            bool hasSaddleBulge = false;
            bool bevelCut = false;
            if (convAtV != null) {
                for (int i = 0; i < convAtV.Count; ++i) {
                    var ce = convAtV[i];
                    if (!umbSet.Contains(ce.triA) || !umbSet.Contains(ce.triB)) continue;
                    for (int a = 0; a < outerApices.Count; ++a)
                        if (ce.dirFromV.Dot(outerApices[a]) > 1e-6) { hasSaddleBulge = true; break; }
                    if (ce.profileWorkOffsets != null) {
                        for (int p = 1; p < ce.profileWorkOffsets.Count; ++p) {
                            Vector3d pn = ce.profileWorkOffsets[p] / d;
                            for (int pi = 0; pi < planes.Count; ++pi)
                                if (planes[pi].n.Dot(pn) > planes[pi].rhs + 1e-6) { bevelCut = true; break; }
                        }
                    }
                }
            }

            if (reflCount == 0) {
                return (hasSaddleBulge || bevelCut) ? OffsetCornerClass.Tier1Blocked : OffsetCornerClass.Tier1;
            }
            return hasSaddleBulge ? OffsetCornerClass.Saddle : OffsetCornerClass.MixedConvexLike;
        }

        static bool HasPositiveClosedVolume(MeshMiteredOffset.ConvexPolyhedron poly, double minVol6)
        {
            if (poly.Faces.Count < 4) return false;
            var edgeBalance = new Dictionary<long, int>(poly.Faces.Count * 4, PairKeys.Comparer);
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                for (int i = 0; i < face.Count; ++i) {
                    int a = face[i], b = face[(i + 1) % face.Count];
                    long key = EdgeKey(a, b);
                    edgeBalance.TryGetValue(key, out int bal);
                    edgeBalance[key] = bal + (a < b ? 1 : -1);
                }
            }
            foreach (var kv in edgeBalance)
                if (kv.Value != 0) return false;
            double vol6 = 0;
            Vector3d anchor = poly.Verts[poly.Faces[0][0]];
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                Vector3d a = poly.Verts[face[0]] - anchor;
                for (int i = 1; i < face.Count - 1; ++i)
                    vol6 += a.Cross(poly.Verts[face[i]] - anchor).Dot(poly.Verts[face[i + 1]] - anchor);
            }
            return vol6 > minVol6;
        }

        // =====================================================================
        // 8. Low-Level Geometry & Poly3 Utilities
        // =====================================================================

        static int MapVertPos(Vector3d p, Dictionary<Vector3d, int> map, List<Vector3d> verts, ref AxisAlignedBox3d box)
        {
            Vector3d key = new Vector3d(p.x == 0.0 ? 0.0 : p.x, p.y == 0.0 ? 0.0 : p.y, p.z == 0.0 ? 0.0 : p.z);
            if (map.TryGetValue(key, out int idx)) return idx;
            idx = verts.Count;
            verts.Add(key);
            map[key] = idx;
            box.Contain(key);
            return idx;
        }

        static void AddEdgeInc(Dictionary<long, List<HalfEdgeInc>> map, int u, int v, int opp, int tri)
        {
            long key = EdgeKey(u, v);
            if (!map.TryGetValue(key, out var list)) { list = new List<HalfEdgeInc>(2); map[key] = list; }
            list.Add(new HalfEdgeInc { tri = tri, u = u, v = v, opp = opp });
        }

        static void AddBoundaryEdge(List<(int tri, int otherVert, int oppVert)>[] perVert, int v, int tri, int otherVert, int oppVert)
        {
            if (perVert[v] == null) perVert[v] = new List<(int, int, int)>(2);
            perVert[v].Add((tri, otherVert, oppVert));
        }

        static void LinkUmbrellaTris(Dictionary<long, List<int>> vertTriAdj, int v, int t0, int t1)
        {
            long k0 = VtKey(v, t0);
            if (!vertTriAdj.TryGetValue(k0, out var l0)) { l0 = new List<int>(2); vertTriAdj[k0] = l0; }
            if (!l0.Contains(t1)) l0.Add(t1);
            long k1 = VtKey(v, t1);
            if (!vertTriAdj.TryGetValue(k1, out var l1)) { l1 = new List<int>(2); vertTriAdj[k1] = l1; }
            if (!l1.Contains(t0)) l1.Add(t0);
        }

        static List<List<int>> PartitionVertexUmbrellas(int v, List<int> incTris, Dictionary<long, List<int>> vertTriAdj)
        {
            var result = new List<List<int>>(1);
            var visited = new HashSet<int>();
            var queue = new Queue<int>();
            for (int i = 0; i < incTris.Count; ++i) {
                int seed = incTris[i];
                if (!visited.Add(seed)) continue;
                var comp = new List<int>();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    if (vertTriAdj.TryGetValue(VtKey(v, cur), out var nbrs))
                        for (int j = 0; j < nbrs.Count; ++j)
                            if (visited.Add(nbrs[j])) queue.Enqueue(nbrs[j]);
                }
                comp.Sort();
                result.Add(comp);
            }
            return result;
        }

        static void OrientManifoldComponents(List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal)
        {
            int nt = tris.Count;
            var edgeInc = new Dictionary<long, List<(int tri, int u, int v)>>(nt * 2, PairKeys.Comparer);
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                AddOrientEdge(edgeInc, f.a, f.b, t);
                AddOrientEdge(edgeInc, f.b, f.c, t);
                AddOrientEdge(edgeInc, f.c, f.a, t);
            }
            var adj = new List<(int nb, bool sameDir)>[nt];
            for (int t = 0; t < nt; ++t) adj[t] = new List<(int, bool)>(3);
            var keys = new List<long>(edgeInc.Keys);
            keys.Sort();
            foreach (long key in keys) {
                var list = edgeInc[key];
                if (list.Count != 2) continue;
                var a = list[0]; var b = list[1];
                bool sameDir = a.u == b.u && a.v == b.v;
                adj[a.tri].Add((b.tri, sameDir));
                adj[b.tri].Add((a.tri, sameDir));
            }
            var visited = new bool[nt];
            var queue = new Queue<int>();
            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || visited[seed]) continue;
                visited[seed] = true;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    var nbrs = adj[cur];
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i].nb;
                        if (visited[nb]) continue;
                        visited[nb] = true;
                        if (nbrs[i].sameDir) {
                            Index3i f = tris[nb];
                            tris[nb] = new Index3i(f.a, f.c, f.b);
                            faceNormal[nb] = -faceNormal[nb];
                        }
                        queue.Enqueue(nb);
                    }
                }
            }
        }

        static void AddOrientEdge(Dictionary<long, List<(int tri, int u, int v)>> map, int u, int v, int tri)
        {
            long key = EdgeKey(u, v);
            if (!map.TryGetValue(key, out var list)) { list = new List<(int, int, int)>(2); map[key] = list; }
            list.Add((tri, u, v));
        }

        static int[] CanonicalizeCoplanarNormals(int nt, Vector3d[] workVerts, List<Index3i> tris,
            bool[] faceValid, Vector3d[] faceNormal, List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc)
        {
            var adj = new List<int>[nt];
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2) continue;
                var e0 = inc[0]; var e1 = inc[1];
                if (e0.u != e1.v || e0.v != e1.u) continue;
                if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) > CoplanarDotThreshold) {
                    if (adj[e0.tri] == null) adj[e0.tri] = new List<int>(3);
                    if (adj[e1.tri] == null) adj[e1.tri] = new List<int>(3);
                    adj[e0.tri].Add(e1.tri);
                    adj[e1.tri].Add(e0.tri);
                }
            }
            var patchId = new int[nt];
            for (int t = 0; t < nt; ++t) patchId[t] = -1;
            int nextPatch = 0;
            var queue = new Queue<int>();
            var comp = new List<int>(16);
            for (int seed = 0; seed < nt; ++seed) {
                if (!faceValid[seed] || patchId[seed] >= 0) continue;
                int pid = nextPatch++;
                comp.Clear();
                patchId[seed] = pid;
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    var nbrs = adj[cur];
                    if (nbrs == null) continue;
                    for (int i = 0; i < nbrs.Count; ++i) {
                        int nb = nbrs[i];
                        if (patchId[nb] >= 0) continue;
                        patchId[nb] = pid;
                        queue.Enqueue(nb);
                    }
                }
                if (comp.Count <= 1) continue;
                double bestAreaSq = -1.0;
                int bestTri = comp[0];
                for (int i = 0; i < comp.Count; ++i) {
                    int tid = comp[i];
                    Index3i f = tris[tid];
                    Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                    double areaSq = (b - a).Cross(c - a).LengthSquared;
                    if (areaSq > bestAreaSq) { bestAreaSq = areaSq; bestTri = tid; }
                }
                Vector3d repN = faceNormal[bestTri];
                for (int i = 0; i < comp.Count; ++i)
                    faceNormal[comp[i]] = repN;
            }
            return patchId;
        }

        public static void AddUniqueEdgePlane(List<(Vector3d dir, double rhs, double maxLenNorm)> list,
            Vector3d vPos, Vector3d otherPos, double d, double margin)
        {
            if (!SafeNormalize(otherPos - vPos, out Vector3d dir, out double len)) return;
            double lenNorm = len / d;
            double maxLenNorm = 0.5 * lenNorm;
            double rhs = Math.Min(margin, 0.25 * lenNorm);
            for (int i = 0; i < list.Count; ++i) {
                if (list[i].dir.Dot(dir) > CoplanarDotThreshold) {
                    if (rhs < list[i].rhs || maxLenNorm < list[i].maxLenNorm)
                        list[i] = (list[i].dir, Math.Min(list[i].rhs, rhs), Math.Min(list[i].maxLenNorm, maxLenNorm));
                    return;
                }
            }
            list.Add((dir, rhs, maxLenNorm));
        }

        public static void AddUniquePlaneNorm(List<(Vector3d n, double rhs)> planes, Vector3d n, double rhs)
        {
            for (int i = 0; i < planes.Count; ++i) {
                if (planes[i].n.Dot(n) > CoplanarDotThreshold) {
                    if (rhs < planes[i].rhs) planes[i] = (planes[i].n, rhs);
                    return;
                }
            }
            planes.Add((n, rhs));
        }

        public static void AddUniqueDir(List<Vector3d> dirs, Vector3d u)
        {
            for (int i = 0; i < dirs.Count; ++i)
                if (dirs[i].Dot(u) > CoplanarDotThreshold) return;
            dirs.Add(u);
        }

        public static bool TryStrictConeAxis(List<Vector3d> normals, Vector3d candidate, out Vector3d axis)
        {
            axis = Vector3d.Zero;
            double len = candidate.Length;
            if (!(len > 1e-12)) return false;
            Vector3d dir = candidate / len;
            for (int i = 0; i < normals.Count; ++i)
                if (dir.Dot(normals[i]) <= 1e-9) return false;
            axis = dir;
            return true;
        }

        public static bool IsTrueOuterApex(List<Vector3d> normals, List<(Vector3d n, double rhs)> planes, Vector3d p)
        {
            for (int i = 0; i < normals.Count; ++i)
                if (normals[i].Dot(p) <= 1e-6) return false;
            int active = 0;
            for (int i = 0; i < planes.Count; ++i)
                if (Math.Abs(planes[i].n.Dot(p) - planes[i].rhs) <= 1e-5) active++;
            return active >= 3;
        }

        public static bool RimCutsUmbrella(Vector3d rimOut, int v, Vector3d vPos, List<int> umbrella,
            Vector3d[] workVerts, List<Index3i> tris)
        {
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                if (f.a != v && rimOut.Dot(workVerts[f.a] - vPos) > 1e-9) return true;
                if (f.b != v && rimOut.Dot(workVerts[f.b] - vPos) > 1e-9) return true;
                if (f.c != v && rimOut.Dot(workVerts[f.c] - vPos) > 1e-9) return true;
            }
            return false;
        }

        public static bool SafeNormalize(Vector3d v, out Vector3d unit, out double len)
        {
            len = v.Length;
            if (!MathUtil.IsFinite(len) || !(len > 0)) { unit = Vector3d.Zero; return false; }
            unit = v / len;
            return MathUtil.IsFinite(unit.x) && MathUtil.IsFinite(unit.y) && MathUtil.IsFinite(unit.z);
        }

        static bool IsFiniteVec(Vector3d v) => MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z);
        static double MaxAbs(Vector3d v) => Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        static Vector3d ScaleVec(Vector3d v, int exp) => new Vector3d(ExactPoint3.ScaleB(v.x, exp), ExactPoint3.ScaleB(v.y, exp), ExactPoint3.ScaleB(v.z, exp));
        static int Pow2Exp(double x) { long bits = BitConverter.DoubleToInt64Bits(Math.Abs(x)); return (int)((bits >> 52) & 0x7FFL) - 1023; }
        public static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        static long VtKey(int v, int tri) => ((long)v << 32) | (uint)tri;
    }
}
