// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    public sealed partial class MeshEdgeBevel
    {
        internal struct SelectedEdgeData
        {
            public int Index;
            public int EdgeId;
            public int A, B;
            public int TL, TR;
            public int CL, CR;
            public Vector3d PA, PB;
            public Vector3d EHat;
            public double Length;
            public Vector3d NL, NR;
            public Vector3d TanL, TanR;
            public int Sign; // +1 convex, -1 concave
            public double RatioK;
            public double Alpha;
            public double SetbackFactor; // 1.0 (FaceSlideWidth) or RatioK (RollingBallRadius)
            public double Width;
            public double Setback;
            public double Radius;

            public Vector3d OutwardDirFrom(int vid)
            {
                return vid == A ? EHat : -EHat;
            }

            public Vector3d TangentForSide(bool isLeft)
            {
                return isLeft ? TanL : TanR;
            }

            public Vector3d NormalForSide(bool isLeft)
            {
                return isLeft ? NL : NR;
            }

            public bool IsLeftAtVertex(int vid, int triId)
            {
                return triId == TL;
            }

            public Vector3d EndpointPos(int vid)
            {
                return vid == A ? PA : PB;
            }

            /// <summary>
            /// Evaluates profile point k in [0..segments] at point pOnEdge along edge A->B.
            /// k = 0 is on TL (TanL, NL); k = segments is on TR (TanR, NR).
            /// </summary>
            public Vector3d EvaluateProfilePoint(
                Vector3d pOnEdge,
                int k,
                int segments,
                BevelProfile profile,
                double superEllipseP,
                out Vector3d normal)
            {
                Vector3d pL = pOnEdge + Setback * TanL;
                if (k <= 0) {
                    normal = NL;
                    return pL;
                }
                Vector3d pR = pOnEdge + Setback * TanR;
                if (k >= segments) {
                    normal = NR;
                    return pR;
                }

                double t = (double)k / segments;
                if (profile == BevelProfile.Flat) {
                    Vector3d pFlat = (1.0 - t) * pL + t * pR;
                    if (!TryUnitCrossScaled(pR - pL, EHat, out normal))
                        normal = NL;
                    return pFlat;
                }

                if (profile == BevelProfile.CircularArc) {
                    // Non-cancellative frame (u0 = s_e * NL, w0 = -TanL) valid for all alpha in (0, pi).
                    Vector3d center = pL - (Sign * Radius) * NL;
                    Vector3d u0 = Sign * NL;
                    Vector3d w0 = -TanL;
                    double theta = t * Alpha;
                    double ck = CoreMath.Cos(theta);
                    double sk = CoreMath.Sin(theta);
                    Vector3d radial = ck * u0 + sk * w0;
                    normal = Sign * radial;
                    if (TryNormalizeScaled(normal, out Vector3d nUnit, out _))
                        normal = nUnit;
                    return center + Radius * radial;
                }

                // SuperEllipse: mandatory endpoint short-circuit handled above before trig/exp/log.
                {
                    Vector3d cSe = pOnEdge + Setback * (TanL + TanR);
                    Vector3d uA = -Setback * TanR;
                    Vector3d uB = -Setback * TanL;
                    double m = 2.0 / superEllipseP;
                    double theta = t * (0.5 * Math.PI);
                    double ck = CoreMath.Cos(theta);
                    double sk = CoreMath.Sin(theta);
                    double cm = EvalSuperEllipsePow(ck, superEllipseP, m);
                    double sm = EvalSuperEllipsePow(sk, superEllipseP, m);
                    Vector3d pt = cSe + cm * uA + sm * uB;

                    double cm1 = EvalSuperEllipsePowDeriv(ck, superEllipseP, m);
                    double sm1 = EvalSuperEllipsePowDeriv(sk, superEllipseP, m);
                    Vector3d dp = (-m * cm1 * sk) * uA + (m * sm1 * ck) * uB;
                    if (!dp.IsFinite || !TryUnitCrossScaled(dp, EHat, out normal)) {
                        Vector3d blend = (1.0 - t) * NL + t * NR;
                        if (!TryNormalizeScaled(blend, out normal, out _))
                            normal = NL;
                    }
                    return pt;
                }
            }

            static double EvalSuperEllipsePow(double x, double p, double m)
            {
                if (p == 2.0) return x;
                if (p == 1.0) return x * x;
                return CoreMath.Exp(m * CoreMath.Log(x));
            }

            static double EvalSuperEllipsePowDeriv(double x, double p, double m)
            {
                if (p == 2.0) return 1.0;
                if (p == 1.0) return x;
                return CoreMath.Exp((m - 1.0) * CoreMath.Log(x));
            }
        }

        static MeshEdgeBevelStatus BuildSelectedEdgeData(
            DMesh3 mesh,
            Vector3d[] wPos,
            int[] sortedEdgeIds,
            MeshEdgeBevelOptions options,
            int effectiveSegments,
            out SelectedEdgeData[] edgeData,
            out Dictionary<int, int> eidToSelIndex,
            out string error)
        {
            int m = sortedEdgeIds.Length;
            edgeData = new SelectedEdgeData[m];
            eidToSelIndex = new Dictionary<int, int>(m);
            error = "";

            for (int i = 0; i < m; ++i) {
                int eid = sortedEdgeIds[i];
                eidToSelIndex[eid] = i;

                Index2i et = mesh.GetEdgeT(eid);
                Index2i ev = mesh.GetEdgeV(eid);
                Index3i tv0 = mesh.GetTriangle(et.a);
                Index3i tv1 = mesh.GetTriangle(et.b);
                if (!TryOrientEdgeWithTri(tv0, ev.a, ev.b, out int a, out int b, out int cL)) {
                    error = "Selected edge " + eid + " topology mismatch with incident triangle " + et.a + ".";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }
                if (!TriHasDirectedEdge(tv1, b, a)) {
                    error = "Selected edge " + eid + " has inconsistently oriented incident triangles.";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }
                int cR = OtherVertex(tv1, a, b);
                if (cR == DMesh3.InvalidID) {
                    error = "Selected edge " + eid + " topology mismatch with incident triangle " + et.b + ".";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }

                Vector3d pa = wPos[a];
                Vector3d pb = wPos[b];
                Vector3d pcL = wPos[cL];
                Vector3d pcR = wPos[cR];

                if (!TryNormalizeScaled(pb - pa, out Vector3d eHat, out double len) || !(len > 0.0)) {
                    error = "Selected edge " + eid + " has zero length.";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }
                if (!TryUnitCrossScaled(pb - pa, pcL - pa, out Vector3d nL) ||
                    !TryUnitCrossScaled(pa - pb, pcR - pb, out Vector3d nR)) {
                    error = "Selected edge " + eid + " is incident to a degenerate triangle.";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }

                int orient = ExactPredicates.Orient3d(pa, pb, pcL, pcR);
                if (orient == 0) {
                    error = "Selected edge " + eid + " is coplanar (Orient3d == 0).";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }
                int sign = -orient; // +1 convex, -1 concave

                double diffLen = ScaledLength(nL - nR);
                double sumLen = ScaledLength(nL + nR);
                if (!MathUtil.IsFinite(diffLen) || !MathUtil.IsFinite(sumLen)) {
                    error = "Selected edge " + eid + " dihedral norm is non-finite.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                if (diffLen == 0.0) {
                    error = "Selected edge " + eid + " is coplanar (||nL - nR|| == 0).";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }
                if (sumLen == 0.0) {
                    error = "Selected edge " + eid + " is a 180-degree razor fold (||nL + nR|| == 0).";
                    return MeshEdgeBevelStatus.InvalidSelection;
                }
                if (sumLen < RazorFoldSumTol) {
                    error = "Selected edge " + eid + " dihedral angle is too close to 180 degrees (||nL + nR|| < 1e-12).";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                double ratioK = diffLen / sumLen;
                if (!MathUtil.IsFinite(ratioK) || !(ratioK > 0.0)) {
                    error = "Selected edge " + eid + " half-angle ratio k_e is non-finite or non-positive.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                double alpha = 2.0 * CoreMath.Atan2(diffLen, sumLen);
                if (!MathUtil.IsFinite(alpha) || !(alpha > 0.0 && alpha < Math.PI)) {
                    error = "Selected edge " + eid + " bend angle is outside (0, pi).";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                if (!TryUnitCrossScaled(nL, eHat, out Vector3d tanL) ||
                    !TryUnitCrossScaled(eHat, nR, out Vector3d tanR)) {
                    error = "Selected edge " + eid + " failed to compute in-plane face tangents.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                double setbackFactor = options.WidthMode == BevelWidthMode.FaceSlideWidth ? 1.0 : ratioK;
                if (!MathUtil.IsFinite(setbackFactor) || !(setbackFactor > 0.0)) {
                    error = "Selected edge " + eid + " setback factor is non-finite.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                edgeData[i] = new SelectedEdgeData {
                    Index = i,
                    EdgeId = eid,
                    A = a,
                    B = b,
                    TL = et.a,
                    TR = et.b,
                    CL = cL,
                    CR = cR,
                    PA = pa,
                    PB = pb,
                    EHat = eHat,
                    Length = len,
                    NL = nL,
                    NR = nR,
                    TanL = tanL,
                    TanR = tanR,
                    Sign = sign,
                    RatioK = ratioK,
                    Alpha = alpha,
                    SetbackFactor = setbackFactor
                };
            }
            return MeshEdgeBevelStatus.Success;
        }

        static bool UpdateEdgeWidth(ref SelectedEdgeData e, double widthWork, BevelWidthMode mode, out string error)
        {
            error = "";
            if (!MathUtil.IsFinite(widthWork) || !(widthWork > 0.0)) {
                error = "Edge " + e.EdgeId + " width is non-finite or non-positive.";
                return false;
            }
            double d, r;
            if (mode == BevelWidthMode.FaceSlideWidth) {
                d = widthWork;
                r = d / e.RatioK;
            } else {
                r = widthWork;
                d = r * e.RatioK;
            }
            if (!MathUtil.IsFinite(d) || !(d > 0.0) || !MathUtil.IsFinite(r) || !(r > 0.0)) {
                error = "Edge " + e.EdgeId + " setback or rolling radius overflowed/underflowed.";
                return false;
            }
            e.Width = widthWork;
            e.Setback = d;
            e.Radius = r;
            return true;
        }

        internal enum ConstraintKind : byte
        {
            UnselectedEdgeBudget = 0,
            SelectedEdgeLength = 1,
            TriangleInset = 2
        }

        internal struct LinearConstraint : IComparable<LinearConstraint>
        {
            public ConstraintKind Kind;
            public int EntityA;
            public int EntityB;
            public int Sel0;
            public int Sel1;
            public int Sel2;
            public double Coef0;
            public double Coef1;
            public double Coef2;
            public double Rhs;
            public int TermCount;
            public string Label;

            public int CompareTo(LinearConstraint other)
            {
                int c = Kind.CompareTo(other.Kind);
                if (c != 0) return c;
                c = EntityA.CompareTo(other.EntityA);
                if (c != 0) return c;
                c = EntityB.CompareTo(other.EntityB);
                if (c != 0) return c;
                c = Sel0.CompareTo(other.Sel0);
                if (c != 0) return c;
                c = Sel1.CompareTo(other.Sel1);
                if (c != 0) return c;
                return Sel2.CompareTo(other.Sel2);
            }
        }

        static MeshEdgeBevelStatus BuildConstraints(
            DMesh3 mesh,
            Vector3d[] wPos,
            SelectedEdgeData[] edgeData,
            Dictionary<int, int> eidToSelIndex,
            CoplanarFaceSet faceSet,
            VertexStar[] stars,
            Dictionary<int, int> vidToStar,
            MeshEdgeBevelOptions options,
            out List<LinearConstraint> constraints,
            out string error)
        {
            constraints = new List<LinearConstraint>();
            error = "";
            double alpha = options.ClampSafetyFactor;

            // 1. Shared unselected-edge budget (face-patch boundary creases and open boundary edges).
            var uSlides = new List<KeyValuePair<int, double>>(4);
            var vSlides = new List<KeyValuePair<int, double>>(4);
            for (int eid = 0; eid < mesh.MaxEdgeID; ++eid) {
                if (!mesh.IsEdge(eid) || eidToSelIndex.ContainsKey(eid))
                    continue;
                Index2i et = mesh.GetEdgeT(eid);
                bool isBoundary = et.b == DMesh3.InvalidID;
                bool isCrease = !isBoundary && faceSet.TriToFace[et.a] != faceSet.TriToFace[et.b];
                if (!isBoundary && !isCrease)
                    continue;

                Index2i ev = mesh.GetEdgeV(eid);
                int u = ev.a, v = ev.b;
                bool uAff = vidToStar.TryGetValue(u, out int uStarIdx);
                bool vAff = vidToStar.TryGetValue(v, out int vStarIdx);
                if (!uAff && !vAff)
                    continue;

                if (!TryNormalizeScaled(wPos[v] - wPos[u], out Vector3d ePrimeHat, out double lenPrime) || !(lenPrime > 0.0)) {
                    error = "Unselected edge " + eid + " has zero length.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                uSlides.Clear();
                vSlides.Clear();

                if (uAff) {
                    var status = CollectEndpointSlides(
                        stars[uStarIdx], eid, et, ePrimeHat, edgeData, faceSet, uSlides, out error);
                    if (status != MeshEdgeBevelStatus.Success)
                        return status;
                }
                if (vAff) {
                    var status = CollectEndpointSlides(
                        stars[vStarIdx], eid, et, -ePrimeHat, edgeData, faceSet, vSlides, out error);
                    if (status != MeshEdgeBevelStatus.Success)
                        return status;
                }

                double rhs = alpha * lenPrime;
                if (uSlides.Count > 0 && vSlides.Count > 0) {
                    for (int i = 0; i < uSlides.Count; ++i) {
                        for (int j = 0; j < vSlides.Count; ++j) {
                            if (uSlides[i].Key == vSlides[j].Key) {
                                constraints.Add(new LinearConstraint {
                                    Kind = ConstraintKind.UnselectedEdgeBudget,
                                    EntityA = eid,
                                    EntityB = u,
                                    Sel0 = uSlides[i].Key,
                                    Coef0 = uSlides[i].Value + vSlides[j].Value,
                                    TermCount = 1,
                                    Rhs = rhs,
                                    Label = "unselected edge " + eid
                                });
                            } else {
                                constraints.Add(new LinearConstraint {
                                    Kind = ConstraintKind.UnselectedEdgeBudget,
                                    EntityA = eid,
                                    EntityB = v,
                                    Sel0 = uSlides[i].Key,
                                    Coef0 = uSlides[i].Value,
                                    Sel1 = vSlides[j].Key,
                                    Coef1 = vSlides[j].Value,
                                    TermCount = 2,
                                    Rhs = rhs,
                                    Label = "unselected edge " + eid
                                });
                            }
                        }
                    }
                } else if (uSlides.Count > 0) {
                    for (int i = 0; i < uSlides.Count; ++i) {
                        constraints.Add(new LinearConstraint {
                            Kind = ConstraintKind.UnselectedEdgeBudget,
                            EntityA = eid,
                            EntityB = u,
                            Sel0 = uSlides[i].Key,
                            Coef0 = uSlides[i].Value,
                            TermCount = 1,
                            Rhs = rhs,
                            Label = "unselected edge " + eid
                        });
                    }
                } else if (vSlides.Count > 0) {
                    for (int j = 0; j < vSlides.Count; ++j) {
                        constraints.Add(new LinearConstraint {
                            Kind = ConstraintKind.UnselectedEdgeBudget,
                            EntityA = eid,
                            EntityB = v,
                            Sel0 = vSlides[j].Key,
                            Coef0 = vSlides[j].Value,
                            TermCount = 1,
                            Rhs = rhs,
                            Label = "unselected edge " + eid
                        });
                    }
                }
            }

            // 2. Selected-edge strip-length budget (t_a + t_b <= alpha * L_e).
            for (int i = 0; i < edgeData.Length; ++i) {
                ref readonly SelectedEdgeData e = ref edgeData[i];
                double rhs = alpha * e.Length;

                bool pinchA = IsPinchCapEndpoint(stars[vidToStar[e.A]], faceSet, e);
                bool pinchB = IsPinchCapEndpoint(stars[vidToStar[e.B]], faceSet, e);
                if (pinchA || pinchB) {
                    double coef = (pinchA ? e.SetbackFactor : 0.0) + (pinchB ? e.SetbackFactor : 0.0);
                    if (coef > 0.0) {
                        constraints.Add(new LinearConstraint {
                            Kind = ConstraintKind.SelectedEdgeLength,
                            EntityA = e.EdgeId,
                            EntityB = pinchA && pinchB ? 2 : (pinchA ? 0 : 1),
                            Sel0 = e.Index,
                            Coef0 = coef,
                            TermCount = 1,
                            Rhs = rhs,
                            Label = "selected edge pinch-cap " + e.EdgeId
                        });
                    }
                }
                // General valence >= 2 pullbacks (including miter & curved profile rings) are also
                // checked dynamically in SolveClamping from exact endpoint positions!
            }

            // 3. Unified triangle face-inset bound: l1*d1 + l2*d2 + l3*d3 <= alpha * 2 * Area(T).
            for (int tid = 0; tid < mesh.MaxTriangleID; ++tid) {
                if (!mesh.IsTriangle(tid))
                    continue;
                Index3i te = mesh.GetTriEdges(tid);
                int sel0 = -1, sel1 = -1, sel2 = -1;
                double c0 = 0.0, c1 = 0.0, c2 = 0.0;
                int terms = 0;
                for (int k = 0; k < 3; ++k) {
                    int eid = te[k];
                    if (eidToSelIndex.TryGetValue(eid, out int si)) {
                        double ld = edgeData[si].Length * edgeData[si].SetbackFactor;
                        if (terms == 0) { sel0 = si; c0 = ld; }
                        else if (terms == 1) { sel1 = si; c1 = ld; }
                        else { sel2 = si; c2 = ld; }
                        terms++;
                    }
                }
                if (terms == 0)
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                double area2 = ScaledLength((wPos[tv.b] - wPos[tv.a]).Cross(wPos[tv.c] - wPos[tv.a]));
                if (!(area2 > 0.0) || !MathUtil.IsFinite(area2)) {
                    error = "Triangle " + tid + " incident to beveled edge has zero or non-finite area.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                constraints.Add(new LinearConstraint {
                    Kind = ConstraintKind.TriangleInset,
                    EntityA = tid,
                    EntityB = 0,
                    Sel0 = sel0,
                    Sel1 = sel1,
                    Sel2 = sel2,
                    Coef0 = c0,
                    Coef1 = c1,
                    Coef2 = c2,
                    TermCount = terms,
                    Rhs = alpha * area2,
                    Label = "triangle inset " + tid
                });
            }

            constraints.Sort();
            return MeshEdgeBevelStatus.Success;
        }

        static MeshEdgeBevelStatus CollectEndpointSlides(
            VertexStar star,
            int unselectedEid,
            Index2i et,
            Vector3d dirFromVertex,
            SelectedEdgeData[] edgeData,
            CoplanarFaceSet faceSet,
            List<KeyValuePair<int, double>> outSlides,
            out string error)
        {
            error = "";
            int fA = et.a != DMesh3.InvalidID ? faceSet.TriToFace[et.a] : -1;
            int fB = et.b != DMesh3.InvalidID ? faceSet.TriToFace[et.b] : -1;

            // Each selected edge incident to star shares a coplanar face with unselectedEid if one of its
            // two incident faces matches fA or fB AND it is not a pinch-cap endpoint.
            for (int siPos = 0; siPos < star.SelectedEdgeIndices.Length; ++siPos) {
                int si = star.SelectedEdgeIndices[siPos];
                ref readonly SelectedEdgeData e = ref edgeData[si];
                if (star.SelectedEdgeIndices.Length == 1 && !star.IsBoundary && IsPinchCapEndpoint(star, faceSet, e))
                    continue;

                int fL = faceSet.TriToFace[e.TL];
                int fR = faceSet.TriToFace[e.TR];
                bool sharesL = (fL == fA || fL == fB);
                bool sharesR = (fR == fA || fR == fB);
                if (!sharesL && !sharesR)
                    continue;

                // Evaluate active side(s).
                if (sharesL) {
                    var st = AddSideSlide(e, true, dirFromVertex, outSlides, out error);
                    if (st != MeshEdgeBevelStatus.Success)
                        return st;
                }
                if (sharesR) {
                    var st = AddSideSlide(e, false, dirFromVertex, outSlides, out error);
                    if (st != MeshEdgeBevelStatus.Success)
                        return st;
                }
            }
            return MeshEdgeBevelStatus.Success;
        }

        static MeshEdgeBevelStatus AddSideSlide(
            in SelectedEdgeData e,
            bool isLeft,
            Vector3d dirFromVertex,
            List<KeyValuePair<int, double>> outSlides,
            out string error)
        {
            error = "";
            Vector3d tan = e.TangentForSide(isLeft);
            double dot = dirFromVertex.Dot(tan);
            if (dot <= 1e-12)
                return MeshEdgeBevelStatus.Success;
            // Verify angle between unselected edge and selected edge.
            double sinGamma = ScaledLength(dirFromVertex.Cross(e.EHat));
            if (sinGamma < SinGammaMin || dot < SinGammaMin) {
                error = "Selected edge " + e.EdgeId + " meets adjacent crease/boundary edge at nearly zero angle (|sin(gamma)| < 1e-6).";
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            double coef = e.SetbackFactor / dot;
            if (!MathUtil.IsFinite(coef) || coef <= 0.0) {
                error = "Selected edge " + e.EdgeId + " slide ratio is non-finite.";
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            // Deduplicate if same selected edge appeared on both faces (keep max coefficient).
            for (int i = 0; i < outSlides.Count; ++i) {
                if (outSlides[i].Key == e.Index) {
                    if (coef > outSlides[i].Value)
                        outSlides[i] = new KeyValuePair<int, double>(e.Index, coef);
                    return MeshEdgeBevelStatus.Success;
                }
            }
            outSlides.Add(new KeyValuePair<int, double>(e.Index, coef));
            return MeshEdgeBevelStatus.Success;
        }

        MeshEdgeBevelStatus SolveClamping(
            DMesh3 input,
            SelectedEdgeData[] edgeData,
            VertexStar[] stars,
            Dictionary<int, int> vidToStar,
            Vector3d[] wPos,
            CoplanarFaceSet faceSet,
            MeshEdgeBevelOptions options,
            int effectiveSegments,
            double[] reqWidthsWork,
            double[] floorWidthsWork,
            double[] currentWidthsWork,
            List<LinearConstraint> constraints,
            out string error)
        {
            error = "";
            double alpha = options.ClampSafetyFactor;
            var dynRatios = new double[edgeData.Length];

            if (!options.ClampOverlap) {
                // Single pass check with no modification.
                if (!ChargeWork(1 + constraints.Count)) {
                    error = "Work budget exceeded (MaxWorkUnits).";
                    return MeshEdgeBevelStatus.NotClean;
                }
                for (int c = 0; c < constraints.Count; ++c) {
                    LinearConstraint lc = constraints[c];
                    double lhs = EvalConstraint(lc, currentWidthsWork);
                    if (lhs > lc.Rhs) {
                        error = "Width violates " + lc.Label + " with ClampOverlap = false (lhs=" + lhs + ", rhs=" + lc.Rhs + ").";
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                }
                for (int i = 0; i < edgeData.Length; ++i) {
                    if (!UpdateEdgeWidth(ref edgeData[i], currentWidthsWork[i], options.WidthMode, out error))
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                var dynSt = CheckDynamicPullbacks(input, wPos, edgeData, stars, vidToStar, faceSet, options, effectiveSegments, alpha, dynRatios, out bool dynViolated, out error);
                if (dynSt != MeshEdgeBevelStatus.Success)
                    return dynSt;
                if (dynViolated) {
                    if (error.Length == 0)
                        error = "Selected edge pullback exceeds ClampSafetyFactor * L_e with ClampOverlap = false.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                return MeshEdgeBevelStatus.Success;
            }

            // Iterative min-ratio proportional clamping solver.
            bool converged = false;
            for (int iter = 0; iter < options.MaxClampIterations; ++iter) {
                if (cancelToken.IsCancellationRequested) {
                    error = "Cancelled during clamping.";
                    return MeshEdgeBevelStatus.Cancelled;
                }
                if (!ChargeWork(1 + constraints.Count)) {
                    error = "Work budget exceeded (MaxWorkUnits).";
                    return MeshEdgeBevelStatus.NotClean;
                }

                bool anyViolated = false;
                for (int c = 0; c < constraints.Count; ++c) {
                    LinearConstraint lc = constraints[c];
                    double lhs = EvalConstraint(lc, currentWidthsWork);
                    if (lhs > lc.Rhs && lhs > 0.0) {
                        double ratio = lc.Rhs / lhs;
                        if (!(ratio > 0.0) || !MathUtil.IsFinite(ratio)) {
                            error = "Degenerate clamping ratio on " + lc.Label + ".";
                            return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                        }
                        ScaleConstraintEdges(lc, ratio, currentWidthsWork);
                        anyViolated = true;
                    }
                }

                // Dynamic selected-edge pullback check (exact valence >= 2 miters & curved profiles).
                for (int i = 0; i < edgeData.Length; ++i) {
                    if (!UpdateEdgeWidth(ref edgeData[i], currentWidthsWork[i], options.WidthMode, out error))
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                var dynSt = CheckDynamicPullbacks(input, wPos, edgeData, stars, vidToStar, faceSet, options, effectiveSegments, alpha, dynRatios, out bool dynViolated, out string dynErr);
                if (dynSt != MeshEdgeBevelStatus.Success) {
                    error = dynErr;
                    return dynSt;
                }
                if (dynViolated) {
                    for (int i = 0; i < edgeData.Length; ++i) {
                        double r = dynRatios[i];
                        if (r < 1.0) {
                            if (!(r > 0.0) || !MathUtil.IsFinite(r)) {
                                error = "Degenerate pullback ratio on edge " + edgeData[i].EdgeId + ".";
                                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                            }
                            currentWidthsWork[i] *= r;
                        }
                    }
                    anyViolated = true;
                }

                if (!anyViolated) {
                    converged = true;
                    break;
                }
            }

            if (!converged) {
                // Global 0.5x residual backoff for rounding residuals after MaxClampIterations.
                for (int b = 0; b < options.MaxGlobalBackoffSteps; ++b) {
                    StageCheckpointForTests?.Invoke("residual_backoff");
                    if (cancelToken.IsCancellationRequested) {
                        error = "Cancelled during residual clamping backoff.";
                        return MeshEdgeBevelStatus.Cancelled;
                    }
                    if (!ChargeWork(1 + constraints.Count)) {
                        error = "Work budget exceeded (MaxWorkUnits).";
                        return MeshEdgeBevelStatus.NotClean;
                    }
                    for (int i = 0; i < currentWidthsWork.Length; ++i)
                        currentWidthsWork[i] = ExactPoint3.ScaleB(currentWidthsWork[i], -1);
                    bool ok = true;
                    for (int c = 0; c < constraints.Count; ++c) {
                        if (EvalConstraint(constraints[c], currentWidthsWork) > constraints[c].Rhs) {
                            ok = false;
                            break;
                        }
                    }
                    if (ok) {
                        for (int i = 0; i < edgeData.Length; ++i) {
                            if (!UpdateEdgeWidth(ref edgeData[i], currentWidthsWork[i], options.WidthMode, out error))
                                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                        }
                        var dynSt = CheckDynamicPullbacks(input, wPos, edgeData, stars, vidToStar, faceSet, options, effectiveSegments, alpha, dynRatios, out bool dynViolated, out string dynErr);
                        if (dynSt != MeshEdgeBevelStatus.Success) {
                            error = dynErr;
                            return dynSt;
                        }
                        if (!dynViolated) {
                            converged = true;
                            break;
                        }
                    }
                }
            }

            if (!converged) {
                error = "Clamping solver did not converge within MaxClampIterations and residual backoff steps.";
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }

            // Enforce refusal floor w_floor,e.
            for (int i = 0; i < edgeData.Length; ++i) {
                if (currentWidthsWork[i] < floorWidthsWork[i]) {
                    error = "Edge " + edgeData[i].EdgeId + " clamped width fell below minimum floor.";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
            }

            return MeshEdgeBevelStatus.Success;
        }

        static double EvalConstraint(in LinearConstraint lc, double[] w)
        {
            double lhs = lc.Coef0 * w[lc.Sel0];
            if (lc.TermCount >= 2) lhs += lc.Coef1 * w[lc.Sel1];
            if (lc.TermCount >= 3) lhs += lc.Coef2 * w[lc.Sel2];
            return lhs;
        }

        static void ScaleConstraintEdges(in LinearConstraint lc, double ratio, double[] w)
        {
            double v0 = w[lc.Sel0] * ratio;
            if (v0 < w[lc.Sel0]) w[lc.Sel0] = v0;
            if (lc.TermCount >= 2) {
                double v1 = w[lc.Sel1] * ratio;
                if (v1 < w[lc.Sel1]) w[lc.Sel1] = v1;
            }
            if (lc.TermCount >= 3) {
                double v2 = w[lc.Sel2] * ratio;
                if (v2 < w[lc.Sel2]) w[lc.Sel2] = v2;
            }
        }

        MeshEdgeBevelStatus CheckDynamicPullbacks(
            DMesh3 input,
            Vector3d[] wPos,
            SelectedEdgeData[] edgeData,
            VertexStar[] stars,
            Dictionary<int, int> vidToStar,
            CoplanarFaceSet faceSet,
            MeshEdgeBevelOptions options,
            int effectiveSegments,
            double alpha,
            double[] scaleFactors,
            out bool anyViolated,
            out string error)
        {
            anyViolated = false;
            error = "";
            for (int i = 0; i < edgeData.Length; ++i)
                scaleFactors[i] = 1.0;

            for (int i = 0; i < edgeData.Length; ++i) {
                ref readonly SelectedEdgeData e = ref edgeData[i];
                double tA = EstimateEndpointPullback(input, wPos, stars[vidToStar[e.A]], e, edgeData, faceSet, options, effectiveSegments, out int partnerA, out long workA);
                double tB = EstimateEndpointPullback(input, wPos, stars[vidToStar[e.B]], e, edgeData, faceSet, options, effectiveSegments, out int partnerB, out long workB);
                if (workA + workB > 0 && !ChargeWork(workA + workB)) {
                    error = "Work budget exceeded (MaxWorkUnits).";
                    return MeshEdgeBevelStatus.NotClean;
                }
                double sum = tA + tB;
                double rhs = alpha * e.Length;
                if (!MathUtil.IsFinite(sum)) {
                    error = "Non-finite pullback on edge " + e.EdgeId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                if (sum > rhs && sum > 0.0) {
                    double r = rhs / sum;
                    if (!(r > 0.0) || !MathUtil.IsFinite(r)) {
                        error = "Degenerate pullback ratio on edge " + e.EdgeId + ".";
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    if (r < scaleFactors[i]) scaleFactors[i] = r;
                    int partner = tA >= tB ? partnerA : partnerB;
                    if (partner >= 0 && partner != i && r < scaleFactors[partner])
                        scaleFactors[partner] = r;
                    anyViolated = true;
                    error = "Selected edge " + e.EdgeId + " pullback exceeds ClampSafetyFactor * L_e.";
                }
            }
            return MeshEdgeBevelStatus.Success;
        }

        static double EstimateEndpointPullback(
            DMesh3 input,
            Vector3d[] wPos,
            VertexStar star,
            in SelectedEdgeData e,
            SelectedEdgeData[] edgeData,
            CoplanarFaceSet faceSet,
            MeshEdgeBevelOptions options,
            int effectiveSegments,
            out int partnerSelIdx,
            out long valence2SegWork)
        {
            valence2SegWork = 0;
            partnerSelIdx = -1;
            if (star.IsBoundary) {
                // Boundary edge termination may shift slightly if boundary edges are skewed.
                double maxS = 0.0;
                Vector3d bOut = e.OutwardDirFrom(star.VertexId);
                for (int si = 0; si < star.Sectors.Length; ++si) {
                    VertexSector sec = star.Sectors[si];
                    if (sec.StartSelIdx == e.Index && sec.EndsAtBoundary) {
                        bool isLeft = e.IsLeftAtVertex(star.VertexId, sec.LastTri);
                        if (TryIntersectRailWithEdge(star.Pos, star.OrderedEdgeOtherPos[sec.EndEdgePos], e.Setback, e.TangentForSide(isLeft), out _, out Vector3d hit))
                            maxS = Math.Max(maxS, (hit - star.Pos).Dot(bOut));
                    }
                    if (sec.EndSelIdx == e.Index && sec.StartsAtBoundary) {
                        bool isLeft = e.IsLeftAtVertex(star.VertexId, sec.FirstTri);
                        if (TryIntersectRailWithEdge(star.Pos, star.OrderedEdgeOtherPos[sec.StartEdgePos], e.Setback, e.TangentForSide(isLeft), out _, out Vector3d hit))
                            maxS = Math.Max(maxS, (hit - star.Pos).Dot(bOut));
                    }
                }
                return maxS;
            }

            if (star.SelectedEdgeIndices.Length == 1) {
                if (IsFlushEndEligible(star, faceSet, e, out CoplanarFace? endFace, out double flushMaxS))
                    return Math.Max(0.0, flushMaxS);
                return e.Setback;
            }

            // Valence >= 2: pullback along e is the maximum projection among all adjacent sector rail intersections
            // (and welded valence-2 miter profile points).
            Vector3d eOut = e.OutwardDirFrom(star.VertexId);
            double maxPull = 0.0;
            for (int si = 0; si < star.Sectors.Length; ++si) {
                VertexSector sec = star.Sectors[si];
                bool isStart = sec.StartSelIdx == e.Index;
                bool isEnd = sec.EndSelIdx == e.Index;
                if (!isStart && !isEnd)
                    continue;
                int otherSel = isStart ? sec.EndSelIdx : sec.StartSelIdx;
                if (otherSel < 0)
                    continue;

                if (sec.IsSingleFace) {
                    CoplanarFace face = faceSet.Faces[sec.SubFaceIds[0]];
                    bool leftStart = edgeData[sec.StartSelIdx].IsLeftAtVertex(star.VertexId, sec.FirstTri);
                    bool leftEnd = edgeData[sec.EndSelIdx].IsLeftAtVertex(star.VertexId, sec.LastTri);
                    bool isConvex = SumSectorAngle(wPos, input, star.VertexId, sec) < Math.PI - 1e-6;
                    Vector3d mPt = ComputeSingleFaceSectorCorner(
                        star.VertexId, star.Pos, face,
                        edgeData[sec.StartSelIdx], leftStart,
                        edgeData[sec.EndSelIdx], leftEnd,
                        options.MiterLimit, isConvex, out bool usedCut, out Vector3d c0, out Vector3d c1, out bool bridged, out bool cutFailed);
                    double s;
                    if (bridged || cutFailed) {
                        bool isLeft = e.IsLeftAtVertex(star.VertexId, isStart ? sec.FirstTri : sec.LastTri);
                        Vector3d pOwn = star.Pos + e.Setback * e.TangentForSide(isLeft);
                        s = (pOwn - star.Pos).Dot(eOut);
                    } else if (usedCut) {
                        s = Math.Max((c0 - star.Pos).Dot(eOut), (c1 - star.Pos).Dot(eOut));
                    } else {
                        s = (mPt - star.Pos).Dot(eOut);
                    }
                    if (s > maxPull) {
                        maxPull = s;
                        partnerSelIdx = otherSel;
                    }
                } else {
                    // Multi-face sector: intersect e's rail with the immediately adjacent unselected crease edge.
                    int creasePos = isStart ? sec.FirstCreaseEdgePos : sec.LastCreaseEdgePos;
                    bool isLeft = e.IsLeftAtVertex(star.VertexId, isStart ? sec.FirstTri : sec.LastTri);
                    Vector3d otherPos = star.OrderedEdgeOtherPos[creasePos];
                    if (TryIntersectRailWithEdge(star.Pos, otherPos, e.Setback, e.TangentForSide(isLeft), out _, out Vector3d hit)) {
                        double s = (hit - star.Pos).Dot(eOut);
                        if (s > maxPull) {
                            maxPull = s;
                            partnerSelIdx = otherSel;
                        }
                    }
                }
            }

            // Valence-2 welded profile check (curved profiles can project further at interior k).
            if (star.SelectedEdgeIndices.Length == 2 && effectiveSegments >= 2) {
                ref readonly SelectedEdgeData e0 = ref edgeData[star.SelectedEdgeIndices[0]];
                ref readonly SelectedEdgeData e1 = ref edgeData[star.SelectedEdgeIndices[1]];
                if (CanAttemptValence2Weld(star, e0, e1, faceSet, options)) {
                    valence2SegWork = effectiveSegments;
                    Vector3d d0Out = e0.OutwardDirFrom(star.VertexId);
                    Vector3d d1Out = e1.OutwardDirFrom(star.VertexId);
                    // Match e0's side in S_0 (start of S_0) to e1's side in S_0 (end of S_0).
                    bool e0LeftS0 = e0.IsLeftAtVertex(star.VertexId, star.Sectors[0].FirstTri);
                    bool e1LeftS0 = e1.IsLeftAtVertex(star.VertexId, star.Sectors[0].LastTri);
                    int k0Start = e0LeftS0 ? 0 : effectiveSegments;
                    int k0Step = e0LeftS0 ? 1 : -1;
                    int k1Start = e1LeftS0 ? 0 : effectiveSegments;
                    int k1Step = e1LeftS0 ? 1 : -1;
                    for (int k = 1; k < effectiveSegments; ++k) {
                        Vector3d p0 = e0.EvaluateProfilePoint(star.Pos, k0Start + k0Step * k, effectiveSegments, options.Profile, options.SuperEllipseExponent, out _);
                        Vector3d p1 = e1.EvaluateProfilePoint(star.Pos, k1Start + k1Step * k, effectiveSegments, options.Profile, options.SuperEllipseExponent, out _);
                        if (TryIntersectLines3D(p0, d0Out, p1, d1Out, out Vector3d mk, out double gap)) {
                            double maxD = Math.Max(e0.Setback, e1.Setback);
                            if (gap <= SkewRelTol * maxD && ScaledLength(mk - star.Pos) <= options.MiterLimit * maxD) {
                                double s = (mk - star.Pos).Dot(eOut);
                                if (s > maxPull) {
                                    maxPull = s;
                                    partnerSelIdx = e.Index == e0.Index ? e1.Index : e0.Index;
                                }
                            }
                        }
                    }
                }
            }
            return maxPull;
        }

        static bool TryIntersectRailWithEdge(
            Vector3d vPos,
            Vector3d otherPos,
            double setback,
            Vector3d railTangent,
            out double lambda,
            out Vector3d hit)
        {
            lambda = 0.0;
            hit = vPos;
            Vector3d edgeVec = otherPos - vPos;
            double denom = edgeVec.Dot(railTangent);
            if (!(denom > 0.0) || !MathUtil.IsFinite(denom))
                return false;
            double lam = setback / denom;
            if (!MathUtil.IsFinite(lam) || !(lam > 0.0))
                return false;
            lambda = lam;
            hit = vPos + lam * edgeVec;
            return hit.IsFinite;
        }

        static bool TryIntersectLines3D(
            Vector3d p0,
            Vector3d d0,
            Vector3d p1,
            Vector3d d1,
            out Vector3d mid,
            out double gap)
        {
            mid = Vector3d.Zero;
            gap = double.PositiveInfinity;
            double a = d0.Dot(d0);
            double b = d0.Dot(d1);
            double c = d1.Dot(d1);
            double denom = a * c - b * b;
            double scale = a * c;
            if (!(scale > 0.0) || Math.Abs(denom) <= 1e-18 * scale)
                return false;
            Vector3d r = p0 - p1;
            double d = d0.Dot(r);
            double e = d1.Dot(r);
            double s = (b * e - c * d) / denom;
            double t = (a * e - b * d) / denom;
            if (!MathUtil.IsFinite(s) || !MathUtil.IsFinite(t))
                return false;
            Vector3d q0 = p0 + s * d0;
            Vector3d q1 = p1 + t * d1;
            mid = 0.5 * (q0 + q1);
            gap = ScaledLength(q0 - q1);
            return mid.IsFinite && MathUtil.IsFinite(gap);
        }
    }
}
