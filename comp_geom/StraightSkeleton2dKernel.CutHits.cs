// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Straight skeleton kernel: exact node references and the hits of collinear cuts
namespace g3
{
    internal static partial class StraightSkeleton2dKernel
    {
        // =========================================================================
        // Exact deferred collinear merge ray-hit predicates & rounding (#3451)
        // =========================================================================

        internal enum ExactNodeKind : byte
        {
            Input = 0,
            Event = 1,
            Truncation = 2
        }

        /// <summary>
        /// Exact algebraic provenance of a pre-compaction straight-skeleton node in normalized space.
        /// Materialized lazily only when a coplanar collinear union requires post-propagation chord splitting (#3451).
        /// </summary>
        internal readonly struct ExactNodeRef
        {
            public readonly ExactNodeKind Kind;
            public readonly Vector2d InputNormPos;
            public readonly EventTriple Event;
            public readonly RoofPlane TruncPlaneA;
            public readonly RoofPlane TruncPlaneB;
            public readonly double TruncTimeNorm;

            ExactNodeRef(ExactNodeKind kind, Vector2d inputNormPos, in EventTriple ev, RoofPlane pA, RoofPlane pB, double tNorm)
            {
                Kind = kind;
                InputNormPos = inputNormPos;
                Event = ev;
                TruncPlaneA = pA;
                TruncPlaneB = pB;
                TruncTimeNorm = tNorm;
            }

            public static ExactNodeRef FromInput(Vector2d normPos)
                => new ExactNodeRef(ExactNodeKind.Input, normPos, default(EventTriple), null, null, 0.0);

            public static ExactNodeRef FromEvent(in EventTriple ev)
                => new ExactNodeRef(ExactNodeKind.Event, Vector2d.Zero, ev, null, null, 0.0);

            public static ExactNodeRef FromTruncation(RoofPlane pA, RoofPlane pB, double tNorm)
                => new ExactNodeRef(ExactNodeKind.Truncation, Vector2d.Zero, default(EventTriple), pA, pB, tNorm);
        }

        /// <summary>
        /// Exact representation of the intersection of a vertical bisector ray <c>B_e x - A_e y = sigma(cutEvent)</c>
        /// with a boundary arc of a coplanar union face (either a bisector/ridge arc with <see cref="OtherPlane"/>
        /// or a bevel truncation edge at <see cref="TruncTimeNorm"/>). Zero nested square roots.
        /// </summary>
        internal readonly struct CutHitExact
        {
            public readonly bool IsTruncation;
            public readonly EventTriple CutEvent;
            public readonly RoofPlane EdgePlane;
            public readonly RoofPlane OtherPlane;
            public readonly double TruncTimeNorm;
            public readonly ExactInterval TimeInterval;
            public readonly int SignK; // sign of K_ek = dot_ek * L_e - L_e^2 * L_k (non-zero; +1 for truncation)

            public CutHitExact(
                bool isTruncation,
                in EventTriple cutEvent,
                RoofPlane edgePlane,
                RoofPlane otherPlane,
                double truncTimeNorm,
                ExactInterval timeInterval,
                int signK)
            {
                IsTruncation = isTruncation;
                CutEvent = cutEvent;
                EdgePlane = edgePlane;
                OtherPlane = otherPlane;
                TruncTimeNorm = truncTimeNorm;
                TimeInterval = timeInterval;
                SignK = signK;
            }
        }

        /// <summary>
        /// Exact comparison of <c>sigma(node)</c> against <c>sigma(cutEvent)</c> along <paramref name="edgePlane"/>
        /// where <c>sigma(x, y) = B_e x - A_e y</c>.
        /// Returns Negative if <c>sigma(node) &lt; sigma(cutEvent)</c>, Positive if greater, Zero if equal.
        /// </summary>
        internal static ExactSignResult CompareExactNodeAlongEdge(
            in ExactNodeRef node,
            in EventTriple cutEvent,
            RoofPlane edgePlane,
            int maxRadicalBits)
        {
            if (node.Kind == ExactNodeKind.Event)
                return CompareEventPointsAlongEdge(node.Event, cutEvent, edgePlane, maxRadicalBits);

            ComputeEventXY(cutEvent, out ExactInterval cutX, out ExactInterval cutY);
            ExactInterval cutProjIv = cutX * edgePlane.iB - cutY * edgePlane.iA;

            if (node.Kind == ExactNodeKind.Input) {
                ExactInterval nodeProjIv = ExactInterval.Of(node.InputNormPos.x) * edgePlane.iB - ExactInterval.Of(node.InputNormPos.y) * edgePlane.iA;
                int sIv = (nodeProjIv - cutProjIv).Sign();
                if (sIv != 2)
                    return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

                ExactDyadic ae = edgePlane.ExactA, be = edgePlane.ExactB;
                ExactDyadic sigmaNode = be * ExactDyadic.Of(node.InputNormPos.x) - ae * ExactDyadic.Of(node.InputNormPos.y);
                var pTerms = new RadicalTerm[3];
                var mTerms = new RadicalTerm[3];
                BuildProjectedAndM(cutEvent, ae, be, pTerms, mTerms);
                var diff = new RadicalTerm[6];
                for (int i = 0; i < 3; ++i) {
                    diff[i] = mTerms[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(sigmaNode * mTerms[i].Coeff, mTerms[i].Radicand, mTerms[i].SourcePlane);
                    diff[3 + i] = pTerms[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(-pTerms[i].Coeff, pTerms[i].Radicand, pTerms[i].SourcePlane);
                }
                ExactSignResult ns = RadicalSumSign(diff, 6, maxRadicalBits);
                if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
                return ((int)ns * cutEvent.SignM) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            // node.Kind == ExactNodeKind.Truncation
            ExactInterval truncProjIv = VertexProjectionAtTimeInterval(
                node.TruncPlaneA, node.TruncPlaneB, ExactInterval.Of(node.TruncTimeNorm),
                edgePlane.iA, edgePlane.iB, out int dSignIv);
            if (dSignIv == 0) return ExactSignResult.Undecidable;
            int sTrIv = (truncProjIv - cutProjIv).Sign();
            if (sTrIv != 2)
                return sTrIv > 0 ? ExactSignResult.Positive : sTrIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            ExactDyadic dAB = Det2Exact(node.TruncPlaneA, node.TruncPlaneB);
            if (dAB.Sign == 0) return ExactSignResult.Undecidable;
            BuildTruncationProjected(node.TruncPlaneA, node.TruncPlaneB, node.TruncTimeNorm, edgePlane.ExactA, edgePlane.ExactB, out RadicalTerm[] trProj);
            var cP = new RadicalTerm[3];
            var cM = new RadicalTerm[3];
            BuildProjectedAndM(cutEvent, edgePlane.ExactA, edgePlane.ExactB, cP, cM);

            // sigma(trunc) - sigma(cut) = (trProj * cM - dAB * cP) / (dAB * cM)
            var terms = new RadicalTerm[12];
            int idx = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    terms[idx++] = MultiplyTerms(trProj[i], cM[j]);
            for (int j = 0; j < 3; ++j)
                terms[idx++] = cP[j].IsZero ? RadicalTerm.Zero : new RadicalTerm(-(dAB * cP[j].Coeff), cP[j].Radicand, cP[j].SourcePlane);

            ExactSignResult tSign = RadicalSumSign(terms, 12, maxRadicalBits);
            if (tSign == ExactSignResult.Undecidable || tSign == ExactSignResult.Zero) return tSign;
            int finalSign = (int)tSign * (dAB.Sign * cutEvent.SignM);
            return finalSign > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact comparison of <c>sigma(a)</c> against <c>sigma(b)</c> along <paramref name="edgePlane"/>
        /// for two arbitrary <see cref="ExactNodeRef"/> endpoints (used to determine orientation along horizontal ridges/truncation arcs).
        /// </summary>
        internal static ExactSignResult CompareExactNodesAlongEdge(
            in ExactNodeRef a,
            in ExactNodeRef b,
            RoofPlane edgePlane,
            int maxRadicalBits)
        {
            if (b.Kind == ExactNodeKind.Event)
                return CompareExactNodeAlongEdge(a, b.Event, edgePlane, maxRadicalBits);
            if (a.Kind == ExactNodeKind.Event) {
                ExactSignResult r = CompareExactNodeAlongEdge(b, a.Event, edgePlane, maxRadicalBits);
                return r == ExactSignResult.Positive ? ExactSignResult.Negative : r == ExactSignResult.Negative ? ExactSignResult.Positive : r;
            }

            ExactDyadic ae = edgePlane.ExactA, be = edgePlane.ExactB;
            if (a.Kind == ExactNodeKind.Input && b.Kind == ExactNodeKind.Input) {
                ExactDyadic sa = be * ExactDyadic.Of(a.InputNormPos.x) - ae * ExactDyadic.Of(a.InputNormPos.y);
                ExactDyadic sb = be * ExactDyadic.Of(b.InputNormPos.x) - ae * ExactDyadic.Of(b.InputNormPos.y);
                int s = (sa - sb).Sign;
                return s > 0 ? ExactSignResult.Positive : s < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }

            ExactInterval ivA = a.Kind == ExactNodeKind.Input
                ? ExactInterval.Of(a.InputNormPos.x) * edgePlane.iB - ExactInterval.Of(a.InputNormPos.y) * edgePlane.iA
                : VertexProjectionAtTimeInterval(a.TruncPlaneA, a.TruncPlaneB, ExactInterval.Of(a.TruncTimeNorm), edgePlane.iA, edgePlane.iB, out _);
            ExactInterval ivB = b.Kind == ExactNodeKind.Input
                ? ExactInterval.Of(b.InputNormPos.x) * edgePlane.iB - ExactInterval.Of(b.InputNormPos.y) * edgePlane.iA
                : VertexProjectionAtTimeInterval(b.TruncPlaneA, b.TruncPlaneB, ExactInterval.Of(b.TruncTimeNorm), edgePlane.iA, edgePlane.iB, out _);
            int sIv = (ivA - ivB).Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            ExactDyadic denA = a.Kind == ExactNodeKind.Input ? new ExactDyadic(BigInteger.One, 0) : Det2Exact(a.TruncPlaneA, a.TruncPlaneB);
            ExactDyadic denB = b.Kind == ExactNodeKind.Input ? new ExactDyadic(BigInteger.One, 0) : Det2Exact(b.TruncPlaneA, b.TruncPlaneB);
            if (denA.Sign == 0 || denB.Sign == 0) return ExactSignResult.Undecidable;

            RadicalTerm[] numA;
            if (a.Kind == ExactNodeKind.Input)
                numA = new[] { new RadicalTerm(be * ExactDyadic.Of(a.InputNormPos.x) - ae * ExactDyadic.Of(a.InputNormPos.y), BigInteger.One), RadicalTerm.Zero, RadicalTerm.Zero };
            else
                BuildTruncationProjected(a.TruncPlaneA, a.TruncPlaneB, a.TruncTimeNorm, ae, be, out numA);

            RadicalTerm[] numB;
            if (b.Kind == ExactNodeKind.Input)
                numB = new[] { new RadicalTerm(be * ExactDyadic.Of(b.InputNormPos.x) - ae * ExactDyadic.Of(b.InputNormPos.y), BigInteger.One), RadicalTerm.Zero, RadicalTerm.Zero };
            else
                BuildTruncationProjected(b.TruncPlaneA, b.TruncPlaneB, b.TruncTimeNorm, ae, be, out numB);

            var terms = new RadicalTerm[6];
            for (int i = 0; i < 3; ++i) {
                terms[i] = numA[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(denB * numA[i].Coeff, numA[i].Radicand, numA[i].SourcePlane);
                terms[3 + i] = numB[i].IsZero ? RadicalTerm.Zero : new RadicalTerm(-(denA * numB[i].Coeff), numB[i].Radicand, numB[i].SourcePlane);
            }
            ExactSignResult ns = RadicalSumSign(terms, 6, maxRadicalBits);
            if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
            return ((int)ns * (denA.Sign * denB.Sign)) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        static void BuildTruncationProjected(
            RoofPlane pA, RoofPlane pB, double tNorm,
            ExactDyadic ae, ExactDyadic be,
            out RadicalTerm[] projTerms)
        {
            ExactDyadic td = ExactDyadic.Of(tNorm);
            ExactDyadic cA = td * (be * pB.ExactB + ae * pB.ExactA);
            ExactDyadic cB = -(td * (be * pA.ExactB + ae * pA.ExactA));
            ExactDyadic cConst = be * (pB.ExactC * pA.ExactB - pA.ExactC * pB.ExactB)
                               - ae * (pA.ExactC * pB.ExactA - pB.ExactC * pA.ExactA);
            projTerms = new RadicalTerm[3];
            projTerms[0] = pA.ScaleL(cA);
            projTerms[1] = pB.ScaleL(cB);
            projTerms[2] = new RadicalTerm(cConst, BigInteger.One);
        }

        /// <summary>
        /// Exact comparison of node time <c>t(node)</c> against <c>t(ev)</c>.
        /// </summary>
        internal static ExactSignResult CompareExactNodeTimeToEvent(
            in ExactNodeRef node,
            in EventTriple ev,
            int maxRadicalBits)
        {
            if (node.Kind == ExactNodeKind.Event)
                return CompareEventTimes(node.Event, ev, maxRadicalBits);
            double tNode = node.Kind == ExactNodeKind.Input ? 0.0 : node.TruncTimeNorm;
            ExactSignResult evVsNode = CompareEventTimeToDouble(ev, tNode, maxRadicalBits);
            if (evVsNode == ExactSignResult.Positive) return ExactSignResult.Negative;
            if (evVsNode == ExactSignResult.Negative) return ExactSignResult.Positive;
            return evVsNode;
        }

        /// <summary>
        /// Computes the exact intersection <see cref="CutHitExact"/> of the vertical ray <c>sigma = sigma(cutEvent)</c>
        /// with a boundary arc of <paramref name="edgePlane"/> (either a truncation edge at <paramref name="truncTimeNorm"/>
        /// or a bisector/ridge/vertical arc shared with <paramref name="otherPlane"/>), and certifies strictly that
        /// <c>t_hit &gt; t(cutEvent)</c>.
        /// </summary>
        internal static bool TryCreateCutHitOnArc(
            in EventTriple cutEvent,
            RoofPlane edgePlane,
            RoofPlane otherPlane,
            bool isTruncation,
            double truncTimeNorm,
            int maxRadicalBits,
            out CutHitExact hit,
            out bool undecidable)
        {
            hit = default(CutHitExact);
            undecidable = false;

            if (isTruncation) {
                ExactSignResult cmpCut = CompareEventTimeToDouble(cutEvent, truncTimeNorm, maxRadicalBits);
                if (cmpCut == ExactSignResult.Undecidable) { undecidable = true; return false; }
                if (cmpCut != ExactSignResult.Negative) return false;
                hit = new CutHitExact(true, cutEvent, edgePlane, null, truncTimeNorm, ExactInterval.Of(truncTimeNorm), 1);
                return true;
            }

            if (otherPlane == null) return false;

            ExactDyadic ae = edgePlane.ExactA, be = edgePlane.ExactB, ce = edgePlane.ExactC;
            ExactDyadic ak = otherPlane.ExactA, bk = otherPlane.ExactB, ck = otherPlane.ExactC;
            ExactDyadic l2e = ae * ae + be * be;
            ExactDyadic dotEK = ae * ak + be * bk;
            ExactDyadic detEK = ae * bk - be * ak;

            // K_ek = dot_ek * L_e - L_e^2 * L_k
            var kTerms = new RadicalTerm[2];
            kTerms[0] = edgePlane.ScaleL(dotEK);
            kTerms[1] = otherPlane.ScaleL(-l2e);
            ExactSignResult signK = RadicalSumSign(kTerms, 2, maxRadicalBits);
            if (signK == ExactSignResult.Undecidable) { undecidable = true; return false; }
            if (signK == ExactSignResult.Zero) return false;

            ComputeEventXY(cutEvent, out ExactInterval cutX, out ExactInterval cutY);
            ExactInterval iDot = edgePlane.iA * otherPlane.iA + edgePlane.iB * otherPlane.iB;
            ExactInterval iL2 = ExactInterval.Square(edgePlane.iA) + ExactInterval.Square(edgePlane.iB);
            ExactInterval iDet = edgePlane.iA * otherPlane.iB - edgePlane.iB * otherPlane.iA;
            ExactInterval iK = iDot * edgePlane.iL - iL2 * otherPlane.iL;
            ExactInterval iSigma = cutX * edgePlane.iB - cutY * edgePlane.iA;
            ExactInterval tIv = (iDot * edgePlane.iC - iL2 * otherPlane.iC + iDet * iSigma) / iK;

            // Certify strictly t_hit > t(cutEvent) via 5-term exact test:
            //   t_hit - t(cutEvent) = (N_t - N_star * K_ek) / (K_ek * M_star)
            int sIv = (tIv - cutEvent.TimeInterval).Sign();
            if (sIv == -1 || sIv == 0) return false;
            if (sIv != 1) {
                var ntTerms = new RadicalTerm[3];
                BuildCutHitNt(cutEvent, edgePlane, otherPlane, dotEK, l2e, detEK, ntTerms);
                ExactDyadic nStar = Det3NExact(cutEvent.Pi, cutEvent.Pj, cutEvent.Pk);
                var diffTerms = new RadicalTerm[5];
                diffTerms[0] = ntTerms[0];
                diffTerms[1] = ntTerms[1];
                diffTerms[2] = ntTerms[2];
                diffTerms[3] = edgePlane.ScaleL(-(nStar * dotEK));
                diffTerms[4] = otherPlane.ScaleL(nStar * l2e);
                ExactSignResult ds = RadicalSumSign(diffTerms, 5, maxRadicalBits);
                if (ds == ExactSignResult.Undecidable) { undecidable = true; return false; }
                if (ds == ExactSignResult.Zero) return false;
                int finalSign = (int)ds * ((int)signK * cutEvent.SignM);
                if (finalSign <= 0) return false;
            }

            hit = new CutHitExact(false, cutEvent, edgePlane, otherPlane, 0.0, tIv, (int)signK);
            return true;
        }

        static void BuildCutHitNt(
            in EventTriple cutEvent,
            RoofPlane edgePlane,
            RoofPlane otherPlane,
            ExactDyadic dotEK, ExactDyadic l2e, ExactDyadic detEK,
            RadicalTerm[] ntTerms)
        {
            ExactDyadic cScale = dotEK * edgePlane.ExactC - l2e * otherPlane.ExactC;
            RoofPlane[] ps = { cutEvent.Pi, cutEvent.Pj, cutEvent.Pk };
            for (int i = 0; i < 3; ++i) {
                ExactDyadic dM = i == 0 ? Det2Exact(cutEvent.Pj, cutEvent.Pk)
                               : i == 1 ? Det2Exact(cutEvent.Pk, cutEvent.Pi)
                               : Det2Exact(cutEvent.Pi, cutEvent.Pj);
                ExactDyadic xC = i == 0 ? (cutEvent.Pj.ExactB * cutEvent.Pk.ExactC - cutEvent.Pk.ExactB * cutEvent.Pj.ExactC)
                               : i == 1 ? (cutEvent.Pk.ExactB * cutEvent.Pi.ExactC - cutEvent.Pi.ExactB * cutEvent.Pk.ExactC)
                               : (cutEvent.Pi.ExactB * cutEvent.Pj.ExactC - cutEvent.Pj.ExactB * cutEvent.Pi.ExactC);
                ExactDyadic yC = i == 0 ? (cutEvent.Pj.ExactC * cutEvent.Pk.ExactA - cutEvent.Pk.ExactC * cutEvent.Pj.ExactA)
                               : i == 1 ? (cutEvent.Pk.ExactC * cutEvent.Pi.ExactA - cutEvent.Pi.ExactC * cutEvent.Pk.ExactA)
                               : (cutEvent.Pi.ExactC * cutEvent.Pj.ExactA - cutEvent.Pj.ExactC * cutEvent.Pi.ExactA);
                ExactDyadic pCoeff = edgePlane.ExactB * xC - edgePlane.ExactA * yC;
                ntTerms[i] = ps[i].ScaleL(cScale * dM + detEK * pCoeff);
            }
        }

        static void BuildCutHitKAndDen(
            in CutHitExact hit,
            out RadicalTerm[] kTerms,
            out RadicalTerm[] ntTerms,
            out RadicalTerm[] mTerms)
        {
            RoofPlane e = hit.EdgePlane, k = hit.OtherPlane;
            ExactDyadic ae = e.ExactA, be = e.ExactB;
            ExactDyadic l2e = ae * ae + be * be;
            ExactDyadic dotEK = ae * k.ExactA + be * k.ExactB;
            ExactDyadic detEK = ae * k.ExactB - be * k.ExactA;
            kTerms = new RadicalTerm[2];
            kTerms[0] = e.ScaleL(dotEK);
            kTerms[1] = k.ScaleL(-l2e);
            ntTerms = new RadicalTerm[3];
            BuildCutHitNt(hit.CutEvent, e, k, dotEK, l2e, detEK, ntTerms);
            var pDummy = new RadicalTerm[3];
            mTerms = new RadicalTerm[3];
            BuildProjectedAndM(hit.CutEvent, ae, be, pDummy, mTerms);
        }

        /// <summary>
        /// Exact comparison of <c>t(hit)</c> against <c>t(node)</c>.
        /// </summary>
        internal static ExactSignResult CompareCutHitToNodeTime(
            in CutHitExact hit,
            in ExactNodeRef node,
            int maxRadicalBits)
        {
            if (hit.IsTruncation) {
                if (node.Kind == ExactNodeKind.Truncation) {
                    int c = hit.TruncTimeNorm.CompareTo(node.TruncTimeNorm);
                    return c > 0 ? ExactSignResult.Positive : c < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
                }
                if (node.Kind == ExactNodeKind.Input)
                    return hit.TruncTimeNorm > 0.0 ? ExactSignResult.Positive : ExactSignResult.Zero;
                ExactSignResult evVsT = CompareEventTimeToDouble(node.Event, hit.TruncTimeNorm, maxRadicalBits);
                return evVsT == ExactSignResult.Positive ? ExactSignResult.Negative : evVsT == ExactSignResult.Negative ? ExactSignResult.Positive : evVsT;
            }

            ExactInterval nodeTIv = node.Kind == ExactNodeKind.Input ? ExactInterval.Of(0.0)
                                  : node.Kind == ExactNodeKind.Truncation ? ExactInterval.Of(node.TruncTimeNorm)
                                  : node.Event.TimeInterval;
            int sIv = (hit.TimeInterval - nodeTIv).Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            BuildCutHitKAndDen(hit, out RadicalTerm[] kTerms, out RadicalTerm[] ntTerms, out RadicalTerm[] mTerms);
            int denSign = hit.SignK * hit.CutEvent.SignM;

            if (node.Kind == ExactNodeKind.Input || node.Kind == ExactNodeKind.Truncation) {
                double tVal = node.Kind == ExactNodeKind.Input ? 0.0 : node.TruncTimeNorm;
                ExactDyadic tDy = ExactDyadic.Of(tVal);
                var terms = new RadicalTerm[9];
                int idx = 0;
                for (int i = 0; i < 3; ++i) terms[idx++] = ntTerms[i];
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < 3; ++j) {
                        RadicalTerm prod = MultiplyTerms(kTerms[i], mTerms[j]);
                        terms[idx++] = prod.IsZero || tDy.Sign == 0
                            ? RadicalTerm.Zero
                            : new RadicalTerm(-(tDy * prod.Coeff), prod.Radicand);
                    }
                ExactSignResult ns = RadicalSumSign(terms, 9, maxRadicalBits);
                if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
                return ((int)ns * denSign) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            ExactDyadic nV = Det3NExact(node.Event.Pi, node.Event.Pj, node.Event.Pk);
            var mvTerms = new RadicalTerm[3];
            mvTerms[0] = node.Event.Pi.ScaleL(Det2Exact(node.Event.Pj, node.Event.Pk));
            mvTerms[1] = node.Event.Pj.ScaleL(Det2Exact(node.Event.Pk, node.Event.Pi));
            mvTerms[2] = node.Event.Pk.ScaleL(Det2Exact(node.Event.Pi, node.Event.Pj));

            var diff15 = new RadicalTerm[15];
            int kIdx = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    diff15[kIdx++] = MultiplyTerms(ntTerms[i], mvTerms[j]);
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 3; ++j) {
                    RadicalTerm prod = MultiplyTerms(kTerms[i], mTerms[j]);
                    diff15[kIdx++] = prod.IsZero || nV.Sign == 0
                        ? RadicalTerm.Zero
                        : new RadicalTerm(-(nV * prod.Coeff), prod.Radicand);
                }
            ExactSignResult evSign = RadicalSumSign(diff15, 15, maxRadicalBits);
            if (evSign == ExactSignResult.Undecidable || evSign == ExactSignResult.Zero) return evSign;
            return ((int)evSign * (denSign * node.Event.SignM)) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Exact comparison of <c>t(a)</c> against <c>t(b)</c> for two <see cref="CutHitExact"/> hits
        /// (handles both same-cutEvent 12-term fast path and distinct-cutEvent 36-term general path, plus truncation hits).
        /// </summary>
        internal static ExactSignResult CompareCutHitTimes(
            in CutHitExact a,
            in CutHitExact b,
            int maxRadicalBits)
        {
            if (a.IsTruncation && b.IsTruncation) {
                int c = a.TruncTimeNorm.CompareTo(b.TruncTimeNorm);
                return c > 0 ? ExactSignResult.Positive : c < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;
            }
            if (b.IsTruncation)
                return CompareCutHitToNodeTime(a, ExactNodeRef.FromTruncation(null, null, b.TruncTimeNorm), maxRadicalBits);
            if (a.IsTruncation) {
                ExactSignResult r = CompareCutHitToNodeTime(b, ExactNodeRef.FromTruncation(null, null, a.TruncTimeNorm), maxRadicalBits);
                return r == ExactSignResult.Positive ? ExactSignResult.Negative : r == ExactSignResult.Negative ? ExactSignResult.Positive : r;
            }

            int sIv = (a.TimeInterval - b.TimeInterval).Sign();
            if (sIv != 2)
                return sIv > 0 ? ExactSignResult.Positive : sIv < 0 ? ExactSignResult.Negative : ExactSignResult.Zero;

            BuildCutHitKAndDen(a, out RadicalTerm[] kA, out RadicalTerm[] ntA, out RadicalTerm[] mA);
            BuildCutHitKAndDen(b, out RadicalTerm[] kB, out RadicalTerm[] ntB, out RadicalTerm[] mB);

            bool sameCut = a.CutEvent.Pi.Id == b.CutEvent.Pi.Id &&
                           a.CutEvent.Pj.Id == b.CutEvent.Pj.Id &&
                           a.CutEvent.Pk.Id == b.CutEvent.Pk.Id;
            if (sameCut) {
                var terms12 = new RadicalTerm[12];
                int idx = 0;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 2; ++j) {
                        terms12[idx++] = MultiplyTerms(ntA[i], kB[j]);
                        terms12[idx++] = MultiplyTermsNeg(ntB[i], kA[j]);
                    }
                ExactSignResult ns = RadicalSumSign(terms12, 12, maxRadicalBits);
                if (ns == ExactSignResult.Undecidable || ns == ExactSignResult.Zero) return ns;
                int dSign = a.SignK * b.SignK * a.CutEvent.SignM;
                return ((int)ns * dSign) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
            }

            var denA = new RadicalTerm[6];
            var denB = new RadicalTerm[6];
            int di = 0;
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 3; ++j) {
                    denA[di] = MultiplyTerms(kA[i], mA[j]);
                    denB[di] = MultiplyTerms(kB[i], mB[j]);
                    di++;
                }

            var terms36 = new RadicalTerm[36];
            int ti = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 6; ++j) {
                    terms36[ti++] = MultiplyTerms(ntA[i], denB[j]);
                    terms36[ti++] = MultiplyTermsNeg(ntB[i], denA[j]);
                }
            ExactSignResult gSign = RadicalSumSign(terms36, 36, maxRadicalBits);
            if (gSign == ExactSignResult.Undecidable || gSign == ExactSignResult.Zero) return gSign;
            int gDenSign = (a.SignK * a.CutEvent.SignM) * (b.SignK * b.CutEvent.SignM);
            return ((int)gSign * gDenSign) > 0 ? ExactSignResult.Positive : ExactSignResult.Negative;
        }

        /// <summary>
        /// Rounds the exact world position <c>(x_q, y_q)</c> and time <c>t_q</c> of a <see cref="CutHitExact"/>
        /// in a single IEEE-754 rounding directly at the world exponent (100% <c>2^k</c> bit-identical).
        /// </summary>
        internal static bool TryRoundCutHitPosition(
            in CutHitExact hit,
            in NormalizedFrame frame,
            double maxTimeWorld,
            int maxRadicalBits,
            out Vector2d worldPos,
            out double worldTime)
        {
            worldPos = Vector2d.Zero;
            worldTime = double.NaN;

            RoofPlane e = hit.EdgePlane;
            ExactDyadic ae = e.ExactA, be = e.ExactB, ce = e.ExactC;
            ExactDyadic l2e = ae * ae + be * be;

            RoofPlane p0 = hit.CutEvent.Pi, p1 = hit.CutEvent.Pj, p2 = hit.CutEvent.Pk;
            RoofPlane[] ps = { p0, p1, p2 };
            ExactDyadic[] dM = { Det2Exact(p1, p2), Det2Exact(p2, p0), Det2Exact(p0, p1) };
            ExactDyadic[] xC = {
                p1.ExactB * p2.ExactC - p2.ExactB * p1.ExactC,
                p2.ExactB * p0.ExactC - p0.ExactB * p2.ExactC,
                p0.ExactB * p1.ExactC - p1.ExactB * p0.ExactC
            };
            ExactDyadic[] yC = {
                p1.ExactC * p2.ExactA - p2.ExactC * p1.ExactA,
                p2.ExactC * p0.ExactA - p0.ExactC * p2.ExactA,
                p0.ExactC * p1.ExactA - p1.ExactC * p0.ExactA
            };
            ExactDyadic[] pCoeff = {
                be * xC[0] - ae * yC[0],
                be * xC[1] - ae * yC[1],
                be * xC[2] - ae * yC[2]
            };

            if (hit.IsTruncation) {
                worldTime = maxTimeWorld;
                ExactDyadic tDy = ExactDyadic.Of(hit.TruncTimeNorm);
                var denTerms = new RadicalTerm[3];
                var xTerms = new RadicalTerm[6];
                var yTerms = new RadicalTerm[6];
                RadicalTerm eUnit = e.ScaleL(new ExactDyadic(BigInteger.One, 0));
                for (int i = 0; i < 3; ++i) {
                    denTerms[i] = ps[i].ScaleL(l2e * dM[i]);
                    xTerms[i] = MultiplyTerms(eUnit, ps[i].ScaleL(ae * tDy * dM[i]));
                    xTerms[3 + i] = ps[i].ScaleL(be * pCoeff[i] - ae * ce * dM[i]);
                    yTerms[i] = MultiplyTerms(eUnit, ps[i].ScaleL(be * tDy * dM[i]));
                    yTerms[3 + i] = ps[i].ScaleL(-(ae * pCoeff[i]) - be * ce * dM[i]);
                }
                if (!TryRoundRadicalRatioToDouble(xTerms, 6, denTerms, 3, frame.OriginX, frame.Exp1, frame.Exp0, maxRadicalBits, out double wx))
                    return false;
                if (!TryRoundRadicalRatioToDouble(yTerms, 6, denTerms, 3, frame.OriginY, frame.Exp1, frame.Exp0, maxRadicalBits, out double wy))
                    return false;
                worldPos = new Vector2d(wx, wy);
                return true;
            }

            RoofPlane k = hit.OtherPlane;
            ExactDyadic ak = k.ExactA, bk = k.ExactB, ck = k.ExactC;
            ExactDyadic dotEK = ae * ak + be * bk;
            ExactDyadic detEK = ae * bk - be * ak;

            RadicalTerm eUnitL = e.ScaleL(new ExactDyadic(BigInteger.One, 0));
            RadicalTerm kUnitL = k.ScaleL(new ExactDyadic(BigInteger.One, 0));
            var kFactor = new RadicalTerm[] { e.ScaleL(dotEK), k.ScaleL(-l2e) };

            var denQ = new RadicalTerm[6];
            var ntQ = new RadicalTerm[3];
            var xQ = new RadicalTerm[6];
            var yQ = new RadicalTerm[6];

            ExactDyadic cScale = dotEK * ce - l2e * ck;
            for (int i = 0; i < 3; ++i) {
                RadicalTerm mT = ps[i].ScaleL(dM[i]);
                denQ[i] = MultiplyTerms(kFactor[0], mT);
                denQ[3 + i] = MultiplyTerms(kFactor[1], mT);

                ntQ[i] = ps[i].ScaleL(cScale * dM[i] + detEK * pCoeff[i]);

                xQ[i] = MultiplyTerms(eUnitL, ps[i].ScaleL(bk * pCoeff[i] - ae * ck * dM[i]));
                xQ[3 + i] = MultiplyTerms(kUnitL, ps[i].ScaleL(-(be * pCoeff[i] - ae * ce * dM[i])));

                yQ[i] = MultiplyTerms(eUnitL, ps[i].ScaleL(-(ak * pCoeff[i]) - be * ck * dM[i]));
                yQ[3 + i] = MultiplyTerms(kUnitL, ps[i].ScaleL(ae * pCoeff[i] + be * ce * dM[i]));
            }

            if (!TryRoundRadicalRatioToDouble(ntQ, 3, denQ, 6, 0.0, frame.Exp1, frame.Exp0, maxRadicalBits, out worldTime))
                return false;
            if (!TryRoundRadicalRatioToDouble(xQ, 6, denQ, 6, frame.OriginX, frame.Exp1, frame.Exp0, maxRadicalBits, out double rwx))
                return false;
            if (!TryRoundRadicalRatioToDouble(yQ, 6, denQ, 6, frame.OriginY, frame.Exp1, frame.Exp0, maxRadicalBits, out double rwy))
                return false;

            worldPos = new Vector2d(rwx, rwy);
            return true;
        }
    }
}
