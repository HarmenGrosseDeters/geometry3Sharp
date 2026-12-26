using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

// Path section: intersecting a triangle with the panel of one path segment
namespace gs
{
    public partial class PathSection
    {
        static void IntersectTriangleWithPanel(
            int tid, Vector3d v0, Vector3d v1, Vector3d v2,
            int pathSegIndex, Vector2d A, Vector2d B,
            List<PendingSegment> output,
            ref long exactFallbacks)
        {
            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            Vector2d p2 = new Vector2d(v2.x, v2.y);

            int s0 = ExactPredicates.Orient2d(A, B, p0);
            int s1 = ExactPredicates.Orient2d(A, B, p1);
            int s2 = ExactPredicates.Orient2d(A, B, p2);

            // Case 0: strictly on one side of the vertical plane.
            if ((s0 > 0 && s1 > 0 && s2 > 0) || (s0 < 0 && s1 < 0 && s2 < 0))
                return;

            // Case 4: all 3 vertices lie in the curtain plane (coplanar vertical triangle).
            if (s0 == 0 && s1 == 0 && s2 == 0) {
                HandleCoplanarTriangle(tid, v0, v1, v2, A, B, output);
                return;
            }

            // Count zeros and check for transverse crossing.
            bool hasPos = (s0 > 0) || (s1 > 0) || (s2 > 0);
            bool hasNeg = (s0 < 0) || (s1 < 0) || (s2 < 0);

            // Case 1: transverse crossing (vertices strictly on both sides).
            if (hasPos && hasNeg) {
                HandleTransverseCrossing(tid, v0, v1, v2, s0, s1, s2, A, B, output, ref exactFallbacks);
                return;
            }

            // Remaining cases: vertices on plane + remaining vertex/vertices strictly on ONE side.
            int zeroCount = (s0 == 0 ? 1 : 0) + (s1 == 0 ? 1 : 0) + (s2 == 0 ? 1 : 0);

            // Case 2: exactly 1 vertex in curtain, other 2 strictly on the same side.
            if (zeroCount == 1) {
                Vector3d zv = (s0 == 0) ? v0 : ((s1 == 0) ? v1 : v2);
                Vector2d zp = new Vector2d(zv.x, zv.y);
                int bucket = ClassifyVertexParam(zp, A, B);
                if (bucket < BucketZero || bucket > BucketOne)
                    return;
                CurtainParam t = MakeVertexParam(zp, bucket, A, B);
                CurtainHeight h = CurtainHeight.FromExactDouble(zv.z);
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.VertexInCurtain,
                    T0 = t, T1 = t,
                    H0 = h, H1 = h,
                    SameT = true,
                    SameH = true
                });
                return;
            }

            // Case 3: exactly 2 vertices in curtain, 3rd strictly off plane.
            Vector3d ea, eb;
            if (s0 != 0) { ea = v1; eb = v2; }
            else if (s1 != 0) { ea = v0; eb = v2; }
            else { ea = v0; eb = v1; }
            HandleEdgeInCurtain(tid, ea, eb, A, B, output);
        }

        static void HandleTransverseCrossing(
            int tid,
            Vector3d v0, Vector3d v1, Vector3d v2,
            int s0, int s1, int s2,
            Vector2d A, Vector2d B,
            List<PendingSegment> output,
            ref long exactFallbacks)
        {
            // Determine the two crossing points Qa and Qb on the vertical plane AB.
            int bucketA, bucketB;
            CurtainParam paramA = default(CurtainParam), paramB = default(CurtainParam);
            CurtainHeight heightA = default(CurtainHeight), heightB = default(CurtainHeight);

            if (s0 == 0 || s1 == 0 || s2 == 0) {
                // (0, +1, -1): 1 vertex on plane + opposite edge crossing.
                Vector3d zv, pv, nv;
                int sp, sn;
                if (s0 == 0) { zv = v0; pv = v1; sp = s1; nv = v2; sn = s2; }
                else if (s1 == 0) { zv = v1; pv = v0; sp = s0; nv = v2; sn = s2; }
                else { zv = v2; pv = v0; sp = s0; nv = v1; sn = s1; }

                Vector2d zp = new Vector2d(zv.x, zv.y);
                bucketA = ClassifyVertexParam(zp, A, B);
                if (bucketA >= BucketZero && bucketA <= BucketOne) {
                    paramA = MakeVertexParam(zp, bucketA, A, B);
                    heightA = CurtainHeight.FromExactDouble(zv.z);
                }

                ClassifyAndBuildEdgeCrossing(pv, sp, nv, sn, A, B, out bucketB, out paramB, out heightB, ref exactFallbacks);
            } else {
                // (+1, +1, -1) or (-1, -1, +1): 1 alone vertex vs 2 vertices on the opposite side.
                Vector3d alone, o1, o2;
                int sAlone, sO1, sO2;
                if ((s0 > 0) != (s1 > 0) && (s0 > 0) != (s2 > 0)) {
                    alone = v0; sAlone = s0; o1 = v1; sO1 = s1; o2 = v2; sO2 = s2;
                } else if ((s1 > 0) != (s0 > 0) && (s1 > 0) != (s2 > 0)) {
                    alone = v1; sAlone = s1; o1 = v0; sO1 = s0; o2 = v2; sO2 = s2;
                } else {
                    alone = v2; sAlone = s2; o1 = v0; sO1 = s0; o2 = v1; sO2 = s1;
                }

                ClassifyAndBuildEdgeCrossing(alone, sAlone, o1, sO1, A, B, out bucketA, out paramA, out heightA, ref exactFallbacks);
                ClassifyAndBuildEdgeCrossing(alone, sAlone, o2, sO2, A, B, out bucketB, out paramB, out heightB, ref exactFallbacks);
            }

            // Quick reject: both strictly below 0 or both strictly above 1.
            if ((bucketA == BucketBelow && bucketB == BucketBelow) ||
                (bucketA == BucketAbove && bucketB == BucketAbove))
                return;

            // Check whether the triangle is vertical in plan (t_a == t_b iff Orient2d(v0, v1, v2) == 0).
            Vector2d p0 = new Vector2d(v0.x, v0.y);
            Vector2d p1 = new Vector2d(v1.x, v1.y);
            Vector2d p2 = new Vector2d(v2.x, v2.y);
            int triOrient = ExactPredicates.Orient2d(p0, p1, p2);
            if (triOrient == 0) {
                // Vertical triangle crossing transversely at a single parameter t* (bucketA == bucketB in [0, 1]).
                int hCmp = CompareHeight(heightA, heightB, A, B);
                if (hCmp == 0) {
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.PointTouch,
                        T0 = paramA, T1 = paramA,
                        H0 = heightA, H1 = heightA,
                        SameT = true,
                        SameH = true
                    });
                } else {
                    CurtainHeight hLo = hCmp < 0 ? heightA : heightB;
                    CurtainHeight hHi = hCmp < 0 ? heightB : heightA;
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.VerticalCrossing,
                        T0 = paramA, T1 = paramA,
                        H0 = hLo, H1 = hHi,
                        SameT = true,
                        SameH = false
                    });
                }
                return;
            }

            // Non-vertical triangle: guaranteed exact t_a != t_b.
            // Touch only at panel start t = 0 (one == 0, other < 0) or panel end t = 1 (one == 1, other > 1).
            if ((bucketA == BucketZero && bucketB == BucketBelow) ||
                (bucketB == BucketZero && bucketA == BucketBelow)) {
                CurtainParam ptT = CurtainParam.Zero;
                CurtainHeight ptH = (bucketA == BucketZero) ? heightA : heightB;
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = ptT, T1 = ptT,
                    H0 = ptH, H1 = ptH,
                    SameT = true,
                    SameH = true
                });
                return;
            }
            if ((bucketA == BucketOne && bucketB == BucketAbove) ||
                (bucketB == BucketOne && bucketA == BucketAbove)) {
                CurtainParam ptT = CurtainParam.One;
                CurtainHeight ptH = (bucketA == BucketOne) ? heightA : heightB;
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = ptT, T1 = ptT,
                    H0 = ptH, H1 = ptH,
                    SameT = true,
                    SameH = true
                });
                return;
            }

            // Strictly positive-length crossing segment clipped to [0, 1]: exact t0 < t1.
            CurtainParam tLo, tHi;
            CurtainHeight hStart, hEnd;

            if (bucketA < bucketB) {
                tLo = bucketA == BucketBelow ? CurtainParam.Zero : paramA;
                hStart = bucketA == BucketBelow ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, A) : heightA;
                tHi = bucketB == BucketAbove ? CurtainParam.One : paramB;
                hEnd = bucketB == BucketAbove ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, B) : heightB;
            } else if (bucketB < bucketA) {
                tLo = bucketB == BucketBelow ? CurtainParam.Zero : paramB;
                hStart = bucketB == BucketBelow ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, A) : heightB;
                tHi = bucketA == BucketAbove ? CurtainParam.One : paramA;
                hEnd = bucketA == BucketAbove ? EvaluateTriangleHeightAtPointExact(v0, v1, v2, B) : heightA;
            } else {
                // Both strictly inside (0, 1) and t_a != t_b.
                int cmp = CompareParam(paramA, paramB, A, B);
                if (cmp < 0) {
                    tLo = paramA; hStart = heightA;
                    tHi = paramB; hEnd = heightB;
                } else {
                    tLo = paramB; hStart = heightB;
                    tHi = paramA; hEnd = heightA;
                }
            }

            output.Add(new PendingSegment {
                TriangleId = tid,
                Kind = PathSectionSegmentKind.Crossing,
                T0 = tLo, T1 = tHi,
                H0 = hStart, H1 = hEnd,
                SameT = false,
                SameH = false
            });
        }

        static void HandleEdgeInCurtain(
            int tid, Vector3d va, Vector3d vb,
            Vector2d A, Vector2d B,
            List<PendingSegment> output)
        {
            // Canonicalize edge orientation by (u, v, h) so adjacent triangles agree bit-for-bit.
            if (CompareUVH(va, vb) > 0) {
                Vector3d tmp = va; va = vb; vb = tmp;
            }

            Vector2d pa = new Vector2d(va.x, va.y);
            Vector2d pb = new Vector2d(vb.x, vb.y);
            int ba = ClassifyVertexParam(pa, A, B);
            int bb = ClassifyVertexParam(pb, A, B);

            if ((ba == BucketBelow && bb == BucketBelow) ||
                (ba == BucketAbove && bb == BucketAbove))
                return;

            // Vertical edge or coincident vertices in curtain (pa == pb).
            if (pa.x == pb.x && pa.y == pb.y) {
                CurtainParam t = MakeVertexParam(pa, ba, A, B);
                if (va.z == vb.z) {
                    CurtainHeight h = CurtainHeight.FromExactDouble(va.z);
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.PointTouch,
                        T0 = t, T1 = t,
                        H0 = h, H1 = h,
                        SameT = true,
                        SameH = true
                    });
                } else {
                    double hLo = va.z < vb.z ? va.z : vb.z;
                    double hHi = va.z < vb.z ? vb.z : va.z;
                    output.Add(new PendingSegment {
                        TriangleId = tid,
                        Kind = PathSectionSegmentKind.EdgeInCurtain,
                        T0 = t, T1 = t,
                        H0 = CurtainHeight.FromExactDouble(hLo),
                        H1 = CurtainHeight.FromExactDouble(hHi),
                        SameT = true,
                        SameH = false
                    });
                }
                return;
            }

            // Order endpoints along the path direction A -> B (strictly increasing t).
            if (ComparePointsAlongLine(pa, pb, A, B) > 0) {
                Vector3d tv = va; va = vb; vb = tv;
                Vector2d tp = pa; pa = pb; pb = tp;
                int tb = ba; ba = bb; bb = tb;
            }

            // Touches only at t = 0 or t = 1.
            if (bb == BucketZero) {
                CurtainParam t0 = CurtainParam.Zero;
                CurtainHeight h = CurtainHeight.FromExactDouble(vb.z);
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = t0, T1 = t0,
                    H0 = h, H1 = h,
                    SameT = true,
                    SameH = true
                });
                return;
            }
            if (ba == BucketOne) {
                CurtainParam t1 = CurtainParam.One;
                CurtainHeight h = CurtainHeight.FromExactDouble(va.z);
                output.Add(new PendingSegment {
                    TriangleId = tid,
                    Kind = PathSectionSegmentKind.PointTouch,
                    T0 = t1, T1 = t1,
                    H0 = h, H1 = h,
                    SameT = true,
                    SameH = true
                });
                return;
            }

            // Non-degenerate clipped 1D segment along the curtain.
            CurtainParam pStart = ba == BucketBelow ? CurtainParam.Zero : MakeVertexParam(pa, ba, A, B);
            CurtainHeight hStart = ba == BucketBelow
                ? EvaluateCollinearEdgeHeightExact(va, vb, A)
                : CurtainHeight.FromExactDouble(va.z);

            CurtainParam pEnd = bb == BucketAbove ? CurtainParam.One : MakeVertexParam(pb, bb, A, B);
            CurtainHeight hEnd = bb == BucketAbove
                ? EvaluateCollinearEdgeHeightExact(va, vb, B)
                : CurtainHeight.FromExactDouble(vb.z);

            output.Add(new PendingSegment {
                TriangleId = tid,
                Kind = PathSectionSegmentKind.EdgeInCurtain,
                T0 = pStart, T1 = pEnd,
                H0 = hStart, H1 = hEnd,
                SameT = false,
                SameH = false
            });
        }

        static void HandleCoplanarTriangle(
            int tid, Vector3d v0, Vector3d v1, Vector3d v2,
            Vector2d A, Vector2d B,
            List<PendingSegment> output)
        {
            // Express all 3 vertices in exact (t, h) using a shared base exponent for h (2^k invariant).
            bool useX = TerrainProfile.UseXAxis(A, B);
            double aC = useX ? A.x : A.y;
            double bC = useX ? B.x : B.y;
            double c0 = useX ? v0.x : v0.y;
            double c1 = useX ? v1.x : v1.y;
            double c2 = useX ? v2.x : v2.y;

            int tMinExp = int.MaxValue;
            TerrainProfile.AccumMinExp(aC, ref tMinExp);
            TerrainProfile.AccumMinExp(bC, ref tMinExp);
            TerrainProfile.AccumMinExp(c0, ref tMinExp);
            TerrainProfile.AccumMinExp(c1, ref tMinExp);
            TerrainProfile.AccumMinExp(c2, ref tMinExp);
            if (tMinExp == int.MaxValue) tMinExp = 0;

            BigInteger ai = TerrainProfile.ScaledInt(aC, tMinExp);
            BigInteger bi = TerrainProfile.ScaledInt(bC, tMinExp);
            BigInteger denT = bi - ai;
            ExactFrac t0 = ExactFrac.Normalize(new ExactFrac(TerrainProfile.ScaledInt(c0, tMinExp) - ai, denT));
            ExactFrac t1 = ExactFrac.Normalize(new ExactFrac(TerrainProfile.ScaledInt(c1, tMinExp) - ai, denT));
            ExactFrac t2 = ExactFrac.Normalize(new ExactFrac(TerrainProfile.ScaledInt(c2, tMinExp) - ai, denT));

            int hMinExp = int.MaxValue;
            TerrainProfile.AccumMinExp(v0.z, ref hMinExp);
            TerrainProfile.AccumMinExp(v1.z, ref hMinExp);
            TerrainProfile.AccumMinExp(v2.z, ref hMinExp);
            if (hMinExp == int.MaxValue) hMinExp = 0;

            ExactFrac h0 = new ExactFrac(TerrainProfile.ScaledInt(v0.z, hMinExp), BigInteger.One);
            ExactFrac h1 = new ExactFrac(TerrainProfile.ScaledInt(v1.z, hMinExp), BigInteger.One);
            ExactFrac h2 = new ExactFrac(TerrainProfile.ScaledInt(v2.z, hMinExp), BigInteger.One);

            var pt0 = new ExactPt2(t0, h0);
            var pt1 = new ExactPt2(t1, h1);
            var pt2 = new ExactPt2(t2, h2);

            // Check exact signed 2D area in (t, h)-space.
            ExactFrac twiceArea = ExactFrac.Sub(
                ExactFrac.Mul(ExactFrac.Sub(pt1.T, pt0.T), ExactFrac.Sub(pt2.H, pt0.H)),
                ExactFrac.Mul(ExactFrac.Sub(pt1.H, pt0.H), ExactFrac.Sub(pt2.T, pt0.T)));

            if (twiceArea.IsZero) {
                // Collinear or coincident coplanar triangle: convex hull is segment [minPt, maxPt].
                ExactPt2 lo = pt0, hi = pt0;
                if (ExactPt2.Compare(pt1, lo) < 0) lo = pt1;
                if (ExactPt2.Compare(pt2, lo) < 0) lo = pt2;
                if (ExactPt2.Compare(pt1, hi) > 0) hi = pt1;
                if (ExactPt2.Compare(pt2, hi) > 0) hi = pt2;

                ExactPt2 cLo, cHi;
                if (!ClipExactSegmentToUnitT(lo, hi, out cLo, out cHi))
                    return;

                bool isPoint = ExactPt2.Equal(cLo, cHi);
                EmitExactCoplanarEdge(
                    tid,
                    isPoint ? PathSectionSegmentKind.PointTouch : PathSectionSegmentKind.TriangleInCurtain,
                    cLo, cHi, hMinExp, output);
                return;
            }

            // Positive-area coplanar triangle: Sutherland-Hodgman clip against t >= 0 and t <= 1.
            var poly = new List<ExactPt2>(6);
            if (twiceArea.Num.Sign > 0) {
                poly.Add(pt0); poly.Add(pt1); poly.Add(pt2);
            } else {
                poly.Add(pt0); poly.Add(pt2); poly.Add(pt1);
            }

            poly = ClipPolygonTGeZero(poly);
            poly = ClipPolygonTLeOne(poly);

            if (poly.Count == 0)
                return;
            if (poly.Count == 1) {
                EmitExactCoplanarEdge(tid, PathSectionSegmentKind.PointTouch, poly[0], poly[0], hMinExp, output);
                return;
            }
            if (poly.Count == 2) {
                EmitExactCoplanarEdge(tid, PathSectionSegmentKind.TriangleInCurtain, poly[0], poly[1], hMinExp, output);
                return;
            }

            // Positive-area clipped convex polygon (3, 4, or 5 vertices): emit all m boundary edges.
            int m = poly.Count;
            for (int i = 0; i < m; ++i) {
                EmitExactCoplanarEdge(tid, PathSectionSegmentKind.TriangleInCurtain, poly[i], poly[(i + 1) % m], hMinExp, output);
            }
        }

        readonly struct ExactPt2
        {
            public readonly ExactFrac T;
            public readonly ExactFrac H;

            public ExactPt2(ExactFrac t, ExactFrac h)
            {
                T = t;
                H = h;
            }

            public static int Compare(ExactPt2 a, ExactPt2 b)
            {
                int c = ExactFrac.Compare(a.T, b.T);
                return c != 0 ? c : ExactFrac.Compare(a.H, b.H);
            }

            public static bool Equal(ExactPt2 a, ExactPt2 b)
            {
                return ExactFrac.Equal(a.T, b.T) && ExactFrac.Equal(a.H, b.H);
            }
        }

        static bool ClipExactSegmentToUnitT(ExactPt2 p0, ExactPt2 p1, out ExactPt2 out0, out ExactPt2 out1)
        {
            if (ExactFrac.Compare(p0.T, p1.T) == 0) {
                if (p0.T.Num.Sign < 0 || ExactFrac.Compare(p0.T, ExactFrac.One) > 0) {
                    out0 = default(ExactPt2); out1 = default(ExactPt2);
                    return false;
                }
                if (ExactFrac.Compare(p0.H, p1.H) <= 0) { out0 = p0; out1 = p1; }
                else { out0 = p1; out1 = p0; }
                return true;
            }

            if (ExactFrac.Compare(p0.T, p1.T) > 0) {
                ExactPt2 tmp = p0; p0 = p1; p1 = tmp;
            }

            if (p1.T.Num.Sign < 0 || ExactFrac.Compare(p0.T, ExactFrac.One) > 0) {
                out0 = default(ExactPt2); out1 = default(ExactPt2);
                return false;
            }

            ExactFrac dt = ExactFrac.Sub(p1.T, p0.T);
            ExactFrac dh = ExactFrac.Sub(p1.H, p0.H);

            if (p0.T.Num.Sign < 0) {
                ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.Zero, p0.T), dt);
                ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(p0.H, ExactFrac.Mul(alpha, dh)));
                out0 = new ExactPt2(ExactFrac.Zero, ch);
            } else {
                out0 = p0;
            }

            if (ExactFrac.Compare(p1.T, ExactFrac.One) > 0) {
                ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.One, p0.T), dt);
                ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(p0.H, ExactFrac.Mul(alpha, dh)));
                out1 = new ExactPt2(ExactFrac.One, ch);
            } else {
                out1 = p1;
            }

            if (ExactFrac.Compare(out0.T, out1.T) == 0)
                out1 = out0;
            return true;
        }

        static List<ExactPt2> ClipPolygonTGeZero(List<ExactPt2> poly)
        {
            if (poly.Count == 0) return poly;
            var result = new List<ExactPt2>(poly.Count + 2);
            int n = poly.Count;
            for (int i = 0; i < n; ++i) {
                ExactPt2 cur = poly[i];
                ExactPt2 nxt = poly[(i + 1) % n];
                bool curIn = cur.T.Num.Sign >= 0;
                bool nxtIn = nxt.T.Num.Sign >= 0;
                if (curIn) result.Add(cur);
                if (curIn != nxtIn) {
                    ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.Zero, cur.T), ExactFrac.Sub(nxt.T, cur.T));
                    ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(cur.H, ExactFrac.Mul(alpha, ExactFrac.Sub(nxt.H, cur.H))));
                    result.Add(new ExactPt2(ExactFrac.Zero, ch));
                }
            }
            return DedupExactRing(result);
        }

        static List<ExactPt2> ClipPolygonTLeOne(List<ExactPt2> poly)
        {
            if (poly.Count == 0) return poly;
            var result = new List<ExactPt2>(poly.Count + 2);
            int n = poly.Count;
            for (int i = 0; i < n; ++i) {
                ExactPt2 cur = poly[i];
                ExactPt2 nxt = poly[(i + 1) % n];
                bool curIn = ExactFrac.Compare(cur.T, ExactFrac.One) <= 0;
                bool nxtIn = ExactFrac.Compare(nxt.T, ExactFrac.One) <= 0;
                if (curIn) result.Add(cur);
                if (curIn != nxtIn) {
                    ExactFrac alpha = ExactFrac.Div(ExactFrac.Sub(ExactFrac.One, cur.T), ExactFrac.Sub(nxt.T, cur.T));
                    ExactFrac ch = ExactFrac.Normalize(ExactFrac.Add(cur.H, ExactFrac.Mul(alpha, ExactFrac.Sub(nxt.H, cur.H))));
                    result.Add(new ExactPt2(ExactFrac.One, ch));
                }
            }
            return DedupExactRing(result);
        }

        static List<ExactPt2> DedupExactRing(List<ExactPt2> pts)
        {
            if (pts.Count == 0) return pts;
            var dedup = new List<ExactPt2>(pts.Count);
            for (int i = 0; i < pts.Count; ++i) {
                if (dedup.Count == 0 || !ExactPt2.Equal(pts[i], dedup[dedup.Count - 1]))
                    dedup.Add(pts[i]);
            }
            if (dedup.Count > 1 && ExactPt2.Equal(dedup[dedup.Count - 1], dedup[0]))
                dedup.RemoveAt(dedup.Count - 1);
            if (dedup.Count <= 2)
                return dedup;

            // Remove redundant collinear interior vertices along the convex ring.
            bool changed = true;
            while (changed && dedup.Count >= 3) {
                changed = false;
                int m = dedup.Count;
                var cleaned = new List<ExactPt2>(m);
                for (int i = 0; i < m; ++i) {
                    ExactPt2 prev = dedup[(i + m - 1) % m];
                    ExactPt2 cur = dedup[i];
                    ExactPt2 nxt = dedup[(i + 1) % m];
                    ExactFrac cross = ExactFrac.Sub(
                        ExactFrac.Mul(ExactFrac.Sub(cur.T, prev.T), ExactFrac.Sub(nxt.H, cur.H)),
                        ExactFrac.Mul(ExactFrac.Sub(cur.H, prev.H), ExactFrac.Sub(nxt.T, cur.T)));
                    if (cross.IsZero) changed = true;
                    else cleaned.Add(cur);
                }
                if (cleaned.Count == 0) {
                    ExactPt2 lo = dedup[0], hi = dedup[0];
                    for (int i = 1; i < dedup.Count; ++i) {
                        if (ExactPt2.Compare(dedup[i], lo) < 0) lo = dedup[i];
                        if (ExactPt2.Compare(dedup[i], hi) > 0) hi = dedup[i];
                    }
                    dedup.Clear();
                    dedup.Add(lo);
                    if (!ExactPt2.Equal(lo, hi)) dedup.Add(hi);
                    return dedup;
                }
                dedup = cleaned;
            }
            return dedup;
        }

        static void EmitExactCoplanarEdge(
            int tid, PathSectionSegmentKind kind,
            ExactPt2 a, ExactPt2 b, int hExp,
            List<PendingSegment> output)
        {
            if (ExactPt2.Compare(a, b) > 0) {
                ExactPt2 tmp = a; a = b; b = tmp;
            }

            bool sameT = ExactFrac.Equal(a.T, b.T);
            bool sameH = ExactFrac.Equal(a.H, b.H);
            CurtainParam t0 = MakeExactRationalParam(a.T);
            CurtainParam t1 = sameT ? t0 : MakeExactRationalParam(b.T);
            CurtainHeight h0 = CurtainHeight.FromExactRational(a.H.Num, a.H.Den, hExp);
            CurtainHeight h1 = sameH ? h0 : CurtainHeight.FromExactRational(b.H.Num, b.H.Den, hExp);

            output.Add(new PendingSegment {
                TriangleId = tid,
                Kind = kind,
                T0 = t0, T1 = t1,
                H0 = h0, H1 = h1,
                SameT = sameT,
                SameH = sameH
            });
        }
    }
}
