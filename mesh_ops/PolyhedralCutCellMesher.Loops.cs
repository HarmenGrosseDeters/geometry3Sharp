// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

// Cut-cell mesher: exact 2D loop extraction and coplanar face merging
namespace g3
{
    public partial class PolyhedralCutCellMesher
    {
        // ---------------------------------------------------------------------------
        // Step 3: Exact 2D loop extraction, pinch-vertex resolution, and hole assignment
        // ---------------------------------------------------------------------------

        readonly struct Polygon2D
        {
            public readonly int[] OuterLoop;
            public readonly int[][] HoleLoops;
            public Polygon2D(int[] outer, int[][] holes) { OuterLoop = outer; HoleLoops = holes; }
        }

        static void GetProjectionAxes(ExactPlaneKey plane, out int uAxis, out int vAxis, out int sign)
        {
            // Cyclic axes: (1, 2) for X, (2, 0) for Y, (0, 1) for Z so e_u x e_v = +e_domAxis.
            if (plane.DomAxis == 0) { uAxis = 1; vAxis = 2; }
            else if (plane.DomAxis == 1) { uAxis = 2; vAxis = 0; }
            else { uAxis = 0; vAxis = 1; }
            sign = plane.DomSign;
        }

        /// <summary>Exact sign of 2D orientation (b - a) x (c - a) in (uAxis, vAxis), before plane.DomSign.</summary>
        static int Orient2dRawExact(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, int uAxis, int vAxis)
        {
            BigInteger au = a[uAxis], av = a[vAxis], aw = a.W;
            BigInteger bu = b[uAxis], bv = b[vAxis], bw = b.W;
            BigInteger cu = c[uAxis], cv = c[vAxis], cw = c.W;
            BigInteger det = aw * (bu * cv - bv * cu) - bw * (au * cv - av * cu) + cw * (au * bv - av * bu);
            return det.Sign;
        }

        static List<Polygon2D> ExtractExact2DPolygons(
            SliceState st,
            DirectedEdgeBag edgeBag,
            ExactPlaneKey plane)
        {
            var result = new List<Polygon2D>();
            if (edgeBag.Count == 0) return result;
            if (edgeBag.Count < 3) {
                st.DroppedUnclosedLoopCount++;
                return result;
            }
            List<ExactPoint3> verts = st.ExactVertices;

            GetProjectionAxes(plane, out int uAxis, out int vAxis, out int domSign);

            // Build deterministic sorted adjacency list of directed edges.
            List<long> sortedEdges = edgeBag.ExtractSortedActiveEdges(out Dictionary<long, int> rem);
            if (sortedEdges.Count < 3) {
                if (sortedEdges.Count > 0) st.DroppedUnclosedLoopCount++;
                return result;
            }

            var adj = new Dictionary<int, List<int>>();
            for (int i = 0; i < sortedEdges.Count; ++i) {
                long ek = sortedEdges[i];
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFFL);
                if (!adj.TryGetValue(u, out List<int> outs)) {
                    outs = new List<int>();
                    adj[u] = outs;
                }
                outs.Add(v);
            }

            var rawLoops = new List<int[]>();

            for (int ei = 0; ei < sortedEdges.Count; ++ei) {
                long startKey = sortedEdges[ei];
                if (!rem.TryGetValue(startKey, out int sc) || sc <= 0)
                    continue;

                int startU = (int)(startKey >> 32);
                int curV = (int)(startKey & 0xFFFFFFFFL);
                ConsumeEdge(rem, startKey);

                var loop = new List<int> { startU };
                int prevU = startU;
                int guard = 0;
                int maxSteps = sortedEdges.Count + 4;

                while (curV != startU && guard++ < maxSteps) {
                    loop.Add(curV);
                    if (!adj.TryGetValue(curV, out List<int> outs))
                        break;

                    int nextV = -1;
                    // Count available outgoing edges at curV.
                    int availCount = 0;
                    int singleCand = -1;
                    for (int k = 0; k < outs.Count; ++k) {
                        int cand = outs[k];
                        long ck = DirectedEdgeKey(curV, cand);
                        if (rem.TryGetValue(ck, out int cc) && cc > 0) {
                            availCount++;
                            singleCand = cand;
                        }
                    }

                    if (availCount == 0) {
                        break;
                    } else if (availCount == 1) {
                        nextV = singleCand;
                    } else {
                        // Pinch vertex: pick outgoing edge with smallest positive CLOCKWISE angle from (prevU - curV)
                        // in oriented 2D plane (so the interior on the LEFT is hugged strictly without crossing).
                        nextV = PickSmallestClockwiseTurnExact(verts, prevU, curV, outs, rem, uAxis, vAxis, domSign);
                    }

                    if (nextV < 0) break;
                    ConsumeEdge(rem, DirectedEdgeKey(curV, nextV));
                    prevU = curV;
                    curV = nextV;
                }

                if (curV == startU && loop.Count >= 3)
                    rawLoops.Add(CanonicalizeLoopStart(loop));
                else
                    st.DroppedUnclosedLoopCount++;
            }

            if (rawLoops.Count == 0)
                return result;

            // Classify loops by exact 2D signed area: positive = outer CCW, negative = CW hole.
            var outers = new List<OuterLoopInfo>();
            var holes = new List<int[]>();

            for (int i = 0; i < rawLoops.Count; ++i) {
                ExactRational area2 = SignedArea2DExact(verts, rawLoops[i], uAxis, vAxis, domSign);
                if (area2.Sign > 0)
                    outers.Add(new OuterLoopInfo(rawLoops[i], area2));
                else if (area2.Sign < 0)
                    holes.Add(rawLoops[i]);
                else
                    st.DroppedZeroAreaLoopCount++;
            }

            if (outers.Count == 0) {
                st.DroppedUnassignedHoleCount += holes.Count;
                return result;
            }

            if (outers.Count == 1) {
                result.Add(new Polygon2D(outers[0].Loop, holes.ToArray()));
                return result;
            }

            // Assign each hole to its smallest enclosing outer loop using exact 2D ray casting.
            // Pick a test point on each hole that does not lie on the candidate outer loop's boundary (avoiding pinch vertices).
            for (int hi = 0; hi < holes.Count; ++hi) {
                int[] hole = holes[hi];
                int bestOuter = -1;
                for (int oi = 0; oi < outers.Count; ++oi) {
                    int[] outerLoop = outers[oi].Loop;
                    ExactPoint3 testPt = PickHoleTestPointOffLoop(hole, outerLoop, verts, uAxis, vAxis);
                    if (!PointInLoop2DExact(testPt, verts, outerLoop, uAxis, vAxis))
                        continue;
                    if (bestOuter < 0 || outers[oi].Area2.CompareTo(outers[bestOuter].Area2) < 0)
                        bestOuter = oi;
                }
                if (bestOuter >= 0)
                    outers[bestOuter].Holes.Add(hole);
                else
                    st.DroppedUnassignedHoleCount++;
            }

            for (int oi = 0; oi < outers.Count; ++oi)
                result.Add(new Polygon2D(outers[oi].Loop, outers[oi].Holes.ToArray()));

            return result;
        }

        static ExactPoint3 PickHoleTestPointOffLoop(
            int[] hole, int[] outerLoop, List<ExactPoint3> verts, int uAxis, int vAxis)
        {
            // First try exact midpoints of hole edges (never a shared pinch vertex unless the whole edge lies on outerLoop).
            int hn = hole.Length;
            for (int k = 0; k < hn; ++k) {
                ExactPoint3 a = verts[hole[k]];
                ExactPoint3 b = verts[hole[(k + 1) % hn]];
                ExactPoint3 mid = ExactPoint3.Create(
                    a.X * b.W + b.X * a.W,
                    a.Y * b.W + b.Y * a.W,
                    a.Z * b.W + b.Z * a.W,
                    a.W * b.W * 2);
                if (!IsPointOnLoop2DExact(mid, verts, outerLoop, uAxis, vAxis))
                    return mid;
            }
            // Fallback: try any hole vertex not on outerLoop.
            for (int k = 0; k < hn; ++k) {
                ExactPoint3 p = verts[hole[k]];
                if (!IsPointOnLoop2DExact(p, verts, outerLoop, uAxis, vAxis))
                    return p;
            }
            return verts[hole[0]];
        }

        static bool IsPointOnLoop2DExact(
            ExactPoint3 pt, List<ExactPoint3> verts, int[] loop, int uAxis, int vAxis)
        {
            int n = loop.Length;
            for (int k = 0; k < n; ++k) {
                ExactPoint3 a = verts[loop[k]];
                ExactPoint3 b = verts[loop[(k + 1) % n]];
                // Check bounding box in (u, v) first.
                int cmpAu = CompareCoordsExact(pt, a, uAxis);
                int cmpBu = CompareCoordsExact(pt, b, uAxis);
                if ((cmpAu < 0 && cmpBu < 0) || (cmpAu > 0 && cmpBu > 0)) continue;
                int cmpAv = CompareCoordsExact(pt, a, vAxis);
                int cmpBv = CompareCoordsExact(pt, b, vAxis);
                if ((cmpAv < 0 && cmpBv < 0) || (cmpAv > 0 && cmpBv > 0)) continue;
                // Exact 2D orientation test: (b - a) x (pt - a) == 0.
                BigInteger au = GetCoord(a, uAxis), av = GetCoord(a, vAxis);
                BigInteger bu = GetCoord(b, uAxis), bv = GetCoord(b, vAxis);
                BigInteger pu = GetCoord(pt, uAxis), pv = GetCoord(pt, vAxis);
                BigInteger du1 = bu * a.W - au * b.W;
                BigInteger dv1 = bv * a.W - av * b.W;
                BigInteger du2 = pu * a.W - au * pt.W;
                BigInteger dv2 = pv * a.W - av * pt.W;
                if ((du1 * dv2 - dv1 * du2).IsZero)
                    return true;
            }
            return false;
        }

        static BigInteger GetCoord(ExactPoint3 p, int axis)
        {
            return axis == 0 ? p.X : (axis == 1 ? p.Y : p.Z);
        }

        sealed class OuterLoopInfo
        {
            public readonly int[] Loop;
            public readonly ExactRational Area2;
            public readonly List<int[]> Holes = new List<int[]>();
            public OuterLoopInfo(int[] loop, ExactRational area2) { Loop = loop; Area2 = area2; }
        }

        static void ConsumeEdge(Dictionary<long, int> rem, long key)
        {
            int c = rem[key];
            if (c <= 1) rem.Remove(key);
            else rem[key] = c - 1;
        }

        static int[] CanonicalizeLoopStart(List<int> loop)
        {
            int n = loop.Count;
            int minIdx = 0;
            for (int i = 1; i < n; ++i)
                if (loop[i] < loop[minIdx]) minIdx = i;
            var arr = new int[n];
            for (int i = 0; i < n; ++i)
                arr[i] = loop[(minIdx + i) % n];
            return arr;
        }

        static int PickSmallestClockwiseTurnExact(
            List<ExactPoint3> verts,
            int prevU, int curV, List<int> outs,
            Dictionary<long, int> rem,
            int uAxis, int vAxis, int domSign)
        {
            ExactPoint3 pPrev = verts[prevU];
            ExactPoint3 pCur = verts[curV];
            // Reference incoming ray r = pPrev - pCur (scaled by positive pPrev.W * pCur.W).
            BigInteger ru = pPrev[uAxis] * pCur.W - pCur[uAxis] * pPrev.W;
            BigInteger rv = pPrev[vAxis] * pCur.W - pCur[vAxis] * pPrev.W;
            if (domSign < 0) rv = -rv;

            int bestCand = -1;
            int bestHalf = 99;
            BigInteger bestU = BigInteger.Zero, bestV = BigInteger.Zero;

            for (int k = 0; k < outs.Count; ++k) {
                int cand = outs[k];
                if (!rem.TryGetValue(DirectedEdgeKey(curV, cand), out int cc) || cc <= 0)
                    continue;

                ExactPoint3 pCand = verts[cand];
                BigInteger vu = pCand[uAxis] * pCur.W - pCur[uAxis] * pCand.W;
                BigInteger vv = pCand[vAxis] * pCur.W - pCur[vAxis] * pCand.W;
                if (domSign < 0) vv = -vv;

                // Orient2d(0, r, v) = ru * vv - rv * vu.
                int side = (ru * vv - rv * vu).Sign;
                int half;
                if (side < 0) half = 0; // strictly CW of r: angle in (0, pi)
                else if (side == 0) {
                    int dot = (ru * vu + rv * vv).Sign;
                    half = dot < 0 ? 1 : 3; // 1 = straight (pi), 3 = U-turn (2*pi)
                } else {
                    half = 2; // strictly CCW of r: angle in (pi, 2*pi)
                }

                bool better;
                if (bestCand < 0 || half < bestHalf) {
                    better = true;
                } else if (half > bestHalf) {
                    better = false;
                } else {
                    // Same half: cand is smaller CW angle than best iff cross(v, best) < 0.
                    int cross = (vu * bestV - vv * bestU).Sign;
                    better = cross < 0 || (cross == 0 && cand < bestCand);
                }

                if (better) {
                    bestCand = cand;
                    bestHalf = half;
                    bestU = vu;
                    bestV = vv;
                }
            }
            return bestCand;
        }

        static ExactRational SignedArea2DExact(
            List<ExactPoint3> verts, int[] loop, int uAxis, int vAxis, int domSign)
        {
            return PolyhedralMesh3.SignedArea2DExact(verts, loop, uAxis, vAxis, domSign);
        }

        /// <summary>
        /// Exact half-open horizontal +u ray casting in (uAxis, vAxis) with infinitesimal shift (+eps, +eps^2).
        /// </summary>
        static bool PointInLoop2DExact(ExactPoint3 pt, List<ExactPoint3> verts, int[] loop, int uAxis, int vAxis)
        {
            bool inside = false;
            int n = loop.Length;
            for (int i = 0; i < n; ++i) {
                ExactPoint3 a = verts[loop[i]];
                ExactPoint3 b = verts[loop[(i + 1) % n]];
                bool aboveA = CompareCoordsExact(a, pt, vAxis) > 0;
                bool aboveB = CompareCoordsExact(b, pt, vAxis) > 0;
                if (aboveA != aboveB) {
                    ExactPoint3 lo = aboveB ? a : b;
                    ExactPoint3 hi = aboveB ? b : a;
                    // Upward edge lo -> hi crosses +u ray to the right of pt iff Orient2d(lo, hi, pt) > 0.
                    if (Orient2dRawExact(lo, hi, pt, uAxis, vAxis) > 0)
                        inside = !inside;
                }
            }
            return inside;
        }

        // ---------------------------------------------------------------------------
        // Step 4: Coplanar face merging per (BackCell, FrontCell, ExactPlane)
        // ---------------------------------------------------------------------------

        readonly struct CoplanarGroupKey : IEquatable<CoplanarGroupKey>
        {
            public readonly int BackCell;
            public readonly int FrontCell;
            public readonly ExactPlaneKey Plane;
            public CoplanarGroupKey(int b, int f, ExactPlaneKey p) { BackCell = b; FrontCell = f; Plane = p; }
            public bool Equals(CoplanarGroupKey o) => BackCell == o.BackCell && FrontCell == o.FrontCell && Plane.Equals(o.Plane);
            public override bool Equals(object obj) => obj is CoplanarGroupKey && Equals((CoplanarGroupKey)obj);
            public override int GetHashCode()
            {
                unchecked { return (BackCell * 397 ^ FrontCell) * 31 + Plane.GetHashCode(); }
            }
        }

        static void MergeCoplanarWorkFaces(SliceState st, bool rebuildIndices = true)
        {
            var groups = new Dictionary<CoplanarGroupKey, List<int>>();
            var orderedKeys = new List<CoplanarGroupKey>();

            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f == null) continue;
                var key = new CoplanarGroupKey(f.BackCell, f.FrontCell, f.Plane);
                if (!groups.TryGetValue(key, out List<int> list)) {
                    list = new List<int>();
                    groups[key] = list;
                    orderedKeys.Add(key);
                }
                list.Add(fi);
            }

            var merged = new List<WorkFace>(orderedKeys.Count);
            for (int ki = 0; ki < orderedKeys.Count; ++ki) {
                CoplanarGroupKey key = orderedKeys[ki];
                List<int> list = groups[key];
                if (list.Count == 1) {
                    merged.Add(st.Faces[list[0]]);
                    continue;
                }

                // Only merge coplanar faces across pure 2-face interior seams (EdgeToFaces[ek].Count == 2, both
                // faces in this coplanar group). Never erase a non-manifold edge shared with a third sheet/wall,
                // otherwise subsequent slicing along that wall creates topological hanging nodes.
                int m = list.Count;
                var faceToLocal = new Dictionary<int, int>(m);
                var parent = new int[m];
                for (int i = 0; i < m; ++i) {
                    faceToLocal[list[i]] = i;
                    parent[i] = i;
                }

                for (int i = 0; i < m; ++i) {
                    WorkFace f = st.Faces[list[i]];
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            EdgeKey ek = EdgeKey.Undirected(loop[k], loop[(k + 1) % n]);
                            if (st.EdgeToFaces.TryGetValue(ek, out List<int> inc) && inc.Count == 2) {
                                if (faceToLocal.TryGetValue(inc[0], out int a) &&
                                    faceToLocal.TryGetValue(inc[1], out int b) &&
                                    a != b) {
                                    UfUnion(parent, a, b);
                                }
                            }
                        }
                    }
                }

                var comps = new Dictionary<int, List<int>>();
                var compRoots = new List<int>();
                for (int i = 0; i < m; ++i) {
                    int r = UfFind(parent, i);
                    if (!comps.TryGetValue(r, out List<int> cList)) {
                        cList = new List<int>();
                        comps[r] = cList;
                        compRoots.Add(r);
                    }
                    cList.Add(list[i]);
                }

                for (int ci = 0; ci < compRoots.Count; ++ci) {
                    List<int> comp = comps[compRoots[ci]];
                    if (comp.Count == 1) {
                        merged.Add(st.Faces[comp[0]]);
                        continue;
                    }

                    // Guard against a slit: if two faces connected around an endpoint still share a non-manifold
                    // edge (EdgeToFaces[ek].Count > 2), keep them unmerged so that seam edge is preserved.
                    bool hasInternalNonManifoldSeam = false;
                    var seenNonManifold = new HashSet<EdgeKey>();
                    for (int i = 0; i < comp.Count && !hasInternalNonManifoldSeam; ++i) {
                        WorkFace f = st.Faces[comp[i]];
                        int loopCount = 1 + f.HoleLoops.Length;
                        for (int li = 0; li < loopCount && !hasInternalNonManifoldSeam; ++li) {
                            int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                            int n = loop.Length;
                            for (int k = 0; k < n; ++k) {
                                EdgeKey ek = EdgeKey.Undirected(loop[k], loop[(k + 1) % n]);
                                if (st.EdgeToFaces.TryGetValue(ek, out List<int> inc) && inc.Count > 2) {
                                    if (!seenNonManifold.Add(ek)) {
                                        hasInternalNonManifoldSeam = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }

                    if (hasInternalNonManifoldSeam) {
                        for (int i = 0; i < comp.Count; ++i)
                            merged.Add(st.Faces[comp[i]]);
                        continue;
                    }

                    var edgeBag = new DirectedEdgeBag();
                    for (int i = 0; i < comp.Count; ++i) {
                        WorkFace f = st.Faces[comp[i]];
                        int loopCount = 1 + f.HoleLoops.Length;
                        for (int li = 0; li < loopCount; ++li) {
                            int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                            int n = loop.Length;
                            for (int k = 0; k < n; ++k)
                                edgeBag.Toggle(loop[k], loop[(k + 1) % n]);
                        }
                    }

                    List<Polygon2D> polys = ExtractExact2DPolygons(st, edgeBag, key.Plane);
                    for (int pi = 0; pi < polys.Count; ++pi) {
                        merged.Add(new WorkFace {
                            BackCell = key.BackCell,
                            FrontCell = key.FrontCell,
                            OuterLoop = polys[pi].OuterLoop,
                            HoleLoops = polys[pi].HoleLoops,
                            Plane = key.Plane
                        });
                    }
                }
            }
            if (rebuildIndices) {
                st.ResetFacesAndRebuildIndices(merged);
            } else {
                st.Faces = merged;
                st.LiveFaceCount = merged.Count;
            }
        }
    }
}
