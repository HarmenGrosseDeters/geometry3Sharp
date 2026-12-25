// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

// Cut-cell mesher: exact plane slicing of the polyhedral cells
namespace g3
{
    public partial class PolyhedralCutCellMesher
    {
        // ---------------------------------------------------------------------------
        // Step 2: Exact rational plane slicing on polygonal faces
        // ---------------------------------------------------------------------------

        static long UndirectedEdgeKey(int u, int v)
        {
            int lo = u < v ? u : v;
            int hi = u < v ? v : u;
            return (((long)lo) << 32) | (uint)hi;
        }

        static long DirectedEdgeKey(int u, int v)
        {
            return (((long)u) << 32) | (uint)v;
        }

        static int CompareCoordToPlane(ExactPoint3 p, int axis, BigInteger planeNum, BigInteger planeDen)
        {
            // Compare p[axis]/p.W vs planeNum/planeDen => sign(planeDen * p[axis] - planeNum * p.W).
            return (planeDen * p[axis] - planeNum * p.W).Sign;
        }

        static int CompareCoordsExact(ExactPoint3 a, ExactPoint3 b, int axis)
        {
            return (a[axis] * b.W).CompareTo(b[axis] * a.W);
        }

        static int GetOrCreateEdgeCut(
            SliceState st,
            Dictionary<EdgeKey, int> edgeCut,
            List<EdgeKey> edgeCutKeys,
            int u, int v, int axis,
            BigInteger planeNum, BigInteger planeDen)
        {
            EdgeKey ek = EdgeKey.Undirected(u, v);
            if (edgeCut.TryGetValue(ek, out int mid))
                return mid;

            ExactPoint3 pu = st.ExactVertices[u];
            ExactPoint3 pv = st.ExactVertices[v];
            int su = CompareCoordToPlane(pu, axis, planeNum, planeDen);
            // Canonicalize so lo is strictly Neg (< plane) and hi is strictly Pos (> plane).
            ExactPoint3 pLo = su < 0 ? pu : pv;
            ExactPoint3 pHi = su < 0 ? pv : pu;

            // dLo = planeNum * pLo.W - planeDen * pLo[axis] > 0
            // dHi = planeDen * pHi[axis] - planeNum * pHi.W > 0
            // p_k = (dHi * pLo[k] + dLo * pHi[k]) / (dLo * pHi.W + dHi * pLo.W)
            BigInteger dLo = planeNum * pLo.W - planeDen * pLo[axis];
            BigInteger dHi = planeDen * pHi[axis] - planeNum * pHi.W;

            BigInteger nx = dHi * pLo.X + dLo * pHi.X;
            BigInteger ny = dHi * pLo.Y + dLo * pHi.Y;
            BigInteger nz = dHi * pLo.Z + dLo * pHi.Z;
            BigInteger nw = dLo * pHi.W + dHi * pLo.W;

            ExactPoint3 cutPt = ExactPoint3.Create(nx, ny, nz, nw);
            mid = st.GetOrAddVertex(cutPt);
            edgeCut[ek] = mid;
            edgeCutKeys.Add(ek);
            return mid;
        }

        static Dictionary<int, CellSplit> SliceCellsExact(
            SliceState st,
            HashSet<int> targetCells,
            List<int> targetCellList,
            int axis,
            BigInteger planeNum,
            BigInteger planeDen,
            int maxCells,
            out HashSet<int> hasNeg,
            out HashSet<int> hasPos,
            out bool budgetExceeded)
        {
            budgetExceeded = false;
            hasNeg = null;
            hasPos = null;
            bool globalSlice = targetCells == null;
            var splits = new Dictionary<int, CellSplit>();
            var edgeCut = new Dictionary<EdgeKey, int>();
            var edgeCutKeys = new List<EdgeKey>();
            var multiEdgeCuts = new Dictionary<EdgeKey, int[]>();
            var multiEdgeCutKeys = new List<EdgeKey>();

            // Step 0: Collect only candidate face indices incident to targetCells (or all live faces on globalSlice).
            var candidateFaces = new List<int>();
            if (globalSlice) {
                for (int fi = 0; fi < st.Faces.Count; ++fi) {
                    if (st.Faces[fi] != null)
                        candidateFaces.Add(fi);
                }
            } else {
                var seen = new HashSet<int>();
                for (int ti = 0; ti < targetCellList.Count; ++ti) {
                    int cid = targetCellList[ti];
                    if (!st.CellToFaces.TryGetValue(cid, out List<int> cfaces))
                        continue;
                    for (int k = 0; k < cfaces.Count; ++k) {
                        int fi = cfaces[k];
                        if (seen.Add(fi))
                            candidateFaces.Add(fi);
                    }
                }
                candidateFaces.Sort();
            }
            long visitWeight = ComputePlaneVisitWeight(planeNum, planeDen);
            long weightedVisits = (long)candidateFaces.Count * visitWeight;
            if (st.MaxSliceFaceVisits > 0 && st.SliceFaceVisitCount + weightedVisits > st.MaxSliceFaceVisits) {
                st.ExceededMaxSliceFaceVisits = true;
                budgetExceeded = true;
                return splits;
            }
            st.SliceFaceVisitCount += weightedVisits;

            // Step 1: Classify and split straddling polygonal faces locally.
            var touchedFaces = new List<int>(candidateFaces.Count + 16);
            var touchedSides = new List<sbyte>(candidateFaces.Count + 16); // -1 = Neg, +1 = Pos, 0 = Coplanar
            var touchedSet = new HashSet<int>();
            var splitChildren = new List<WorkFace>();
            var splitChildSides = new List<sbyte>();

            for (int ci = 0; ci < candidateFaces.Count; ++ci) {
                int fi = candidateFaces[ci];
                WorkFace f = st.Faces[fi];
                if (f == null) continue;

                bool anyNeg = false, anyPos = false;
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    for (int k = 0; k < loop.Length; ++k) {
                        int s = CompareCoordToPlane(st.ExactVertices[loop[k]], axis, planeNum, planeDen);
                        if (s < 0) anyNeg = true;
                        else if (s > 0) anyPos = true;
                    }
                }

                if (!anyNeg && !anyPos) {
                    touchedFaces.Add(fi);
                    touchedSides.Add(0);
                    touchedSet.Add(fi);
                } else if (!anyPos) {
                    touchedFaces.Add(fi);
                    touchedSides.Add(-1);
                    touchedSet.Add(fi);
                } else if (!anyNeg) {
                    touchedFaces.Add(fi);
                    touchedSides.Add(+1);
                    touchedSet.Add(fi);
                } else {
                    splitChildren.Clear();
                    splitChildSides.Clear();
                    SplitStraddlingFaceExact(st, f, axis, planeNum, planeDen, edgeCut, edgeCutKeys, multiEdgeCuts, multiEdgeCutKeys, splitChildren, splitChildSides);
                    st.RemoveFace(fi);
                    for (int si = 0; si < splitChildren.Count; ++si) {
                        int newFi = st.AddFace(splitChildren[si]);
                        touchedFaces.Add(newFi);
                        touchedSides.Add(splitChildSides[si]);
                        touchedSet.Add(newFi);
                    }
                    if (st.MaxFaces > 0 && st.LiveFaceCount > st.MaxFaces) {
                        st.ExceededMaxFaces = true;
                        budgetExceeded = true;
                        return splits;
                    }
                }
            }

            // Step 1b: Insert single-edge cut vertices into untouched neighbor faces (via EdgeToFaces in O(deg))
            // and subdivided spanning on-plane edges into any non-split neighbor faces so ZERO T-junctions exist.
            if (!globalSlice && edgeCutKeys.Count > 0) {
                var neighborSet = new HashSet<int>();
                var neighborList = new List<int>();
                for (int ki = 0; ki < edgeCutKeys.Count; ++ki) {
                    EdgeKey ek = edgeCutKeys[ki];
                    if (!st.EdgeToFaces.TryGetValue(ek, out List<int> efaces))
                        continue;
                    for (int k = 0; k < efaces.Count; ++k) {
                        int fi = efaces[k];
                        if (!touchedSet.Contains(fi) && neighborSet.Add(fi))
                            neighborList.Add(fi);
                    }
                }
                if (neighborList.Count > 0) {
                    neighborList.Sort();
                    for (int ni = 0; ni < neighborList.Count; ++ni) {
                        int fi = neighborList[ni];
                        st.UnregisterFaceEdges(fi);
                        InsertCutVerticesIntoFace(st.Faces[fi], edgeCut);
                        st.RegisterFaceEdges(fi);
                    }
                }
            }
            if (multiEdgeCutKeys.Count > 0) {
                var multiSet = new HashSet<int>();
                var multiList = new List<int>();
                for (int ki = 0; ki < multiEdgeCutKeys.Count; ++ki) {
                    EdgeKey ek = multiEdgeCutKeys[ki];
                    if (!st.EdgeToFaces.TryGetValue(ek, out List<int> efaces))
                        continue;
                    for (int k = 0; k < efaces.Count; ++k) {
                        int fi = efaces[k];
                        if (multiSet.Add(fi))
                            multiList.Add(fi);
                    }
                }
                if (multiList.Count > 0) {
                    multiList.Sort();
                    for (int mi = 0; mi < multiList.Count; ++mi) {
                        int fi = multiList[mi];
                        st.UnregisterFaceEdges(fi);
                        InsertMultiCutVerticesIntoFace(st.Faces[fi], multiEdgeCuts);
                        st.RegisterFaceEdges(fi);
                    }
                }
            }

            // Step 2: Determine which target cells strictly straddle the plane (have faces on BOTH Neg and Pos).
            hasNeg = new HashSet<int>();
            hasPos = new HashSet<int>();
            var hasNegList = new List<int>();

            for (int ti = 0; ti < touchedFaces.Count; ++ti) {
                int fi = touchedFaces[ti];
                sbyte s = touchedSides[ti];
                WorkFace f = st.Faces[fi];
                MarkCellSide(f.BackCell, s, f.Plane, true, globalSlice, targetCells, axis, hasNeg, hasNegList, hasPos);
                MarkCellSide(f.FrontCell, s, f.Plane, false, globalSlice, targetCells, axis, hasNeg, hasNegList, hasPos);
            }

            var splitCellIds = new List<int>();
            for (int i = 0; i < hasNegList.Count; ++i) {
                int cid = hasNegList[i];
                if (hasPos.Contains(cid))
                    splitCellIds.Add(cid);
            }
            splitCellIds.Sort();

            if (splitCellIds.Count == 0)
                return splits;

            if (maxCells > 0 && st.CellMaterials.Count + splitCellIds.Count > maxCells) {
                budgetExceeded = true;
                return splits;
            }

            var cellToNeg = new Dictionary<int, int>(splitCellIds.Count);
            var cellToPos = new Dictionary<int, int>(splitCellIds.Count);
            for (int i = 0; i < splitCellIds.Count; ++i) {
                int cid = splitCellIds[i];
                int mat = st.CellMaterials[cid];
                int negId = st.NextCellId++;
                int posId = st.NextCellId++;
                st.CellMaterials.Remove(cid);
                st.CellMaterials[negId] = mat;
                st.CellMaterials[posId] = mat;
                cellToNeg[cid] = negId;
                cellToPos[cid] = posId;
                splits[cid] = new CellSplit(negId, posId);
            }

            // Step 3: Collect exact 2D cap boundary edges on coord[axis] = planeNum/planeDen via exact algebraic cap identity.
            var capEdgesByCell = new Dictionary<int, DirectedEdgeBag>(splitCellIds.Count);
            for (int i = 0; i < splitCellIds.Count; ++i)
                capEdgesByCell[splitCellIds[i]] = new DirectedEdgeBag();

            // Step 4: Remap BackCell and FrontCell on touched faces while collecting cap edges.
            for (int ti = 0; ti < touchedFaces.Count; ++ti) {
                int fi = touchedFaces[ti];
                sbyte s = touchedSides[ti];
                WorkFace f = st.Faces[fi];
                int origBack = f.BackCell;
                int origFront = f.FrontCell;

                if (origBack > 0 && capEdgesByCell.TryGetValue(origBack, out DirectedEdgeBag backCap))
                    ContributeCapEdges(st.ExactVertices, f, false, s, axis, planeNum, planeDen, backCap);
                if (origFront > 0 && capEdgesByCell.TryGetValue(origFront, out DirectedEdgeBag frontCap))
                    ContributeCapEdges(st.ExactVertices, f, true, s, axis, planeNum, planeDen, frontCap);

                int newBack = origBack;
                int newFront = origFront;
                if (s == -1) {
                    if (cellToNeg.TryGetValue(origBack, out int bn)) newBack = bn;
                    if (cellToNeg.TryGetValue(origFront, out int fn)) newFront = fn;
                } else if (s == +1) {
                    if (cellToPos.TryGetValue(origBack, out int bp)) newBack = bp;
                    if (cellToPos.TryGetValue(origFront, out int fp)) newFront = fp;
                } else if (s == 0) {
                    int nSign = f.Plane.NormalComponent(axis).Sign;
                    if (nSign > 0) {
                        // Back is on Neg side, Front is on Pos side.
                        if (cellToNeg.TryGetValue(origBack, out int bn)) newBack = bn;
                        if (cellToPos.TryGetValue(origFront, out int fp)) newFront = fp;
                    } else if (nSign < 0) {
                        // Back is on Pos side, Front is on Neg side.
                        if (cellToPos.TryGetValue(origBack, out int bp)) newBack = bp;
                        if (cellToNeg.TryGetValue(origFront, out int fn)) newFront = fn;
                    }
                }

                st.RemapFaceCells(fi, newBack, newFront);
            }

            // Step 5: Emit exact shared polygonal cap faces (directly as polygons with optional holes, ZERO cap triangulation!).
            ExactPlaneKey posAxisPlane = CreateAxisPlane(axis, planeNum, planeDen);
            for (int i = 0; i < splitCellIds.Count; ++i) {
                int oldId = splitCellIds[i];
                CellSplit sp = splits[oldId];
                DirectedEdgeBag edgeBag = capEdgesByCell[oldId];
                if (edgeBag.Count == 0) continue;

                List<Polygon2D> capPolys = ExtractExact2DPolygons(st, edgeBag, posAxisPlane);
                for (int pi = 0; pi < capPolys.Count; ++pi) {
                    Polygon2D poly = capPolys[pi];
                    st.AddFace(new WorkFace {
                        BackCell = sp.NegId,
                        FrontCell = sp.PosId,
                        OuterLoop = poly.OuterLoop,
                        HoleLoops = poly.HoleLoops,
                        Plane = posAxisPlane
                    });
                }
                if (st.MaxFaces > 0 && st.LiveFaceCount > st.MaxFaces) {
                    st.ExceededMaxFaces = true;
                    budgetExceeded = true;
                    return splits;
                }
            }

            return splits;
        }

        sealed class DirectedEdgeBag
        {
            public readonly Dictionary<long, int> Counts = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            public readonly List<long> Keys = new List<long>();
            public int Count => Counts.Count;

            public void Toggle(int u, int v)
            {
                if (u == v) return;
                long rev = DirectedEdgeKey(v, u);
                if (Counts.TryGetValue(rev, out int rc) && rc > 0) {
                    if (rc == 1) Counts.Remove(rev);
                    else Counts[rev] = rc - 1;
                } else {
                    long fwd = DirectedEdgeKey(u, v);
                    if (!Counts.TryGetValue(fwd, out int fc))
                        Keys.Add(fwd);
                    Counts[fwd] = fc + 1;
                }
            }

            public List<long> ExtractSortedActiveEdges(out Dictionary<long, int> rem)
            {
                var sorted = new List<long>(Counts.Count);
                rem = new Dictionary<long, int>(Counts.Count, EdgeKeyComparer.Instance);
                for (int i = 0; i < Keys.Count; ++i) {
                    long k = Keys[i];
                    if (Counts.TryGetValue(k, out int c) && c > 0 && !rem.ContainsKey(k)) {
                        rem[k] = c;
                        for (int t = 0; t < c; ++t)
                            sorted.Add(k);
                    }
                }
                sorted.Sort();
                return sorted;
            }
        }

        static ExactPlaneKey CreateAxisPlane(int axis, BigInteger planeNum, BigInteger planeDen)
        {
            // planeDen * x[axis] = planeNum, normal = +e_axis * planeDen (reduced by gcd).
            if (axis == 0) return ExactPlaneKey.Create(planeDen, BigInteger.Zero, BigInteger.Zero, planeNum);
            if (axis == 1) return ExactPlaneKey.Create(BigInteger.Zero, planeDen, BigInteger.Zero, planeNum);
            return ExactPlaneKey.Create(BigInteger.Zero, BigInteger.Zero, planeDen, planeNum);
        }

        static void MarkCellSide(
            int cellId, sbyte side, ExactPlaneKey plane, bool isBack,
            bool globalSlice, HashSet<int> targetCells, int axis,
            HashSet<int> hasNeg, List<int> hasNegList, HashSet<int> hasPos)
        {
            if (cellId <= 0) return;
            if (!globalSlice && !targetCells.Contains(cellId)) return;
            if (side == -1) {
                if (hasNeg.Add(cellId)) hasNegList.Add(cellId);
            } else if (side == +1) {
                hasPos.Add(cellId);
            } else if (side == 0) {
                int nSign = plane.NormalComponent(axis).Sign;
                if (!isBack) nSign = -nSign;
                if (nSign > 0) {
                    if (hasNeg.Add(cellId)) hasNegList.Add(cellId);
                } else if (nSign < 0) {
                    hasPos.Add(cellId);
                }
            }
        }

        static void ContributeCapEdges(
            List<ExactPoint3> verts,
            WorkFace f, bool reversed, sbyte side,
            int axis, BigInteger planeNum, BigInteger planeDen,
            DirectedEdgeBag capEdges)
        {
            if (side == +1) {
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    for (int k = 0; k < n; ++k) {
                        int u = reversed ? loop[(k + 1) % n] : loop[k];
                        int v = reversed ? loop[k] : loop[(k + 1) % n];
                        if (CompareCoordToPlane(verts[u], axis, planeNum, planeDen) == 0 &&
                            CompareCoordToPlane(verts[v], axis, planeNum, planeDen) == 0) {
                            capEdges.Toggle(u, v);
                        }
                    }
                }
            } else if (side == 0) {
                int nSign = f.Plane.NormalComponent(axis).Sign;
                if (reversed) nSign = -nSign;
                if (nSign < 0) {
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            int u = reversed ? loop[(k + 1) % n] : loop[k];
                            int v = reversed ? loop[k] : loop[(k + 1) % n];
                            capEdges.Toggle(u, v);
                        }
                    }
                }
            }
        }

        static void SplitStraddlingFaceExact(
            SliceState st,
            WorkFace f,
            int axis, BigInteger planeNum, BigInteger planeDen,
            Dictionary<EdgeKey, int> edgeCut,
            List<EdgeKey> edgeCutKeys,
            Dictionary<EdgeKey, int[]> multiEdgeCuts,
            List<EdgeKey> multiEdgeCutKeys,
            List<WorkFace> outFaces, List<sbyte> outSides)
        {
            // Cut line tangent d = N x e_axis points with Neg (x_a < P/Q) to its LEFT on face plane.
            BigInteger dx, dy, dz;
            if (axis == 0) {
                dx = BigInteger.Zero; dy = f.Plane.NZ; dz = -f.Plane.NY;
            } else if (axis == 1) {
                dx = -f.Plane.NZ; dy = BigInteger.Zero; dz = f.Plane.NX;
            } else {
                dx = f.Plane.NY; dy = -f.Plane.NX; dz = BigInteger.Zero;
            }
            BigInteger adx = BigInteger.Abs(dx), ady = BigInteger.Abs(dy), adz = BigInteger.Abs(dz);
            int lineAxis = (adx >= ady && adx >= adz) ? 0 : (ady >= adz ? 1 : 2);
            int lineSign = (lineAxis == 0 ? dx : (lineAxis == 1 ? dy : dz)).Sign;

            var negEdges = new DirectedEdgeBag();
            var posEdges = new DirectedEdgeBag();
            var onPlaneSet = new HashSet<int>();
            var onPlane = new List<int>();

            int loopCount = 1 + f.HoleLoops.Length;
            for (int li = 0; li < loopCount; ++li) {
                int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                int n = loop.Length;
                for (int k = 0; k < n; ++k) {
                    int u = loop[k];
                    int v = loop[(k + 1) % n];
                    int su = CompareCoordToPlane(st.ExactVertices[u], axis, planeNum, planeDen);
                    int sv = CompareCoordToPlane(st.ExactVertices[v], axis, planeNum, planeDen);

                    if (su == 0 && onPlaneSet.Add(u)) onPlane.Add(u);
                    if (sv == 0 && onPlaneSet.Add(v)) onPlane.Add(v);

                    if (su == 0 && sv == 0) {
                        int cmp = CompareCoordsExact(st.ExactVertices[u], st.ExactVertices[v], lineAxis) * lineSign;
                        if (cmp < 0)
                            negEdges.Toggle(u, v);
                        else if (cmp > 0)
                            posEdges.Toggle(u, v);
                    } else if (su <= 0 && sv <= 0) {
                        negEdges.Toggle(u, v);
                    } else if (su >= 0 && sv >= 0) {
                        posEdges.Toggle(u, v);
                    } else {
                        int m = GetOrCreateEdgeCut(st, edgeCut, edgeCutKeys, u, v, axis, planeNum, planeDen);
                        if (onPlaneSet.Add(m)) onPlane.Add(m);
                        if (su < 0) {
                            negEdges.Toggle(u, m);
                            posEdges.Toggle(m, v);
                        } else {
                            posEdges.Toggle(u, m);
                            negEdges.Toggle(m, v);
                        }
                    }
                }
            }

            // Sort all on-plane vertices along +d and close negEdges / posEdges with exact opposite cut segments.
            onPlane.Sort((a, b) => {
                int c = CompareCoordsExact(st.ExactVertices[a], st.ExactVertices[b], lineAxis) * lineSign;
                return c != 0 ? c : a.CompareTo(b);
            });

            // Belt-and-suspenders: if any existing on-plane boundary edge spans intermediate on-plane vertices, subdivide it
            // and record the ordered subdivision so neighbor faces receive the same vertices (zero T-junctions).
            var onPlaneRank = new Dictionary<int, int>(onPlane.Count);
            for (int i = 0; i < onPlane.Count; ++i) onPlaneRank[onPlane[i]] = i;
            SubdivideSpanningOnPlaneEdges(negEdges, onPlane, onPlaneRank, multiEdgeCuts, multiEdgeCutKeys);
            SubdivideSpanningOnPlaneEdges(posEdges, onPlane, onPlaneRank, multiEdgeCuts, multiEdgeCutKeys);

            // Compute net in-degree minus out-degree at each on-plane vertex in negEdges.
            var deltaNeg = new Dictionary<int, int>(onPlane.Count);
            var visitedNegKeys = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ki = 0; ki < negEdges.Keys.Count; ++ki) {
                long ek = negEdges.Keys[ki];
                if (!visitedNegKeys.Add(ek)) continue;
                if (!negEdges.Counts.TryGetValue(ek, out int cnt) || cnt <= 0) continue;
                int u = (int)(ek >> 32);
                int v = (int)(ek & 0xFFFFFFFFL);
                if (onPlaneSet.Contains(u)) {
                    deltaNeg.TryGetValue(u, out int cur);
                    deltaNeg[u] = cur - cnt;
                }
                if (onPlaneSet.Contains(v)) {
                    deltaNeg.TryGetValue(v, out int cur);
                    deltaNeg[v] = cur + cnt;
                }
            }

            int balance = 0;
            for (int i = 0; i + 1 < onPlane.Count; ++i) {
                int w0 = onPlane[i];
                int w1 = onPlane[i + 1];
                if (deltaNeg.TryGetValue(w0, out int d0))
                    balance += d0;
                for (int b = 0; b < balance; ++b) {
                    negEdges.Toggle(w0, w1);
                    posEdges.Toggle(w1, w0);
                }
            }

            List<Polygon2D> negPolys = ExtractExact2DPolygons(st, negEdges, f.Plane);
            for (int i = 0; i < negPolys.Count; ++i) {
                outFaces.Add(new WorkFace {
                    BackCell = f.BackCell,
                    FrontCell = f.FrontCell,
                    OuterLoop = negPolys[i].OuterLoop,
                    HoleLoops = negPolys[i].HoleLoops,
                    Plane = f.Plane
                });
                outSides.Add(-1);
            }

            List<Polygon2D> posPolys = ExtractExact2DPolygons(st, posEdges, f.Plane);
            for (int i = 0; i < posPolys.Count; ++i) {
                outFaces.Add(new WorkFace {
                    BackCell = f.BackCell,
                    FrontCell = f.FrontCell,
                    OuterLoop = posPolys[i].OuterLoop,
                    HoleLoops = posPolys[i].HoleLoops,
                    Plane = f.Plane
                });
                outSides.Add(+1);
            }
        }

        static void SubdivideSpanningOnPlaneEdges(
            DirectedEdgeBag edges,
            List<int> onPlane,
            Dictionary<int, int> onPlaneRank,
            Dictionary<EdgeKey, int[]> multiEdgeCuts,
            List<EdgeKey> multiEdgeCutKeys)
        {
            if (onPlane.Count <= 2) return;
            List<long> splitKeys = null;
            List<int> splitCounts = null;
            var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ki = 0; ki < edges.Keys.Count; ++ki) {
                long key = edges.Keys[ki];
                if (!seen.Add(key)) continue;
                if (!edges.Counts.TryGetValue(key, out int cnt) || cnt <= 0) continue;
                int u = (int)(key >> 32);
                int v = (int)(key & 0xFFFFFFFFL);
                if (onPlaneRank.TryGetValue(u, out int ru) && onPlaneRank.TryGetValue(v, out int rv)) {
                    if (Math.Abs(rv - ru) > 1) {
                        if (splitKeys == null) {
                            splitKeys = new List<long>();
                            splitCounts = new List<int>();
                        }
                        splitKeys.Add(key);
                        splitCounts.Add(cnt);
                    }
                }
            }
            if (splitKeys == null) return;
            for (int i = 0; i < splitKeys.Count; ++i) {
                long key = splitKeys[i];
                int cnt = splitCounts[i];
                edges.Counts.Remove(key);
                int u = (int)(key >> 32);
                int v = (int)(key & 0xFFFFFFFFL);
                int ru = onPlaneRank[u];
                int rv = onPlaneRank[v];
                int step = rv > ru ? 1 : -1;
                for (int r = ru; r != rv; r += step) {
                    int a = onPlane[r], b = onPlane[r + step];
                    for (int c = 0; c < cnt; ++c)
                        edges.Toggle(a, b);
                }

                // Store intermediate vertices ordered from min(u, v) -> max(u, v) so any neighbor face can expand cleanly.
                EdgeKey ek = EdgeKey.Undirected(u, v);
                if (!multiEdgeCuts.ContainsKey(ek)) {
                    int rStart = u < v ? ru : rv;
                    int rEnd = u < v ? rv : ru;
                    int dir = rEnd > rStart ? 1 : -1;
                    int midCount = Math.Abs(rEnd - rStart) - 1;
                    var mids = new int[midCount];
                    int idx = 0;
                    for (int r = rStart + dir; r != rEnd; r += dir)
                        mids[idx++] = onPlane[r];
                    multiEdgeCuts[ek] = mids;
                    multiEdgeCutKeys.Add(ek);
                }
            }
        }

        static void InsertMultiCutVerticesIntoFace(WorkFace f, Dictionary<EdgeKey, int[]> multiEdgeCuts)
        {
            f.OuterLoop = InsertMultiCutVerticesIntoLoop(f.OuterLoop, multiEdgeCuts);
            for (int h = 0; h < f.HoleLoops.Length; ++h)
                f.HoleLoops[h] = InsertMultiCutVerticesIntoLoop(f.HoleLoops[h], multiEdgeCuts);
        }

        static int[] InsertMultiCutVerticesIntoLoop(int[] loop, Dictionary<EdgeKey, int[]> multiEdgeCuts)
        {
            int n = loop.Length;
            bool any = false;
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                if (multiEdgeCuts.ContainsKey(EdgeKey.Undirected(u, v))) {
                    any = true;
                    break;
                }
            }
            if (!any) return loop;

            var expanded = new List<int>(n + 4);
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                expanded.Add(u);
                if (multiEdgeCuts.TryGetValue(EdgeKey.Undirected(u, v), out int[] mids)) {
                    if (u < v) {
                        for (int i = 0; i < mids.Length; ++i) expanded.Add(mids[i]);
                    } else {
                        for (int i = mids.Length - 1; i >= 0; --i) expanded.Add(mids[i]);
                    }
                }
            }
            return expanded.ToArray();
        }

        static void InsertCutVerticesIntoFace(WorkFace f, Dictionary<EdgeKey, int> edgeCut)
        {
            f.OuterLoop = InsertCutVerticesIntoLoop(f.OuterLoop, edgeCut);
            for (int h = 0; h < f.HoleLoops.Length; ++h)
                f.HoleLoops[h] = InsertCutVerticesIntoLoop(f.HoleLoops[h], edgeCut);
        }

        static int[] InsertCutVerticesIntoLoop(int[] loop, Dictionary<EdgeKey, int> edgeCut)
        {
            int n = loop.Length;
            bool any = false;
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                if (edgeCut.TryGetValue(EdgeKey.Undirected(u, v), out int m) && m != u && m != v) {
                    any = true;
                    break;
                }
            }
            if (!any) return loop;

            var expanded = new List<int>(n + 2);
            for (int k = 0; k < n; ++k) {
                int u = loop[k], v = loop[(k + 1) % n];
                expanded.Add(u);
                if (edgeCut.TryGetValue(EdgeKey.Undirected(u, v), out int m) && m != u && m != v)
                    expanded.Add(m);
            }
            return expanded.ToArray();
        }

        static HashSet<int> FindBoundaryOrInterfaceCells(SliceState st)
        {
            var set = new HashSet<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f == null) continue;
                if (f.FrontCell <= 0) {
                    if (f.BackCell > 0) set.Add(f.BackCell);
                } else {
                    if (st.CellMaterials[f.BackCell] != st.CellMaterials[f.FrontCell]) {
                        set.Add(f.BackCell);
                        set.Add(f.FrontCell);
                    }
                }
            }
            return set;
        }

        static void UpdateChildBoxes(
            Dictionary<int, ExactBox3> cellBoxes,
            List<int> active,
            Dictionary<int, CellSplit> splits,
            HashSet<int> hasNeg,
            HashSet<int> hasPos,
            int axis,
            ExactRational c)
        {
            for (int i = 0; i < active.Count; ++i) {
                int oldId = active[i];
                if (!cellBoxes.TryGetValue(oldId, out ExactBox3 b))
                    continue;
                if (splits.TryGetValue(oldId, out CellSplit sp)) {
                    cellBoxes.Remove(oldId);
                    cellBoxes[sp.NegId] = b.WithMax(axis, c);
                    cellBoxes[sp.PosId] = b.WithMin(axis, c);
                } else if (hasNeg.Contains(oldId)) {
                    cellBoxes[oldId] = b.WithMax(axis, c);
                } else if (hasPos.Contains(oldId)) {
                    cellBoxes[oldId] = b.WithMin(axis, c);
                }
            }
        }
    }
}
