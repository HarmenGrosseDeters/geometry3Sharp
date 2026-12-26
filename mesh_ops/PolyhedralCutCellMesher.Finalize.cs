// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

// Cut-cell mesher: shells and cavities, the output mesh, cell statistics and the convexity check
namespace g3
{
    public partial class PolyhedralCutCellMesher
    {
        // ---------------------------------------------------------------------------
        // Step 5: Exact shell splitting, cavity nesting, compaction, and PolyhedralMesh3 build
        // ---------------------------------------------------------------------------

        readonly struct EdgeIncidentFace
        {
            public readonly int LocalFaceIdx;
            public readonly int Dir;
            public EdgeIncidentFace(int localFaceIdx, int dir) { LocalFaceIdx = localFaceIdx; Dir = dir; }
        }

        static PolyhedralMesh3 FinalizeMesh(
            SliceState st, int maxCells, CancellationToken cancellation, out PolyhedralMesherStatus failStatus, out string error)
        {
            failStatus = PolyhedralMesherStatus.TopologyError;
            error = null;
            if (cancellation.IsCancellationRequested) {
                failStatus = PolyhedralMesherStatus.Cancelled;
                error = "operation was cancelled";
                return null;
            }
            st.CompactFaces(rebuildIndices: false);

            // 1. Compact unused vertices in deterministic order.
            var used = new bool[st.ExactVertices.Count];
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                MarkLoopUsed(f.OuterLoop, used);
                for (int h = 0; h < f.HoleLoops.Length; ++h)
                    MarkLoopUsed(f.HoleLoops[h], used);
            }

            var vRemap = new int[st.ExactVertices.Count];
            var compactExact = new List<ExactPoint3>();
            for (int i = 0; i < st.ExactVertices.Count; ++i) {
                if (used[i]) {
                    vRemap[i] = compactExact.Count;
                    compactExact.Add(st.ExactVertices[i]);
                } else {
                    vRemap[i] = -1;
                }
            }
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                RemapLoop(f.OuterLoop, vRemap);
                for (int h = 0; h < f.HoleLoops.Length; ++h)
                    RemapLoop(f.HoleLoops[h], vRemap);
            }

            // 2. Group faces by initial cell ID and split disconnected shells (attaching negative cavities to enclosing outer shells).
            var initialIds = new List<int>(st.CellMaterials.Count);
            for (int cid = 1; cid < st.NextCellId; ++cid) {
                if (st.CellMaterials.ContainsKey(cid))
                    initialIds.Add(cid);
            }

            var cellToFaces = new Dictionary<int, List<int>>(initialIds.Count);
            for (int i = 0; i < initialIds.Count; ++i)
                cellToFaces[initialIds[i]] = new List<int>();
            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace f = st.Faces[fi];
                if (f.BackCell > 0 && cellToFaces.TryGetValue(f.BackCell, out List<int> bl)) bl.Add(fi);
                if (f.FrontCell > 0 && cellToFaces.TryGetValue(f.FrontCell, out List<int> fl)) fl.Add(fi);
            }

            var faceNewBack = new int[st.Faces.Count];
            var faceNewFront = new int[st.Faces.Count];
            for (int i = 0; i < st.Faces.Count; ++i) {
                faceNewBack[i] = -1;
                faceNewFront[i] = -1;
            }

            var finalCellMaterials = new List<int>();
            var finalCellShellCounts = new List<int>();

            for (int ci = 0; ci < initialIds.Count; ++ci) {
                if ((ci & 63) == 0 && cancellation.IsCancellationRequested) {
                    failStatus = PolyhedralMesherStatus.Cancelled;
                    error = "operation was cancelled";
                    return null;
                }
                int oldId = initialIds[ci];
                int matId = st.CellMaterials[oldId];
                List<int> flist = cellToFaces[oldId];
                if (flist.Count == 0) continue;

                int nf = flist.Count;
                var parent = new int[nf];
                for (int i = 0; i < nf; ++i) parent[i] = i;

                // Group incident faces per undirected cell edge; pair manifold (deg 2) directly and
                // radially pair non-manifold edges (deg > 2) using exact BigInteger angular order around +E.
                var edgeFaces = new Dictionary<long, List<EdgeIncidentFace>>(EdgeKeyComparer.Instance);
                var edgeKeys = new List<long>();
                for (int i = 0; i < nf; ++i) {
                    WorkFace f = st.Faces[flist[i]];
                    bool rev = f.BackCell != oldId;
                    int loopCount = 1 + f.HoleLoops.Length;
                    for (int li = 0; li < loopCount; ++li) {
                        int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                        int n = loop.Length;
                        for (int k = 0; k < n; ++k) {
                            int a = rev ? loop[(k + 1) % n] : loop[k];
                            int b = rev ? loop[k] : loop[(k + 1) % n];
                            int dir = a < b ? +1 : -1;
                            long ek = UndirectedEdgeKey(a, b);
                            if (!edgeFaces.TryGetValue(ek, out List<EdgeIncidentFace> inc)) {
                                inc = new List<EdgeIncidentFace>(2);
                                edgeFaces[ek] = inc;
                                edgeKeys.Add(ek);
                            }
                            inc.Add(new EdgeIncidentFace(i, dir));
                        }
                    }
                }

                for (int eki = 0; eki < edgeKeys.Count; ++eki) {
                    long ek = edgeKeys[eki];
                    List<EdgeIncidentFace> inc = edgeFaces[ek];
                    if (inc.Count == 2) {
                        UfUnion(parent, inc[0].LocalFaceIdx, inc[1].LocalFaceIdx);
                    } else if (inc.Count > 2) {
                        PairNonManifoldCellEdgeExact(compactExact, st.Faces, flist, oldId, ek, inc, parent);
                    }
                }

                var compMap = new Dictionary<int, List<int>>();
                var compRoots = new List<int>();
                for (int i = 0; i < nf; ++i) {
                    int r = UfFind(parent, i);
                    if (!compMap.TryGetValue(r, out List<int> list)) {
                        list = new List<int>();
                        compMap[r] = list;
                        compRoots.Add(r);
                    }
                    list.Add(i);
                }
                compRoots.Sort();

                if (compRoots.Count == 1) {
                    if (finalCellMaterials.Count >= maxCells) {
                        failStatus = PolyhedralMesherStatus.BudgetExceeded;
                        error = "Finalized cell count exceeds MaxCells.";
                        return null;
                    }
                    int newCid = finalCellMaterials.Count;
                    finalCellMaterials.Add(matId);
                    finalCellShellCounts.Add(1);
                    AssignShellFaces(st.Faces, flist, compMap[compRoots[0]], oldId, newCid, faceNewBack, faceNewFront);
                } else {
                    var posShells = new List<ShellComponent>();
                    var negShells = new List<ShellComponent>();

                    for (int ri = 0; ri < compRoots.Count; ++ri) {
                        int root = compRoots[ri];
                        List<int> localIndices = compMap[root];
                        ExactRational vol6 = ComputeShellExactVol6(compactExact, st.Faces, flist, localIndices, oldId);
                        var comp = new ShellComponent(root, localIndices, vol6);
                        if (vol6.Sign > 0) posShells.Add(comp);
                        else if (vol6.Sign < 0) negShells.Add(comp);
                        else {
                            error = "Zero-volume shell encountered during cell assembly.";
                            return null;
                        }
                    }

                    var posCellIds = new int[posShells.Count];
                    for (int pi = 0; pi < posShells.Count; ++pi) {
                        if (finalCellMaterials.Count >= maxCells) {
                            failStatus = PolyhedralMesherStatus.BudgetExceeded;
                            error = "Finalized cell count exceeds MaxCells.";
                            return null;
                        }
                        int newCid = finalCellMaterials.Count;
                        posCellIds[pi] = newCid;
                        finalCellMaterials.Add(matId);
                        finalCellShellCounts.Add(1);
                        AssignShellFaces(st.Faces, flist, posShells[pi].LocalFaceIndices, oldId, newCid, faceNewBack, faceNewFront);
                    }

                    // Attach each negative cavity shell to the smallest-volume positive shell enclosing it (exact +X ray test).
                    for (int ni = 0; ni < negShells.Count; ++ni) {
                        ShellComponent neg = negShells[ni];
                        int bestPi = -1;
                        for (int pi = 0; pi < posShells.Count; ++pi) {
                            if (!IsShellInsideShellExact(compactExact, st.Faces, flist, neg.LocalFaceIndices, posShells[pi].LocalFaceIndices, oldId))
                                continue;
                            if (bestPi < 0 || posShells[pi].Vol6.CompareTo(posShells[bestPi].Vol6) < 0)
                                bestPi = pi;
                        }
                        if (bestPi < 0 || posCellIds.Length == 0) {
                            error = "Negative cavity shell is not enclosed by any positive shell.";
                            return null;
                        }
                        int targetCid = posCellIds[bestPi];
                        finalCellShellCounts[targetCid]++;
                        AssignShellFaces(st.Faces, flist, neg.LocalFaceIndices, oldId, targetCid, faceNewBack, faceNewFront);
                    }
                }
            }

            // 3. Build canonical PolyhedralFace array (OwnerCell >= 0, NeighborCell == -1 or NeighborCell > OwnerCell).
            int totalCells = finalCellMaterials.Count;
            var polyFaces = new PolyhedralFace[st.Faces.Count];
            var cellFaceIdsList = new List<int>[totalCells];
            var cellFaceRevList = new List<bool>[totalCells];
            for (int ci = 0; ci < totalCells; ++ci) {
                cellFaceIdsList[ci] = new List<int>();
                cellFaceRevList[ci] = new List<bool>();
            }

            for (int fi = 0; fi < st.Faces.Count; ++fi) {
                WorkFace wf = st.Faces[fi];
                int back = faceNewBack[fi];
                int front = faceNewFront[fi];
                if (back < 0 && front < 0) {
                    error = "Face has no assigned owner or neighbor cell.";
                    return null;
                }
                int[] outer = wf.OuterLoop;
                int[][] holes = wf.HoleLoops;
                ExactPlaneKey plane = wf.Plane;

                // Canonical OpenFOAM orientation:
                // - Boundary face: OwnerCell >= 0, NeighborCell = -1 (outward normal to void).
                // - Internal face: 0 <= OwnerCell < NeighborCell (outward normal from OwnerCell to NeighborCell).
                bool flip = false;
                if (back < 0 && front >= 0) {
                    flip = true;
                } else if (back >= 0 && front >= 0 && back > front) {
                    flip = true;
                }

                int owner = flip ? front : back;
                int neighbor = flip ? back : front;
                if (flip) {
                    outer = ReverseLoop(outer);
                    if (holes.Length > 0) {
                        var revHoles = new int[holes.Length][];
                        for (int h = 0; h < holes.Length; ++h)
                            revHoles[h] = ReverseLoop(holes[h]);
                        holes = revHoles;
                    }
                    plane = plane.Flipped();
                }

                polyFaces[fi] = new PolyhedralFace(fi, owner, neighbor, outer, holes, plane);
                cellFaceIdsList[owner].Add(fi);
                cellFaceRevList[owner].Add(false);
                if (neighbor >= 0) {
                    cellFaceIdsList[neighbor].Add(fi);
                    cellFaceRevList[neighbor].Add(true);
                }
            }

            // 4. Convert exact vertices to correctly rounded world-space doubles.
            var worldVerts = new Vector3d[compactExact.Count];
            for (int i = 0; i < compactExact.Count; ++i)
                worldVerts[i] = compactExact[i].ToVector3d(st.ScaleExponent);

            // 5. Build PolyhedralCell array with exact volume, convexity, star-shapedness, and pure-hex tags.
            // Precompute exact 6*V divergence contribution once per shared face (reused with opposite sign by NeighborCell).
            var faceVol6 = new ExactRational[polyFaces.Length];
            for (int fi = 0; fi < polyFaces.Length; ++fi) {
                PolyhedralFace pf = polyFaces[fi];
                faceVol6[fi] = ComputeFaceVol6Term(compactExact, pf.OuterLoop, pf.HoleLoops, reversed: false);
            }

            var polyCells = new PolyhedralCell[totalCells];
            var cellVolTerms = new List<ExactRational>(16);
            for (int ci = 0; ci < totalCells; ++ci) {
                if ((ci & 63) == 0 && cancellation.IsCancellationRequested) {
                    failStatus = PolyhedralMesherStatus.Cancelled;
                    error = "operation was cancelled";
                    return null;
                }
                int[] fids = cellFaceIdsList[ci].ToArray();
                bool[] frev = cellFaceRevList[ci].ToArray();
                int shellCount = finalCellShellCounts[ci];

                cellVolTerms.Clear();
                for (int k = 0; k < fids.Length; ++k) {
                    ExactRational fv = faceVol6[fids[k]];
                    if (fv.Sign != 0)
                        cellVolTerms.Add(frev[k] ? (ExactRational.Zero - fv) : fv);
                }
                ExactRational vol6 = ExactRational.Sum(cellVolTerms);
                double vol = vol6.Sign == 0 ? 0.0 : ExactPoint3.ToDouble(vol6.Num, vol6.Den * 6, 3 * st.ScaleExponent);
                double area = ComputeCellSurfaceArea(worldVerts, polyFaces, fids);

                Vector3d centroid = ComputeCellVertexStats(compactExact, worldVerts, polyFaces, fids,
                    out int distinctVertCount, out bool anyHole, out bool allQuadsNoCollinear);

                bool isConvex = shellCount == 1 && !anyHole && vol6.Sign > 0 &&
                    CheckCellConvexExact(compactExact, polyFaces, fids, frev, ref st.ConvexCheckEdgeVisitCount);
                bool isStarShaped = isConvex;
                if (!isStarShaped && shellCount == 1 &&
                    !(double.IsNaN(centroid.x) || double.IsInfinity(centroid.x) ||
                      double.IsNaN(centroid.y) || double.IsInfinity(centroid.y) ||
                      double.IsNaN(centroid.z) || double.IsInfinity(centroid.z))) {
                    ExactPoint3 dyadicCenter = WorldDoubleToExactPoint(centroid, st.ScaleExponent);
                    isStarShaped = CheckPointStrictlyInsideCellExact(dyadicCenter, polyFaces, fids, frev);
                }
                bool isPureHex = isConvex && fids.Length == 6 && distinctVertCount == 8 && allQuadsNoCollinear;

                polyCells[ci] = new PolyhedralCell(
                    ci, finalCellMaterials[ci], fids, frev, shellCount,
                    vol6, vol, area, centroid, isPureHex, isConvex, isStarShaped);
            }

            return new PolyhedralMesh3(st.ScaleExponent, compactExact.ToArray(), worldVerts, polyFaces, polyCells);
        }

        sealed class ShellComponent
        {
            public readonly int Root;
            public readonly List<int> LocalFaceIndices;
            public readonly ExactRational Vol6;
            public ShellComponent(int root, List<int> localFaceIndices, ExactRational vol6)
            {
                Root = root; LocalFaceIndices = localFaceIndices; Vol6 = vol6;
            }
        }

        static void MarkLoopUsed(int[] loop, bool[] used)
        {
            for (int i = 0; i < loop.Length; ++i) used[loop[i]] = true;
        }

        static void RemapLoop(int[] loop, int[] remap)
        {
            for (int i = 0; i < loop.Length; ++i) loop[i] = remap[loop[i]];
        }

        static int[] ReverseLoop(int[] loop)
        {
            int n = loop.Length;
            var rev = new int[n];
            for (int i = 0; i < n; ++i) rev[i] = loop[n - 1 - i];
            return rev;
        }

        static int UfFind(int[] p, int x)
        {
            while (p[x] != x) {
                p[x] = p[p[x]];
                x = p[x];
            }
            return x;
        }

        static void UfUnion(int[] p, int a, int b)
        {
            a = UfFind(p, a);
            b = UfFind(p, b);
            if (a == b) return;
            if (a < b) p[b] = a; else p[a] = b;
        }

        static void PairNonManifoldCellEdgeExact(
            List<ExactPoint3> verts,
            List<WorkFace> faces,
            List<int> flist,
            int oldId,
            long edgeKey,
            List<EdgeIncidentFace> inc,
            int[] parent)
        {
            int u = (int)(edgeKey >> 32);
            int v = (int)(edgeKey & 0xFFFFFFFFL);
            ExactPoint3 pu = verts[u];
            ExactPoint3 pv = verts[v];
            BigInteger ex = pv.X * pu.W - pu.X * pv.W;
            BigInteger ey = pv.Y * pu.W - pu.Y * pv.W;
            BigInteger ez = pv.Z * pu.W - pu.Z * pv.W;

            int m = inc.Count;
            var tx = new BigInteger[m];
            var ty = new BigInteger[m];
            var tz = new BigInteger[m];
            for (int i = 0; i < m; ++i) {
                WorkFace f = faces[flist[inc[i].LocalFaceIdx]];
                bool rev = f.BackCell != oldId;
                BigInteger nx = rev ? -f.Plane.NX : f.Plane.NX;
                BigInteger ny = rev ? -f.Plane.NY : f.Plane.NY;
                BigInteger nz = rev ? -f.Plane.NZ : f.Plane.NZ;
                BigInteger dex = inc[i].Dir > 0 ? ex : -ex;
                BigInteger dey = inc[i].Dir > 0 ? ey : -ey;
                BigInteger dez = inc[i].Dir > 0 ? ez : -ez;
                // Inward face half-plane tangent T = N_out x (dir * E).
                tx[i] = ny * dez - nz * dey;
                ty[i] = nz * dex - nx * dez;
                tz[i] = nx * dey - ny * dex;
            }

            // Right-handed orthogonal basis (R, Q) perpendicular to +E:
            // R = T[0], Q = E x R (90 deg CCW from R around +E).
            BigInteger rx = tx[0], ry = ty[0], rz = tz[0];
            BigInteger qx = ey * rz - ez * ry;
            BigInteger qy = ez * rx - ex * rz;
            BigInteger qz = ex * ry - ey * rx;

            var px = new BigInteger[m];
            var py = new BigInteger[m];
            var half = new int[m];
            var order = new int[m];
            for (int i = 0; i < m; ++i) {
                order[i] = i;
                BigInteger x = tx[i] * rx + ty[i] * ry + tz[i] * rz;
                BigInteger y = tx[i] * qx + ty[i] * qy + tz[i] * qz;
                px[i] = x;
                py[i] = y;
                half[i] = (y.Sign > 0 || (y.Sign == 0 && x.Sign > 0)) ? 0 : 1;
            }

            Array.Sort(order, (a, b) => {
                if (half[a] != half[b]) return half[a].CompareTo(half[b]);
                int cross = (px[a] * py[b] - py[a] * px[b]).Sign;
                if (cross != 0) return -cross;
                return inc[a].LocalFaceIdx.CompareTo(inc[b].LocalFaceIdx);
            });

            // Walking CCW around +E, E x T = dir * |E|^2 * N_out.
            // Each solid wedge begins at dir == -1 and ends at the next CCW dir == +1 face.
            for (int k = 0; k < m; ++k) {
                EdgeIncidentFace cur = inc[order[k]];
                EdgeIncidentFace nxt = inc[order[(k + 1) % m]];
                if (cur.Dir < 0 && nxt.Dir > 0)
                    UfUnion(parent, cur.LocalFaceIdx, nxt.LocalFaceIdx);
            }
        }

        static void AssignShellFaces(
            List<WorkFace> faces, List<int> flist, List<int> localIndices,
            int oldId, int newCid, int[] faceNewBack, int[] faceNewFront)
        {
            for (int i = 0; i < localIndices.Count; ++i) {
                int fi = flist[localIndices[i]];
                if (faces[fi].BackCell == oldId) faceNewBack[fi] = newCid;
                if (faces[fi].FrontCell == oldId) faceNewFront[fi] = newCid;
            }
        }

        static ExactRational ComputeFaceVol6Term(List<ExactPoint3> verts, int[] outerLoop, int[][] holeLoops, bool reversed)
        {
            ExactPoint3 p0 = verts[outerLoop[0]];
            int loopCount = 1 + holeLoops.Length;
            var terms = new List<ExactRational>(outerLoop.Length);
            for (int li = 0; li < loopCount; ++li) {
                int[] loop = li == 0 ? outerLoop : holeLoops[li - 1];
                int n = loop.Length;
                for (int k = 0; k < n; ++k) {
                    int ia = reversed ? loop[(k + 1) % n] : loop[k];
                    int ib = reversed ? loop[k] : loop[(k + 1) % n];
                    if (ia == outerLoop[0] || ib == outerLoop[0]) continue;
                    ExactPoint3 pa = verts[ia];
                    ExactPoint3 pb = verts[ib];
                    BigInteger det = ExactPoint3.Det3(p0.X, p0.Y, p0.Z, pa.X, pa.Y, pa.Z, pb.X, pb.Y, pb.Z);
                    if (!det.IsZero)
                        terms.Add(ExactRational.Create(det, p0.W * pa.W * pb.W));
                }
            }
            return ExactRational.Sum(terms);
        }

        static ExactRational ComputeShellExactVol6(
            List<ExactPoint3> verts, List<WorkFace> faces, List<int> flist, List<int> localIndices, int cellId)
        {
            var terms = new List<ExactRational>(localIndices.Count);
            for (int i = 0; i < localIndices.Count; ++i) {
                WorkFace f = faces[flist[localIndices[i]]];
                bool rev = f.BackCell != cellId;
                ExactRational term = ComputeFaceVol6Term(verts, f.OuterLoop, f.HoleLoops, rev);
                if (term.Sign != 0)
                    terms.Add(term);
            }
            return ExactRational.Sum(terms);
        }

        static bool IsShellInsideShellExact(
            List<ExactPoint3> verts, List<WorkFace> faces, List<int> flist,
            List<int> innerLocal, List<int> outerLocal, int cellId)
        {
            // Collect all vertices of outer shell (outer loops and hole loops) and prefer a sample vertex not shared with outer.
            var outerVerts = new HashSet<int>();
            for (int i = 0; i < outerLocal.Count; ++i) {
                WorkFace f = faces[flist[outerLocal[i]]];
                for (int k = 0; k < f.OuterLoop.Length; ++k) outerVerts.Add(f.OuterLoop[k]);
                for (int h = 0; h < f.HoleLoops.Length; ++h) {
                    int[] hole = f.HoleLoops[h];
                    for (int k = 0; k < hole.Length; ++k) outerVerts.Add(hole[k]);
                }
            }

            ExactPoint3 sample = verts[faces[flist[innerLocal[0]]].OuterLoop[0]];
            bool foundStrict = false;
            for (int i = 0; i < innerLocal.Count && !foundStrict; ++i) {
                WorkFace f = faces[flist[innerLocal[i]]];
                for (int k = 0; k < f.OuterLoop.Length; ++k) {
                    int vid = f.OuterLoop[k];
                    if (!outerVerts.Contains(vid)) {
                        sample = verts[vid];
                        foundStrict = true;
                        break;
                    }
                }
            }

            // Exact +X ray parity against outer shell using infinitesimally shifted ray (sample.y + eps, sample.z + eps^2).
            int crossings = 0;
            for (int i = 0; i < outerLocal.Count; ++i) {
                WorkFace f = faces[flist[outerLocal[i]]];
                if (f.Plane.NX.IsZero) continue; // vertical face parallel to +X ray

                // Check if (sample.y + eps, sample.z + eps^2) lies in 2D (y, z) projection of face f.
                bool inFace = PointInLoop2DExact(sample, verts, f.OuterLoop, 1, 2);
                for (int h = 0; h < f.HoleLoops.Length; ++h) {
                    if (PointInLoop2DExact(sample, verts, f.HoleLoops[h], 1, 2))
                        inFace = !inFace;
                }
                if (!inFace) continue;

                // Evaluate x_plane at (sample.Y/W + eps, sample.Z/W + eps^2):
                // NX * (x_plane - sx/sw) = (D*sw - NX*sx - NY*sy - NZ*sz)/sw - NY*eps - NZ*eps^2
                BigInteger rhs = f.Plane.D * sample.W - f.Plane.NX * sample.X - f.Plane.NY * sample.Y - f.Plane.NZ * sample.Z;
                int xDiffSign;
                if (!rhs.IsZero) {
                    xDiffSign = rhs.Sign * f.Plane.NX.Sign;
                } else if (!f.Plane.NY.IsZero) {
                    xDiffSign = -f.Plane.NY.Sign * f.Plane.NX.Sign;
                } else if (!f.Plane.NZ.IsZero) {
                    xDiffSign = -f.Plane.NZ.Sign * f.Plane.NX.Sign;
                } else {
                    xDiffSign = 0;
                }
                if (xDiffSign > 0)
                    crossings++;
            }
            return (crossings & 1) == 1;
        }

        static double ComputeCellSurfaceArea(Vector3d[] worldVerts, PolyhedralFace[] faces, int[] fids)
        {
            double total = 0.0;
            for (int i = 0; i < fids.Length; ++i) {
                PolyhedralFace f = faces[fids[i]];
                Vector3d p0 = worldVerts[f.OuterLoop[0]];
                double maxDiff = 0.0;
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    for (int k = 0; k < loop.Length; ++k) {
                        Vector3d d = worldVerts[loop[k]] - p0;
                        double ax = Math.Abs(d.x);
                        double ay = Math.Abs(d.y);
                        double az = Math.Abs(d.z);
                        double m = ax > ay ? ax : ay;
                        if (az > m) m = az;
                        if (m > maxDiff) maxDiff = m;
                    }
                }
                if (!(maxDiff > 0.0) || double.IsInfinity(maxDiff))
                    continue;

                // Power-of-two scale differences before cross product to avoid underflow on 2^-200 or overflow on 2^200.
                int shift = -ExactMeshBoolean.ilogb_pos(maxDiff);
                Vector3d vecArea = Vector3d.Zero;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    int n = loop.Length;
                    for (int k = 0; k < n; ++k) {
                        Vector3d da = worldVerts[loop[k]] - p0;
                        Vector3d db = worldVerts[loop[(k + 1) % n]] - p0;
                        var a = new Vector3d(
                            ExactMeshBoolean.ldexp_exact(da.x, shift),
                            ExactMeshBoolean.ldexp_exact(da.y, shift),
                            ExactMeshBoolean.ldexp_exact(da.z, shift));
                        var b = new Vector3d(
                            ExactMeshBoolean.ldexp_exact(db.x, shift),
                            ExactMeshBoolean.ldexp_exact(db.y, shift),
                            ExactMeshBoolean.ldexp_exact(db.z, shift));
                        vecArea += a.Cross(b);
                    }
                }
                double scaledArea = 0.5 * vecArea.Length;
                total += ExactMeshBoolean.ldexp_exact(scaledArea, -2 * shift);
            }
            return total;
        }

        static Vector3d ComputeCellVertexStats(
            List<ExactPoint3> exactVerts, Vector3d[] worldVerts, PolyhedralFace[] faces, int[] fids,
            out int distinctVertCount, out bool anyHole, out bool allQuadsNoCollinear)
        {
            anyHole = false;
            allQuadsNoCollinear = true;
            var vertSet = new HashSet<int>();
            var vertList = new List<int>();

            for (int i = 0; i < fids.Length; ++i) {
                PolyhedralFace f = faces[fids[i]];
                if (f.HoleLoops.Length > 0) {
                    anyHole = true;
                    allQuadsNoCollinear = false;
                }
                if (f.OuterLoop.Length != 4)
                    allQuadsNoCollinear = false;
                else if (allQuadsNoCollinear) {
                    for (int k = 0; k < 4; ++k) {
                        if (PolyhedralMesh3.AreCollinearExact(
                            exactVerts[f.OuterLoop[(k + 3) & 3]],
                            exactVerts[f.OuterLoop[k]],
                            exactVerts[f.OuterLoop[(k + 1) & 3]])) {
                            allQuadsNoCollinear = false;
                            break;
                        }
                    }
                }
                int loopCount = 1 + f.HoleLoops.Length;
                for (int li = 0; li < loopCount; ++li) {
                    int[] loop = li == 0 ? f.OuterLoop : f.HoleLoops[li - 1];
                    for (int k = 0; k < loop.Length; ++k) {
                        if (vertSet.Add(loop[k]))
                            vertList.Add(loop[k]);
                    }
                }
            }

            distinctVertCount = vertList.Count;
            if (distinctVertCount == 0)
                return Vector3d.Zero;

            vertList.Sort();
            double invN = 1.0 / distinctVertCount;
            double cx = 0.0, cy = 0.0, cz = 0.0;
            for (int i = 0; i < vertList.Count; ++i) {
                Vector3d p = worldVerts[vertList[i]];
                cx += p.x * invN;
                cy += p.y * invN;
                cz += p.z * invN;
            }
            return new Vector3d(cx, cy, cz);
        }

        static ExactPoint3 WorldDoubleToExactPoint(Vector3d p, int scaleExp)
        {
            CoordToExact(p.x, scaleExp, out BigInteger nx, out int sx);
            CoordToExact(p.y, scaleExp, out BigInteger ny, out int sy);
            CoordToExact(p.z, scaleExp, out BigInteger nz, out int sz);
            int maxShift = Math.Max(sx, Math.Max(sy, sz));
            if (maxShift > sx) nx <<= (maxShift - sx);
            if (maxShift > sy) ny <<= (maxShift - sy);
            if (maxShift > sz) nz <<= (maxShift - sz);
            BigInteger w = BigInteger.One << maxShift;
            return ExactPoint3.Create(nx, ny, nz, w);
        }

        static void CoordToExact(double v, int scaleExp, out BigInteger num, out int denShift)
        {
            if (v == 0.0) {
                num = BigInteger.Zero;
                denShift = 0;
                return;
            }
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            int diff = e - scaleExp;
            if (diff >= 0) {
                num = m << diff;
                denShift = 0;
            } else {
                num = m;
                denShift = -diff;
            }
        }

        /// <summary>
        /// Exact O(E) global convexity certificate for an embedded, positively oriented polyhedral cell shell.
        /// By Tietze (1928) / van Heijenoort (1952) / Mehlhorn et al. (1999), an embedded closed connected
        /// vertex-and-edge-manifold genus-0 polyhedral surface (chi = V - E + F = 2 with connected face-edge dual
        /// graph) whose every shared edge has dihedral angle &lt;= pi (verified via exact triple product
        /// n_A . (d_A x n_B) &lt; 0 for non-coplanar faces and planeA == planeB for coplanar faces) is globally convex,
        /// even when coplanar faces are partitioned into non-convex 2D sub-polygons along material interfaces.
        /// </summary>
        internal static bool CheckCellConvexExact(
            List<ExactPoint3> exactVerts, PolyhedralFace[] faces, int[] fids, bool[] frev, ref long edgeVisitCount)
        {
            int faceCount = fids.Length;
            if (faceCount < 4) return false;

            var planes = new ExactPlaneKey[faceCount];
            for (int i = 0; i < faceCount; ++i) {
                ExactPlaneKey basePlane = faces[fids[i]].ExactPlane;
                planes[i] = frev[i] ? basePlane.Flipped() : basePlane;
            }

            // Pair every undirected cell edge in O(E), check opposite outward half-edge directions, verify dihedral
            // angle <= pi via exact BigInteger triple product n_A . (d_A x n_B), and build the flat face-edge dual graph.
            var vertSet = new HashSet<int>();
            var edgeFirst = new Dictionary<EdgeKey, int>(faceCount * 2);
            var adjHead = new int[faceCount];
            for (int i = 0; i < faceCount; ++i)
                adjHead[i] = -1;
            var adjTo = new List<int>(faceCount * 3);
            var adjNext = new List<int>(faceCount * 3);

            int uniqueEdges = 0;

            for (int i = 0; i < faceCount; ++i) {
                int[] loop = faces[fids[i]].OuterLoop;
                int n = loop.Length;
                if (n < 3) return false;
                bool rev = frev[i];
                for (int k = 0; k < n; ++k) {
                    int u = rev ? loop[(k + 1) % n] : loop[k];
                    int v = rev ? loop[k] : loop[(k + 1) % n];
                    if (u == v) return false;
                    vertSet.Add(u);

                    bool fwd = u < v;
                    EdgeKey ek = fwd ? new EdgeKey(u, v) : new EdgeKey(v, u);
                    int encoded = fwd ? (i + 1) : -(i + 1);

                    if (!edgeFirst.TryGetValue(ek, out int prevEnc)) {
                        edgeFirst[ek] = encoded;
                        uniqueEdges++;
                    } else {
                        if (prevEnc == 0)
                            return false; // >2 faces on one cell edge (non-manifold)
                        if ((prevEnc > 0) == (encoded > 0))
                            return false; // same outward half-edge direction (inconsistent orientation)

                        int firstLocal = prevEnc > 0 ? (prevEnc - 1) : (-prevEnc - 1);
                        if (firstLocal == i)
                            return false; // face meets itself along an edge

                        edgeFirst[ek] = 0;
                        edgeVisitCount++;

                        ExactPlaneKey planeA = planes[firstLocal];
                        ExactPlaneKey planeB = planes[i];
                        if (!planeA.Equals(planeB)) {
                            // Face i traverses u -> v, so firstLocal traverses d = v -> u (opposite sign -> pu - pv).
                            // Inward tangent of face i from edge is w_B = d x n_B; dihedral < pi iff n_A . w_B < 0.
                            // Opposite coplanar folds (n_A == -n_B) also yield dihedral == 0 and are rejected here.
                            ExactPoint3 pu = exactVerts[u];
                            ExactPoint3 pv = exactVerts[v];
                            BigInteger dx = pu.X * pv.W - pv.X * pu.W;
                            BigInteger dy = pu.Y * pv.W - pv.Y * pu.W;
                            BigInteger dz = pu.Z * pv.W - pv.Z * pu.W;
                            BigInteger wx = dy * planeB.NZ - dz * planeB.NY;
                            BigInteger wy = dz * planeB.NX - dx * planeB.NZ;
                            BigInteger wz = dx * planeB.NY - dy * planeB.NX;
                            BigInteger dihedral = planeA.NX * wx + planeA.NY * wy + planeA.NZ * wz;
                            if (dihedral.Sign >= 0)
                                return false; // > 0: strictly reflex dihedral; == 0: degenerate/parallel/coplanar fold
                        }

                        int eIdx1 = adjTo.Count;
                        adjTo.Add(i);
                        adjNext.Add(adjHead[firstLocal]);
                        adjHead[firstLocal] = eIdx1;

                        int eIdx2 = adjTo.Count;
                        adjTo.Add(firstLocal);
                        adjNext.Add(adjHead[i]);
                        adjHead[i] = eIdx2;
                    }
                }
            }

            // Verify face-edge dual graph is connected (k == 1; FinalizeMesh already guarantees shellCount == 1 in
            // production, while keeping CheckCellConvexExact standalone for direct unit tests).
            // Together with edge-manifoldness (<= 2 oppositely oriented faces per edge) and chi == 2:
            // any connected orientable surface with b >= 1 unpaired boundary loops has V - E + F <= 2 - 2g - b <= 1 < 2
            // (vertex pinches only reduce V), so chi == 2 simultaneously forces b = 0 (closed), g = 0, and c(v) = 1.
            var visited = new bool[faceCount];
            var stack = new int[faceCount];
            int sp = 0;
            visited[0] = true;
            stack[sp++] = 0;
            int visitedCount = 1;
            while (sp > 0) {
                int cur = stack[--sp];
                for (int e = adjHead[cur]; e >= 0; e = adjNext[e]) {
                    int nb = adjTo[e];
                    if (!visited[nb]) {
                        visited[nb] = true;
                        stack[sp++] = nb;
                        visitedCount++;
                    }
                }
            }
            if (visitedCount != faceCount)
                return false;

            return vertSet.Count - uniqueEdges + faceCount == 2;
        }

        static bool CheckPointStrictlyInsideCellExact(
            ExactPoint3 pt, PolyhedralFace[] faces, int[] fids, bool[] frev)
        {
            for (int i = 0; i < fids.Length; ++i) {
                ExactPlaneKey plane = frev[i] ? faces[fids[i]].ExactPlane.Flipped() : faces[fids[i]].ExactPlane;
                if (plane.SignedEval(pt).Sign >= 0)
                    return false;
            }
            return true;
        }
    }
}
