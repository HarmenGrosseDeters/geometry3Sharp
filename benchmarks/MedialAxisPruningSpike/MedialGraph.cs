// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

namespace MedialAxisPruningSpike
{
    public enum PruningMethod
    {
        RawVoronoi,
        LengthPrune1x,
        LengthPrune2x,
        LengthPrune3x,
        LambdaMA1x,
        LambdaMA2x,
        ThetaSMA30,
        ThetaSMA60,
        CarriedFlowTet,
        CarriedFlowExcl
    }

    public enum MutantMode
    {
        None = 0,
        DeskNoteThresholdDelta = 1,
        DisableCycleGuard = 2,
        DisableKirchhoffAccumulation = 3,
        DisableBallClip = 4,
        DisableCanonicalSort = 5
    }

    public sealed class MedialNode
    {
        public int Id;
        public Vector3d Center;
        public double Radius;
        public double TetVolume;
        public double FootprintArea;
        public double CircumradiusF;   // smallest enclosing ball of contact sites (lambda-MA)
        public double SeparationAngle; // max contact pair angle in degrees (theta-SMA)
        public bool HasInteriorCircumcenter;
        public int[] ContactSites;
    }

    public sealed class MedialEdge
    {
        public int A;
        public int B;
        public double Length;
    }

    public sealed class MedialFace
    {
        public int Id;
        public int[] EdgeIds;
        public int[] VertexIds;
    }

    public sealed class PrunedGraphMetrics
    {
        public PruningMethod Method;
        public int Nodes;
        public int Edges;
        public int Faces;
        public int Leaves;
        public int Junctions;
        public int SheetCount;
        public int CurveBranches;
        public int Branches;
        public int Betti0;
        public int Betti1;
        public int Betti2;
        public double CoveredSurfaceFraction;
        public double MaxSurfaceGapOverDiag;
        public double ElapsedMs;
        public long NormalizedChecksum;
        public List<MedialNode> SurvivingNodes;
        public List<MedialEdge> SurvivingEdges;
        public List<MedialFace> SurvivingFaces;
    }

    public sealed class MedialExtractionResult
    {
        public int InputTriangles;
        public int InputVertices;
        public int SampleSites;
        public int DelaunayCells;
        public int RawInteriorTets;
        public double Diag;
        public int ScaleExp;
        public Vector3d NormShift;
        public double TotalSurfaceArea;
        public double PartitionedFootprintArea;
        public double ExtractMs;
        public bool TimedOut;
        public List<MedialNode> Nodes = new List<MedialNode>();
        public List<MedialEdge> Edges = new List<MedialEdge>();
        public List<MedialFace> Faces = new List<MedialFace>();
        public Vector3d[] SamplePositionsNorm;
        public double[] SampleAreasNorm;
    }

    /// <summary>
    /// Standalone Step 3 research spike extracting the exact 3D interior Delaunay dual Voronoi 2-complex
    /// via g3.Delaunay3 + FastWindingNumber and comparing Whitehead homotopy-preserving collapses under
    /// carried volume/flow against branch length, lambda-MA, and theta-SMA on identical complexes.
    /// </summary>
    public sealed class MedialPruningRunner
    {
        public MutantMode Mutant { get; set; } = MutantMode.None;
        public double TimeoutSeconds { get; set; } = 25.0;

        // Per-instance cached reference solely verified to invalidate cleanly across different meshes/stamps/modes.
        DMesh3 lastMesh;
        int lastStamp = -1;
        DMeshAABBTree3 lastNormTree;
        int lastExp;
        MutantMode lastMutant = MutantMode.None;

        public MedialExtractionResult Extract(DMesh3 mesh)
        {
            var sw = Stopwatch.StartNew();
            var res = new MedialExtractionResult();
            if (mesh == null || mesh.TriangleCount == 0)
                return res;

            res.InputTriangles = mesh.TriangleCount;
            res.InputVertices = mesh.VertexCount;

            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                bounds.Contain(mesh.GetVertex(tv.a));
                bounds.Contain(mesh.GetVertex(tv.b));
                bounds.Contain(mesh.GetVertex(tv.c));
            }
            double maxExt = Math.Max(Math.Max(bounds.Width, bounds.Height), bounds.Depth);
            if (!(maxExt > 0) || double.IsNaN(maxExt) || double.IsInfinity(maxExt))
                return res;

            res.Diag = bounds.DiagonalLength;
            if (!double.IsFinite(res.Diag) || !(res.Diag > 0))
                return res;
            int exp = Math.ILogB(maxExt);
            res.ScaleExp = exp;

            // Power-of-2 prescaling with dyadic translation when far from the origin, keeping 2^k geometry bits intact.
            Vector3d centerNorm = ScaleVec(bounds.Center, -exp);
            if (!IsFinite(centerNorm))
                return res;
            double shiftThreshold = 3.5;
            Vector3d dyadicShift = (Math.Abs(centerNorm.x) > shiftThreshold || Math.Abs(centerNorm.y) > shiftThreshold || Math.Abs(centerNorm.z) > shiftThreshold)
                ? new Vector3d(Math.Round(centerNorm.x), Math.Round(centerNorm.y), Math.Round(centerNorm.z))
                : Vector3d.Zero;
            res.NormShift = dyadicShift;

            // Canonicalize vertex and triangle iteration order unless DisableCanonicalSort mutant is active.
            var origVerts = new List<(int OrigVid, Vector3d Pos)>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = ScaleVec(mesh.GetVertex(vid), -exp) - dyadicShift;
                origVerts.Add((vid, p));
            }
            if (Mutant != MutantMode.DisableCanonicalSort) {
                origVerts.Sort((u, v) => {
                    int cmp = CompareVecLex(u.Pos, v.Pos);
                    return cmp != 0 ? cmp : u.OrigVid.CompareTo(v.OrigVid);
                });
            }

            DMesh3 normMesh = new DMesh3(MeshComponents.None);
            int[] vMap = new int[mesh.MaxVertexID];
            Array.Fill(vMap, -1);
            for (int i = 0; i < origVerts.Count; ++i)
                vMap[origVerts[i].OrigVid] = normMesh.AppendVertex(origVerts[i].Pos);

            var tris = new List<(int A, int B, int C)>(mesh.TriangleCount);
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                int a = vMap[t.a], b = vMap[t.b], c = vMap[t.c];
                if (a < 0 || b < 0 || c < 0 || a == b || b == c || c == a)
                    continue;
                if (Mutant != MutantMode.DisableCanonicalSort) {
                    if (b < a && b < c) { (a, b, c) = (b, c, a); }
                    else if (c < a && c < b) { (a, b, c) = (c, a, b); }
                }
                tris.Add((a, b, c));
            }
            if (Mutant != MutantMode.DisableCanonicalSort) {
                tris.Sort((u, v) => {
                    int cmp = u.A.CompareTo(v.A);
                    if (cmp != 0) return cmp;
                    cmp = u.B.CompareTo(v.B);
                    return cmp != 0 ? cmp : u.C.CompareTo(v.C);
                });
            }
            for (int i = 0; i < tris.Count; ++i)
                normMesh.AppendTriangle(tris[i].A, tris[i].B, tris[i].C);

            // Build or invalidate spatial tree (never reuse stale tree when mesh or ShapeTimestamp changes).
            if (!ReferenceEquals(lastMesh, mesh) || lastStamp != mesh.ShapeTimestamp || lastExp != exp || lastMutant != Mutant || lastNormTree == null) {
                lastNormTree = new DMeshAABBTree3(normMesh, true);
                lastNormTree.WindingNumber(Vector3d.Zero);
                lastMesh = mesh;
                lastStamp = mesh.ShapeTimestamp;
                lastExp = exp;
                lastMutant = Mutant;
            }
            DMeshAABBTree3 tree = lastNormTree;

            // Collect deduplicated surface sample sites with exact surface area partition in canonical mesh order.
            double normAreaTotal = 0.0;
            var sitePositions = new List<Vector3d>(normMesh.VertexCount * 2);
            var siteAreas = new List<double>(normMesh.VertexCount * 2);
            var vertKeyToSite = new Dictionary<(long, long, long), int>(normMesh.VertexCount * 2);

            int addSite(Vector3d pos, double area)
            {
                var key = (
                    (long)Math.Round(pos.x * 1e11),
                    (long)Math.Round(pos.y * 1e11),
                    (long)Math.Round(pos.z * 1e11)
                );
                if (vertKeyToSite.TryGetValue(key, out int idx)) {
                    siteAreas[idx] += area;
                    return idx;
                }
                idx = sitePositions.Count;
                vertKeyToSite[key] = idx;
                sitePositions.Add(pos);
                siteAreas.Add(area);
                return idx;
            }

            Vector3d CanonicalEdgeLerp(Vector3d p1, int k1, Vector3d p2, int k2, int denom)
            {
                if (Mutant != MutantMode.DisableCanonicalSort && CompareVecLex(p1, p2) > 0)
                    return CanonicalEdgeLerp(p2, k2, p1, k1, denom);
                return ((double)k1 / denom) * p1 + ((double)k2 / denom) * p2;
            }

            bool coarseMesh = normMesh.VertexCount < 250;
            double areaThresh = coarseMesh ? 0.0025 : 0.015;

            foreach (int tid in normMesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                normMesh.GetTriVertices(tid, ref a, ref b, ref c);
                double area = normMesh.GetTriArea(tid);
                if (!(area > 0) || double.IsNaN(area))
                    continue;
                normAreaTotal += area;

                double maxEdgeLen = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
                int subdiv = 1;
                if (coarseMesh || area > areaThresh || maxEdgeLen > 0.25) {
                    subdiv = (int)Math.Ceiling(maxEdgeLen / 0.14);
                    if (subdiv < 2 && (coarseMesh || area > areaThresh)) subdiv = 2;
                    if (subdiv > 6) subdiv = 6;
                }

                if (subdiv <= 1) {
                    double share = area / 3.0;
                    addSite(a, share);
                    addSite(b, share);
                    addSite(c, share);
                } else {
                    var localSamples = new List<Vector3d>();
                    for (int iu = 0; iu <= subdiv; ++iu) {
                        for (int iv = 0; iv <= subdiv - iu; ++iv) {
                            int iw = subdiv - iu - iv;
                            Vector3d pt;
                            if (iu == subdiv) pt = a;
                            else if (iv == subdiv) pt = b;
                            else if (iw == subdiv) pt = c;
                            else if (iw == 0) pt = CanonicalEdgeLerp(a, iu, b, iv, subdiv);
                            else if (iv == 0) pt = CanonicalEdgeLerp(a, iu, c, iw, subdiv);
                            else if (iu == 0) pt = CanonicalEdgeLerp(b, iv, c, iw, subdiv);
                            else {
                                double u = (double)iu / subdiv;
                                double v = (double)iv / subdiv;
                                double w = (double)iw / subdiv;
                                pt = u * a + v * b + w * c;
                            }
                            localSamples.Add(pt);
                        }
                    }
                    double share = area / localSamples.Count;
                    for (int k = 0; k < localSamples.Count; ++k)
                        addSite(localSamples[k], share);
                }
            }

            res.SampleSites = sitePositions.Count;
            res.TotalSurfaceArea = Math.ScaleB(normAreaTotal, 2 * exp);
            if (sitePositions.Count < 4)
                return res;

            AxisAlignedBox3d normBounds = normMesh.CachedBounds;
            var siteItems = new List<(ulong Morton, Vector3d Pos, int OrigIdx)>(sitePositions.Count);
            AxisAlignedBox3d encBox = new AxisAlignedBox3d(
                normBounds.Min - new Vector3d(1.0, 1.0, 1.0),
                normBounds.Max + new Vector3d(1.0, 1.0, 1.0));
            for (int i = 0; i < sitePositions.Count; ++i) {
                ulong mCode = Mutant == MutantMode.DisableCanonicalSort
                    ? (ulong)i
                    : ComputeMorton(sitePositions[i], encBox);
                siteItems.Add((mCode, sitePositions[i], i));
            }
            if (Mutant != MutantMode.DisableCanonicalSort) {
                siteItems.Sort((p, q) => {
                    int cmp = p.Morton.CompareTo(q.Morton);
                    if (cmp != 0) return cmp;
                    return CompareVecLex(p.Pos, q.Pos);
                });
            }

            var sortedPos = new Vector3d[siteItems.Count];
            var sortedArea = new double[siteItems.Count];
            for (int i = 0; i < siteItems.Count; ++i) {
                sortedPos[i] = siteItems[i].Pos;
                sortedArea[i] = siteAreas[siteItems[i].OrigIdx];
            }
            res.SamplePositionsNorm = sortedPos;
            res.SampleAreasNorm = sortedArea;

            AxisAlignedBox3d dtBox = new AxisAlignedBox3d(
                normBounds.Min - new Vector3d(3.0, 3.0, 3.0),
                normBounds.Max + new Vector3d(3.0, 3.0, 3.0));
            var dt = new Delaunay3(dtBox);
            var dtVertexToSite = new List<int>(sortedPos.Length + 8);
            for (int i = 0; i < 8; ++i) dtVertexToSite.Add(-1);

            for (int i = 0; i < sortedPos.Length; ++i) {
                if ((i & 63) == 0 && sw.Elapsed.TotalSeconds > TimeoutSeconds) {
                    res.TimedOut = true;
                    res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                    return res;
                }
                if (dt.Insert(sortedPos[i], -1, 1e-8, out int v) == Delaunay3.InsertResult.Inserted) {
                    while (dtVertexToSite.Count <= v) dtVertexToSite.Add(-1);
                    dtVertexToSite[v] = i;
                }
            }
            res.DelaunayCells = dt.CellCount;

            static bool IsPointInside(DMeshAABBTree3 aabb, Vector3d pt)
            {
                return Math.Abs(aabb.WindingNumber(pt)) > 0.99;
            }

            AxisAlignedBox3d looseNorm = new AxisAlignedBox3d(
                normBounds.Min - new Vector3d(1e-4, 1e-4, 1e-4),
                normBounds.Max + new Vector3d(1e-4, 1e-4, 1e-4));

            int maxCell = dt.MaxCellID;
            var isInterior = new bool[maxCell];
            var cellRecords = new List<(int CellId, MedialNode Node, Vector3d Bary, Index4i DtVerts, Vector3d[] Pts)>();

            int cellVisitCount = 0;
            foreach (int c in dt.CellIndices()) {
                if ((++cellVisitCount & 127) == 0 && sw.Elapsed.TotalSeconds > TimeoutSeconds) {
                    res.TimedOut = true;
                    res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                    return res;
                }
                Index4i cv = dt.GetCell(c);
                if (cv.a < 8 || cv.b < 8 || cv.c < 8 || cv.d < 8)
                    continue;

                Vector3d p0 = dt.GetVertex(cv.a);
                Vector3d p1 = dt.GetVertex(cv.b);
                Vector3d p2 = dt.GetVertex(cv.c);
                Vector3d p3 = dt.GetVertex(cv.d);

                Vector3d bary = 0.25 * (p0 + p1 + p2 + p3);
                if (!IsPointInside(tree, bary) ||
                    !IsPointInside(tree, 0.5 * (p0 + bary)) ||
                    !IsPointInside(tree, 0.5 * (p1 + bary)) ||
                    !IsPointInside(tree, 0.5 * (p2 + bary)) ||
                    !IsPointInside(tree, 0.5 * (p3 + bary)))
                    continue;

                double tetVol = Math.Abs(Vector3d.Dot(p1 - p0, (p2 - p0).Cross(p3 - p0))) / 6.0;
                Vector3d cc = dt.Circumcenter(c);
                double ccRad = IsFinite(cc) ? cc.Distance(p0) : 0.0;
                bool hasInteriorCC = IsFinite(cc) && ccRad > 0 && !double.IsInfinity(ccRad) && looseNorm.Contains(cc) && IsPointInside(tree, cc);

                Vector3d nodeCtr;
                double nodeRad;
                double sepAng;
                if (hasInteriorCC) {
                    nodeCtr = cc;
                    nodeRad = ccRad;
                    sepAng = MaxSeparationAngleDeg(cc, p0, p1, p2, p3);
                } else {
                    double a0 = 0.5 * (p2 - p1).Cross(p3 - p1).Length;
                    double a1 = 0.5 * (p2 - p0).Cross(p3 - p0).Length;
                    double a2 = 0.5 * (p1 - p0).Cross(p3 - p0).Length;
                    double a3 = 0.5 * (p1 - p0).Cross(p2 - p0).Length;
                    double aSum = a0 + a1 + a2 + a3;
                    if (aSum > 0) {
                        nodeCtr = (a0 * p0 + a1 * p1 + a2 * p2 + a3 * p3) / aSum;
                        nodeRad = Math.Max(0.0, 3.0 * tetVol / aSum);
                    } else {
                        nodeCtr = bary;
                        nodeRad = 0.0;
                    }
                    sepAng = 0.0;
                }

                if (!IsFinite(nodeCtr) || nodeRad < 0 || double.IsNaN(nodeRad) || double.IsInfinity(nodeRad))
                    continue;

                double circumF = MinEnclosingSphereRadius4(p0, p1, p2, p3);
                int[] sites = { dtVertexToSite[cv.a], dtVertexToSite[cv.b], dtVertexToSite[cv.c], dtVertexToSite[cv.d] };
                Array.Sort(sites);

                isInterior[c] = true;
                var nd = new MedialNode {
                    Center = nodeCtr,
                    Radius = nodeRad,
                    TetVolume = tetVol,
                    FootprintArea = 0.0,
                    CircumradiusF = circumF,
                    SeparationAngle = sepAng,
                    HasInteriorCircumcenter = hasInteriorCC,
                    ContactSites = sites
                };
                cellRecords.Add((c, nd, bary, cv, new[] { p0, p1, p2, p3 }));
            }

            res.RawInteriorTets = cellRecords.Count;
            if (cellRecords.Count == 0) {
                res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                return res;
            }

            if (Mutant != MutantMode.DisableCanonicalSort) {
                cellRecords.Sort((x, y) => {
                    int cmp = CompareVecLex(x.Node.Center, y.Node.Center);
                    if (cmp != 0) return cmp;
                    cmp = CompareVecLex(x.Bary, y.Bary);
                    if (cmp != 0) return cmp;
                    return x.Node.TetVolume.CompareTo(y.Node.TetVolume);
                });
            }

            int nNodes = cellRecords.Count;
            var cellToNode = new int[maxCell];
            Array.Fill(cellToNode, -1);
            var nodesList = new List<MedialNode>(nNodes);
            for (int nid = 0; nid < nNodes; ++nid) {
                cellRecords[nid].Node.Id = nid;
                cellToNode[cellRecords[nid].CellId] = nid;
                nodesList.Add(cellRecords[nid].Node);
            }

            // Exact solid-angle vertex footprint area partition across interior tetrahedra (van Oosterom & Strackee).
            var siteSolidAngleSum = new double[sortedPos.Length];
            var tetSolidAngles = new double[nNodes][];
            var tetRawSites = new int[nNodes][];

            for (int nid = 0; nid < nNodes; ++nid) {
                Index4i cv = cellRecords[nid].DtVerts;
                Vector3d[] pts = cellRecords[nid].Pts;
                int[] sIds = { dtVertexToSite[cv.a], dtVertexToSite[cv.b], dtVertexToSite[cv.c], dtVertexToSite[cv.d] };
                double[] omegas = new double[4];
                for (int k = 0; k < 4; ++k) {
                    int sIdx = sIds[k];
                    if (sIdx < 0) continue;
                    Vector3d pk = pts[k];
                    Vector3d u1 = (pts[(k + 1) & 3] - pk).Normalized;
                    Vector3d u2 = (pts[(k + 2) & 3] - pk).Normalized;
                    Vector3d u3 = (pts[(k + 3) & 3] - pk).Normalized;
                    double num = Math.Abs(u1.Dot(u2.Cross(u3)));
                    double den = 1.0 + u1.Dot(u2) + u2.Dot(u3) + u3.Dot(u1);
                    double omega = (num > 0 && den > -1.0) ? Math.Max(0.0, 2.0 * Math.Atan2(num, den)) : 0.0;
                    omegas[k] = omega;
                    siteSolidAngleSum[sIdx] += omega;
                }
                tetSolidAngles[nid] = omegas;
                tetRawSites[nid] = sIds;
            }

            double partitionedNormArea = 0.0;
            for (int nid = 0; nid < nNodes; ++nid) {
                double fArea = 0.0;
                for (int k = 0; k < 4; ++k) {
                    int sIdx = tetRawSites[nid][k];
                    double omega = tetSolidAngles[nid][k];
                    if (sIdx >= 0 && omega > 0 && siteSolidAngleSum[sIdx] > 0)
                        fArea += sortedArea[sIdx] * (omega / siteSolidAngleSum[sIdx]);
                }
                nodesList[nid].FootprintArea = fArea;
                partitionedNormArea += fArea;
            }
            res.PartitionedFootprintArea = Math.ScaleB(partitionedNormArea, 2 * exp);

            // Build combinatorial dual 1-cells (Edges) between interior face-adjacent tetrahedra.
            var rawEdgeMap = new Dictionary<(int A, int B), (int va, int vb, int vc)>();
            for (int nid = 0; nid < nNodes; ++nid) {
                int c = cellRecords[nid].CellId;
                Index4i cv = cellRecords[nid].DtVerts;
                for (int f = 0; f < 4; ++f) {
                    int nb = dt.Neighbour(c, f);
                    if (nb < 0 || nb >= maxCell || !isInterior[nb])
                        continue;
                    int nbNid = cellToNode[nb];
                    if (nbNid <= nid)
                        continue;

                    Index4i nbv = dt.GetCell(nb);
                    int s0 = -1, s1 = -1, s2 = -1;
                    int hit = 0;
                    for (int ia = 0; ia < 4; ++ia) {
                        int va = cv[ia];
                        if (va == nbv.a || va == nbv.b || va == nbv.c || va == nbv.d) {
                            if (hit == 0) s0 = va;
                            else if (hit == 1) s1 = va;
                            else if (hit == 2) s2 = va;
                            hit++;
                        }
                    }
                    if (hit != 3)
                        continue;
                    if (s0 > s1) (s0, s1) = (s1, s0);
                    if (s1 > s2) (s1, s2) = (s2, s1);
                    if (s0 > s1) (s0, s1) = (s1, s0);
                    rawEdgeMap[(nid, nbNid)] = (s0, s1, s2);
                }
            }

            var edgeKeys = rawEdgeMap.Keys.ToList();
            edgeKeys.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));

            var edgesList = new List<MedialEdge>(edgeKeys.Count);
            var dtEdgeToDualEdges = new Dictionary<(int, int), List<int>>();
            for (int eid = 0; eid < edgeKeys.Count; ++eid) {
                var (a, b) = edgeKeys[eid];
                double len = nodesList[a].Center.Distance(nodesList[b].Center);
                edgesList.Add(new MedialEdge { A = a, B = b, Length = len });

                var (va, vb, vc) = rawEdgeMap[(a, b)];
                void Reg((int P, int Q) gKey)
                {
                    if (!dtEdgeToDualEdges.TryGetValue(gKey, out var lst))
                        dtEdgeToDualEdges[gKey] = lst = new List<int>();
                    lst.Add(eid);
                }
                Reg((va, vb));
                Reg((vb, vc));
                Reg((va, vc));
            }

            // Build combinatorial dual 2-cells (Faces) dual to interior Delaunay edges (closed link cycle >= 3).
            var gKeys = dtEdgeToDualEdges.Keys.ToList();
            gKeys.Sort((x, y) => x.Item1 != y.Item1 ? x.Item1.CompareTo(y.Item1) : x.Item2.CompareTo(y.Item2));

            var facesList = new List<MedialFace>();
            var vertDeg = new Dictionary<int, List<(int Nb, int Eid)>>();

            foreach (var gKey in gKeys) {
                List<int> inc = dtEdgeToDualEdges[gKey];
                if (inc.Count < 3)
                    continue;

                vertDeg.Clear();
                foreach (int eid in inc) {
                    MedialEdge e = edgesList[eid];
                    if (!vertDeg.TryGetValue(e.A, out var la)) vertDeg[e.A] = la = new List<(int, int)>(2);
                    if (!vertDeg.TryGetValue(e.B, out var lb)) vertDeg[e.B] = lb = new List<(int, int)>(2);
                    la.Add((e.B, eid));
                    lb.Add((e.A, eid));
                }

                bool allDeg2 = true;
                foreach (var kv in vertDeg) {
                    if (kv.Value.Count != 2) {
                        allDeg2 = false;
                        break;
                    }
                }
                if (!allDeg2)
                    continue;

                int startV = int.MaxValue;
                foreach (int v in vertDeg.Keys)
                    if (v < startV) startV = v;

                var adjStart = vertDeg[startV];
                int nextV = adjStart[0].Nb < adjStart[1].Nb ? adjStart[0].Nb : adjStart[1].Nb;
                int nextE = adjStart[0].Nb < adjStart[1].Nb ? adjStart[0].Eid : adjStart[1].Eid;

                var cycleVerts = new List<int>(inc.Count);
                var cycleEdges = new List<int>(inc.Count);
                var seenVerts = new HashSet<int>();

                cycleVerts.Add(startV);
                seenVerts.Add(startV);
                cycleEdges.Add(nextE);
                int prevV = startV;
                int curV = nextV;
                bool validCycle = true;

                while (curV != startV) {
                    if (!seenVerts.Add(curV) || cycleVerts.Count >= inc.Count) {
                        validCycle = false;
                        break;
                    }
                    cycleVerts.Add(curV);
                    var nbs = vertDeg[curV];
                    var pick = nbs[0].Nb != prevV ? nbs[0] : nbs[1];
                    cycleEdges.Add(pick.Eid);
                    prevV = curV;
                    curV = pick.Nb;
                }

                if (validCycle && cycleEdges.Count == inc.Count && cycleVerts.Count == inc.Count) {
                    facesList.Add(new MedialFace {
                        Id = facesList.Count,
                        EdgeIds = cycleEdges.ToArray(),
                        VertexIds = cycleVerts.ToArray()
                    });
                }
            }

            if (Mutant != MutantMode.DisableCanonicalSort) {
                facesList.Sort((x, y) => {
                    int n = Math.Min(x.VertexIds.Length, y.VertexIds.Length);
                    for (int k = 0; k < n; ++k) {
                        int cmp = x.VertexIds[k].CompareTo(y.VertexIds[k]);
                        if (cmp != 0) return cmp;
                    }
                    return x.VertexIds.Length.CompareTo(y.VertexIds.Length);
                });
                for (int i = 0; i < facesList.Count; ++i)
                    facesList[i].Id = i;
            }

            res.Nodes = nodesList;
            res.Edges = edgesList;
            res.Faces = facesList;
            res.ExtractMs = sw.Elapsed.TotalMilliseconds;
            return res;
        }

        public PrunedGraphMetrics EvaluateRule(MedialExtractionResult ext, PruningMethod method, double delta)
        {
            var sw = Stopwatch.StartNew();
            var m = new PrunedGraphMetrics { Method = method };
            int nV = ext.Nodes.Count;
            int nE = ext.Edges.Count;
            int nF = ext.Faces.Count;
            if (nV == 0) {
                m.SurvivingNodes = new List<MedialNode>();
                m.SurvivingEdges = new List<MedialEdge>();
                m.SurvivingFaces = new List<MedialFace>();
                return m;
            }

            double deltaNorm = Math.ScaleB(delta, -ext.ScaleExp);
            bool[] vAlive = new bool[nV];
            bool[] eAlive = new bool[nE];
            bool[] fAlive = new bool[nF];
            Array.Fill(vAlive, true);
            Array.Fill(eAlive, true);
            Array.Fill(fAlive, true);

            bool needsAdjacency = method == PruningMethod.LengthPrune1x
                || method == PruningMethod.LengthPrune2x
                || method == PruningMethod.LengthPrune3x
                || method == PruningMethod.CarriedFlowTet
                || method == PruningMethod.CarriedFlowExcl;

            HashSet<int>[] vEdges = null, vFaces = null, eFaces = null;
            if (needsAdjacency) {
                vEdges = new HashSet<int>[nV];
                for (int i = 0; i < nV; ++i) vEdges[i] = new HashSet<int>();
                for (int eid = 0; eid < nE; ++eid) {
                    vEdges[ext.Edges[eid].A].Add(eid);
                    vEdges[ext.Edges[eid].B].Add(eid);
                }

                vFaces = new HashSet<int>[nV];
                for (int i = 0; i < nV; ++i) vFaces[i] = new HashSet<int>();
                eFaces = new HashSet<int>[nE];
                for (int eid = 0; eid < nE; ++eid) eFaces[eid] = new HashSet<int>();
                for (int fid = 0; fid < nF; ++fid) {
                    MedialFace f = ext.Faces[fid];
                    foreach (int vid in f.VertexIds) vFaces[vid].Add(fid);
                    foreach (int eid in f.EdgeIds) eFaces[eid].Add(fid);
                }
            }

            void DeactivateDeadFromVertices()
            {
                for (int eid = 0; eid < nE; ++eid) {
                    MedialEdge e = ext.Edges[eid];
                    if (!vAlive[e.A] || !vAlive[e.B])
                        eAlive[eid] = false;
                }
                for (int fid = 0; fid < nF; ++fid) {
                    MedialFace f = ext.Faces[fid];
                    bool ok = true;
                    foreach (int vid in f.VertexIds) {
                        if (!vAlive[vid]) { ok = false; break; }
                    }
                    if (ok) {
                        foreach (int eid in f.EdgeIds) {
                            if (!eAlive[eid]) { ok = false; break; }
                        }
                    }
                    if (!ok)
                        fAlive[fid] = false;
                }
            }

            switch (method) {
                case PruningMethod.RawVoronoi:
                    break;

                case PruningMethod.LengthPrune1x:
                case PruningMethod.LengthPrune2x:
                case PruningMethod.LengthPrune3x: {
                    double mult = method == PruningMethod.LengthPrune1x ? 1.0
                        : method == PruningMethod.LengthPrune2x ? 2.0 : 3.0;
                    Prune2ComplexByLength(ext.Nodes, ext.Edges, ext.Faces, vAlive, eAlive, fAlive, vEdges, vFaces, eFaces, mult * deltaNorm);
                    break;
                }

                case PruningMethod.LambdaMA1x:
                case PruningMethod.LambdaMA2x: {
                    double lam = (method == PruningMethod.LambdaMA1x ? 1.0 : 2.0) * deltaNorm;
                    for (int i = 0; i < nV; ++i)
                        if (ext.Nodes[i].CircumradiusF < lam) vAlive[i] = false;
                    DeactivateDeadFromVertices();
                    break;
                }

                case PruningMethod.ThetaSMA30:
                case PruningMethod.ThetaSMA60: {
                    double theta = method == PruningMethod.ThetaSMA30 ? 30.0 : 60.0;
                    for (int i = 0; i < nV; ++i)
                        if (ext.Nodes[i].SeparationAngle < theta) vAlive[i] = false;
                    DeactivateDeadFromVertices();
                    break;
                }

                case PruningMethod.CarriedFlowTet:
                case PruningMethod.CarriedFlowExcl: {
                    bool useBallClip = (method == PruningMethod.CarriedFlowExcl) && (Mutant != MutantMode.DisableBallClip);
                    double tauDepth = (Mutant == MutantMode.DeskNoteThresholdDelta) ? deltaNorm : 0.5 * deltaNorm;
                    Prune2ComplexByCarriedFlow(ext.Nodes, ext.Edges, ext.Faces, vAlive, eAlive, fAlive, vEdges, vFaces, eFaces,
                        tauDepth, useBallClip, accumulate: Mutant != MutantMode.DisableKirchhoffAccumulation,
                        disableCycleGuard: Mutant == MutantMode.DisableCycleGuard);
                    break;
                }
            }

            // Build normalized surviving complex (exact checksum invariance under 2^k) and physical output complex.
            var survNormNodes = new List<MedialNode>();
            var survNodes = new List<MedialNode>();
            int[] oldToNewV = new int[nV];
            Array.Fill(oldToNewV, -1);

            for (int i = 0; i < nV; ++i) {
                if (!vAlive[i]) continue;
                int newV = survNodes.Count;
                oldToNewV[i] = newV;
                MedialNode src = ext.Nodes[i];
                survNormNodes.Add(src);
                survNodes.Add(new MedialNode {
                    Id = newV,
                    Center = ScaleVec(src.Center + ext.NormShift, ext.ScaleExp),
                    Radius = Math.ScaleB(src.Radius, ext.ScaleExp),
                    TetVolume = Math.ScaleB(src.TetVolume, 3 * ext.ScaleExp),
                    FootprintArea = Math.ScaleB(src.FootprintArea, 2 * ext.ScaleExp),
                    CircumradiusF = Math.ScaleB(src.CircumradiusF, ext.ScaleExp),
                    SeparationAngle = src.SeparationAngle,
                    HasInteriorCircumcenter = src.HasInteriorCircumcenter,
                    ContactSites = src.ContactSites
                });
            }

            var survNormEdges = new List<MedialEdge>();
            var survEdges = new List<MedialEdge>();
            int[] oldToNewE = new int[nE];
            Array.Fill(oldToNewE, -1);

            for (int eid = 0; eid < nE; ++eid) {
                if (!eAlive[eid]) continue;
                MedialEdge src = ext.Edges[eid];
                int na = oldToNewV[src.A], nb = oldToNewV[src.B];
                if (na < 0 || nb < 0) continue;
                oldToNewE[eid] = survEdges.Count;
                survNormEdges.Add(new MedialEdge { A = na, B = nb, Length = src.Length });
                survEdges.Add(new MedialEdge { A = na, B = nb, Length = Math.ScaleB(src.Length, ext.ScaleExp) });
            }

            var survFaces = new List<MedialFace>();
            for (int fid = 0; fid < nF; ++fid) {
                if (!fAlive[fid]) continue;
                MedialFace src = ext.Faces[fid];
                int[] nEdges = new int[src.EdgeIds.Length];
                int[] nVerts = new int[src.VertexIds.Length];
                bool ok = true;
                for (int k = 0; k < src.EdgeIds.Length; ++k) {
                    int ne = oldToNewE[src.EdgeIds[k]];
                    if (ne < 0) { ok = false; break; }
                    nEdges[k] = ne;
                }
                if (!ok) continue;
                for (int k = 0; k < src.VertexIds.Length; ++k) {
                    int nv = oldToNewV[src.VertexIds[k]];
                    if (nv < 0) { ok = false; break; }
                    nVerts[k] = nv;
                }
                if (!ok) continue;
                survFaces.Add(new MedialFace { Id = survFaces.Count, EdgeIds = nEdges, VertexIds = nVerts });
            }

            var topo = Compute2ComplexTopology(survNormNodes, survNormEdges, survFaces);
            var (coveredFrac, maxGapNorm) = EvaluateSurfaceCoverage(ext.SamplePositionsNorm, ext.SampleAreasNorm, survNormNodes, deltaNorm);

            m.SurvivingNodes = survNodes;
            m.SurvivingEdges = survEdges;
            m.SurvivingFaces = survFaces;
            m.Nodes = survNodes.Count;
            m.Edges = survEdges.Count;
            m.Faces = survFaces.Count;
            m.Leaves = topo.Leaves;
            m.Junctions = topo.Junctions;
            m.SheetCount = topo.SheetCount;
            m.CurveBranches = topo.CurveBranches;
            m.Branches = topo.SheetCount + topo.CurveBranches;
            m.Betti0 = topo.Betti0;
            m.Betti1 = topo.Betti1;
            m.Betti2 = topo.Betti2;
            m.CoveredSurfaceFraction = coveredFrac;
            m.MaxSurfaceGapOverDiag = survNodes.Count == 0 ? 1.0 : (ext.Diag > 0 ? Math.ScaleB(maxGapNorm, ext.ScaleExp) / ext.Diag : 0.0);
            m.NormalizedChecksum = ComputeNormalizedChecksum(survNormNodes, survNormEdges, survFaces);
            m.ElapsedMs = sw.Elapsed.TotalMilliseconds;
            return m;
        }

        static void Prune2ComplexByLength(
            List<MedialNode> nodes, List<MedialEdge> edges, List<MedialFace> faces,
            bool[] vAlive, bool[] eAlive, bool[] fAlive,
            HashSet<int>[] vEdges, HashSet<int>[] vFaces, HashSet<int>[] eFaces,
            double tauL)
        {
            int nV = nodes.Count;
            int nE = edges.Count;
            double[] burnDist = new double[nV];
            int[] vStamp = new int[nV];
            int[] eStamp = new int[nE];
            // Kind 0 = Type 2 (vertex-edge leaf), Kind 1 = Type 1 (edge-face rim).
            var pq = new PriorityQueue<(int Kind, int Id, int Stamp), (double Score, int Kind, int Id)>();

            double FreeVertexScore(int v)
            {
                int eid = FirstElement(vEdges[v]);
                return burnDist[v] + edges[eid].Length;
            }
            double FreeEdgeScore(int eid)
            {
                int fid = FirstElement(eFaces[eid]);
                MedialFace f = faces[fid];
                double exposedMax = 0.0;
                bool anyExposed = false;
                foreach (int x in f.VertexIds) {
                    if (vFaces[x].Count != 1)
                        continue;
                    anyExposed = true;
                    double maxD = 0.0;
                    bool foundOnFace = false;
                    foreach (int eOther in f.EdgeIds) {
                        if (eOther == eid || !eAlive[eOther]) continue;
                        MedialEdge eo = edges[eOther];
                        if (eo.A == x || eo.B == x) {
                            foundOnFace = true;
                            double cand = burnDist[x] + eo.Length;
                            if (cand > maxD) maxD = cand;
                        }
                    }
                    if (!foundOnFace) {
                        foreach (int eOther in vEdges[x]) {
                            if (eOther == eid || !eAlive[eOther]) continue;
                            double cand = burnDist[x] + edges[eOther].Length;
                            if (cand > maxD) maxD = cand;
                        }
                    }
                    if (maxD > exposedMax) exposedMax = maxD;
                }
                if (anyExposed)
                    return exposedMax;
                MedialEdge e = edges[eid];
                return Math.Max(burnDist[e.A], burnDist[e.B]) + e.Length;
            }
            void TryEnqueueVertex(int v)
            {
                if (vAlive[v] && vFaces[v].Count == 0 && vEdges[v].Count == 1)
                    pq.Enqueue((0, v, ++vStamp[v]), (FreeVertexScore(v), 0, v));
            }
            void TryEnqueueEdge(int eid)
            {
                if (eAlive[eid] && eFaces[eid].Count == 1)
                    pq.Enqueue((1, eid, ++eStamp[eid]), (FreeEdgeScore(eid), 1, eid));
            }

            for (int v = 0; v < nV; ++v) TryEnqueueVertex(v);
            for (int eid = 0; eid < nE; ++eid) TryEnqueueEdge(eid);

            while (pq.TryDequeue(out var entry, out var pri)) {
                if (pri.Score > tauL)
                    break;

                if (entry.Kind == 0) {
                    int u = entry.Id;
                    if (!vAlive[u] || entry.Stamp != vStamp[u] || vFaces[u].Count != 0 || vEdges[u].Count != 1)
                        continue;
                    int eid = FirstElement(vEdges[u]);
                    MedialEdge e = edges[eid];
                    int p = e.A == u ? e.B : e.A;
                    if (!vAlive[p])
                        continue;

                    double curScore = FreeVertexScore(u);
                    if (curScore > tauL) continue;

                    vAlive[u] = false;
                    eAlive[eid] = false;
                    vEdges[u].Remove(eid);
                    vEdges[p].Remove(eid);
                    if (curScore > burnDist[p])
                        burnDist[p] = curScore;

                    TryEnqueueVertex(p);
                    foreach (int e2 in vEdges[p])
                        TryEnqueueEdge(e2);
                    foreach (int f2 in vFaces[p])
                        foreach (int e2 in faces[f2].EdgeIds)
                            TryEnqueueEdge(e2);
                } else {
                    int eid = entry.Id;
                    if (!eAlive[eid] || entry.Stamp != eStamp[eid] || eFaces[eid].Count != 1)
                        continue;
                    int fid = FirstElement(eFaces[eid]);
                    if (!fAlive[fid])
                        continue;

                    double curScore = FreeEdgeScore(eid);
                    if (curScore > tauL) continue;

                    MedialEdge e = edges[eid];
                    int u = e.A, w = e.B;
                    MedialFace f = faces[fid];

                    fAlive[fid] = false;
                    eAlive[eid] = false;
                    vEdges[u].Remove(eid);
                    vEdges[w].Remove(eid);
                    foreach (int e2 in f.EdgeIds) eFaces[e2].Remove(fid);
                    foreach (int x in f.VertexIds) {
                        vFaces[x].Remove(fid);
                        if (x != u && x != w) {
                            double dUx = burnDist[u] + nodes[u].Center.Distance(nodes[x].Center);
                            double dWx = burnDist[w] + nodes[w].Center.Distance(nodes[x].Center);
                            double cand = Math.Min(dUx, dWx);
                            if (cand > burnDist[x]) {
                                burnDist[x] = cand;
                                foreach (int e2 in vEdges[x])
                                    TryEnqueueEdge(e2);
                                foreach (int f2 in vFaces[x])
                                    foreach (int e2 in faces[f2].EdgeIds)
                                        TryEnqueueEdge(e2);
                            }
                        }
                    }
                    foreach (int e2 in f.EdgeIds)
                        if (e2 != eid) TryEnqueueEdge(e2);
                    foreach (int x in f.VertexIds) {
                        TryEnqueueVertex(x);
                        if (vFaces[x].Count == 1) {
                            int remF = FirstElement(vFaces[x]);
                            foreach (int e2 in faces[remF].EdgeIds)
                                TryEnqueueEdge(e2);
                        }
                    }
                }
            }
        }

        static void Prune2ComplexByCarriedFlow(
            List<MedialNode> nodes, List<MedialEdge> edges, List<MedialFace> faces,
            bool[] vAlive, bool[] eAlive, bool[] fAlive,
            HashSet<int>[] vEdges, HashSet<int>[] vFaces, HashSet<int>[] eFaces,
            double tauDepth, bool useBallClip, bool accumulate, bool disableCycleGuard = false)
        {
            int nV = nodes.Count;
            int nE = edges.Count;
            double[] qTet = new double[nV];
            double[] qBall = new double[nV];
            double[] aAcc = new double[nV];
            for (int i = 0; i < nV; ++i) {
                qTet[i] = nodes[i].TetVolume;
                aAcc[i] = nodes[i].FootprintArea;
            }

            double VertexDepthAgainst(int u, int p, bool allowBallClip, bool blockCosphericalTwin, bool allowZeroAreaLeaf, out double qEffOut)
            {
                double qEff = qTet[u];
                if (allowBallClip && useBallClip) {
                    double rU = nodes[u].Radius, rP = nodes[p].Radius;
                    double maxR = Math.Max(rU, rP);
                    double dist = nodes[u].Center.Distance(nodes[p].Center);
                    bool equalCospherical = blockCosphericalTwin
                        && nodes[u].HasInteriorCircumcenter && nodes[p].HasInteriorCircumcenter
                        && dist <= 1e-3 * maxR && Math.Abs(rU - rP) <= 1e-3 * maxR;
                    if (!equalCospherical) {
                        double lune = SphereLuneVolume(nodes[u].Center, rU, nodes[p].Center, rP);
                        double qB = qBall[u] + lune;
                        if (qB < qEff) qEff = qB;
                    }
                }
                qEffOut = qEff;
                double a = aAcc[u];
                if (!(a > 0))
                    return (allowZeroAreaLeaf && !(qEff > 0)) ? 0.0 : double.PositiveInfinity;
                return qEff / a;
            }

            double FreeVertexScore(int u, out int parentOut, out double qEffOut)
            {
                int eid = FirstElement(vEdges[u]);
                MedialEdge e = edges[eid];
                int p = e.A == u ? e.B : e.A;
                parentOut = p;
                return VertexDepthAgainst(u, p, allowBallClip: true, blockCosphericalTwin: false, allowZeroAreaLeaf: true, out qEffOut);
            }

            double FreeEdgeScore(int eid)
            {
                int fid = FirstElement(eFaces[eid]);
                MedialFace f = faces[fid];
                double exposedMax = 0.0;
                bool anyExposed = false;
                foreach (int x in f.VertexIds) {
                    if (vFaces[x].Count != 1)
                        continue;
                    anyExposed = true;
                    double maxD = 0.0;
                    bool foundOnFace = false;
                    foreach (int eOther in f.EdgeIds) {
                        if (eOther == eid || !eAlive[eOther]) continue;
                        MedialEdge eo = edges[eOther];
                        if (eo.A == x || eo.B == x) {
                            foundOnFace = true;
                            int nb = eo.A == x ? eo.B : eo.A;
                            double d = VertexDepthAgainst(x, nb, allowBallClip: true, blockCosphericalTwin: true, allowZeroAreaLeaf: false, out _);
                            if (d > maxD) maxD = d;
                        }
                    }
                    if (!foundOnFace) {
                        foreach (int eOther in vEdges[x]) {
                            if (eOther == eid || !eAlive[eOther]) continue;
                            MedialEdge eo = edges[eOther];
                            int nb = eo.A == x ? eo.B : eo.A;
                            double d = VertexDepthAgainst(x, nb, allowBallClip: true, blockCosphericalTwin: true, allowZeroAreaLeaf: false, out _);
                            if (d > maxD) maxD = d;
                        }
                    }
                    if (maxD > exposedMax) exposedMax = maxD;
                }
                if (anyExposed)
                    return exposedMax;
                MedialEdge e = edges[eid];
                return Math.Max(
                    VertexDepthAgainst(e.A, e.B, allowBallClip: false, blockCosphericalTwin: false, allowZeroAreaLeaf: false, out _),
                    VertexDepthAgainst(e.B, e.A, allowBallClip: false, blockCosphericalTwin: false, allowZeroAreaLeaf: false, out _));
            }

            int[] vStamp = new int[nV];
            int[] eStamp = new int[nE];
            var pq = new PriorityQueue<(int Kind, int Id, int Stamp), (double Score, int Kind, int Id)>();

            void TryEnqueueVertex(int u)
            {
                if (vAlive[u] && vFaces[u].Count == 0 && vEdges[u].Count == 1)
                    pq.Enqueue((0, u, ++vStamp[u]), (FreeVertexScore(u, out _, out _), 0, u));
            }
            void TryEnqueueEdge(int eid)
            {
                if (eAlive[eid] && eFaces[eid].Count == 1)
                    pq.Enqueue((1, eid, ++eStamp[eid]), (FreeEdgeScore(eid), 1, eid));
            }

            for (int v = 0; v < nV; ++v) TryEnqueueVertex(v);
            for (int eid = 0; eid < nE; ++eid) TryEnqueueEdge(eid);

            while (pq.TryDequeue(out var entry, out var pri)) {
                if (pri.Score > tauDepth)
                    break;

                if (entry.Kind == 0) {
                    int u = entry.Id;
                    if (!vAlive[u] || entry.Stamp != vStamp[u] || vFaces[u].Count != 0 || vEdges[u].Count != 1)
                        continue;
                    int eid = FirstElement(vEdges[u]);
                    double curScore = FreeVertexScore(u, out int p, out double qEff);
                    if (!vAlive[p] || curScore > tauDepth)
                        continue;

                    vAlive[u] = false;
                    eAlive[eid] = false;
                    vEdges[u].Remove(eid);
                    vEdges[p].Remove(eid);

                    if (accumulate) {
                        qTet[p] += qTet[u];
                        qBall[p] += qEff;
                        aAcc[p] += aAcc[u];
                    }

                    TryEnqueueVertex(p);
                    foreach (int e2 in vEdges[p])
                        TryEnqueueEdge(e2);
                    foreach (int f2 in vFaces[p])
                        foreach (int e2 in faces[f2].EdgeIds)
                            TryEnqueueEdge(e2);
                } else {
                    int eid = entry.Id;
                    if (!eAlive[eid] || entry.Stamp != eStamp[eid] || eFaces[eid].Count != 1)
                        continue;
                    int fid = FirstElement(eFaces[eid]);
                    if (!fAlive[fid])
                        continue;

                    double curScore = FreeEdgeScore(eid);
                    if (curScore > tauDepth)
                        continue;

                    MedialEdge e = edges[eid];
                    MedialFace f = faces[fid];

                    fAlive[fid] = false;
                    eAlive[eid] = false;
                    vEdges[e.A].Remove(eid);
                    vEdges[e.B].Remove(eid);

                    foreach (int e2 in f.EdgeIds) eFaces[e2].Remove(fid);
                    foreach (int x in f.VertexIds) vFaces[x].Remove(fid);

                    foreach (int e2 in f.EdgeIds)
                        if (e2 != eid) TryEnqueueEdge(e2);
                    foreach (int x in f.VertexIds) {
                        TryEnqueueVertex(x);
                        if (vFaces[x].Count == 1) {
                            int remF = FirstElement(vFaces[x]);
                            foreach (int e2 in faces[remF].EdgeIds)
                                TryEnqueueEdge(e2);
                        }
                    }
                }
            }

            if (disableCycleGuard) {
                bool changed = true;
                while (changed) {
                    changed = false;
                    for (int u = 0; u < nV; ++u) {
                        if (!vAlive[u]) continue;
                        double minD = double.PositiveInfinity;
                        if (vEdges[u].Count == 0) {
                            if (aAcc[u] > 0)
                                minD = qTet[u] / aAcc[u];
                        } else {
                            foreach (int eid in vEdges[u]) {
                                if (!eAlive[eid]) continue;
                                MedialEdge e = edges[eid];
                                int nb = e.A == u ? e.B : e.A;
                                double d = VertexDepthAgainst(u, nb, allowBallClip: true, blockCosphericalTwin: false, allowZeroAreaLeaf: true, out _);
                                if (d < minD) minD = d;
                            }
                        }
                        if (minD <= tauDepth) {
                            vAlive[u] = false;
                            changed = true;
                            foreach (int eid in vEdges[u].ToArray()) {
                                if (!eAlive[eid]) continue;
                                eAlive[eid] = false;
                                MedialEdge e = edges[eid];
                                vEdges[e.A].Remove(eid);
                                vEdges[e.B].Remove(eid);
                            }
                            foreach (int fid in vFaces[u].ToArray()) {
                                if (!fAlive[fid]) continue;
                                fAlive[fid] = false;
                                MedialFace f = faces[fid];
                                foreach (int e2 in f.EdgeIds) eFaces[e2].Remove(fid);
                                foreach (int x in f.VertexIds) vFaces[x].Remove(fid);
                            }
                        }
                    }
                }
            }
        }

        readonly struct ComplexTopology
        {
            public readonly int Betti0;
            public readonly int Betti1;
            public readonly int Betti2;
            public readonly int Leaves;
            public readonly int Junctions;
            public readonly int SheetCount;
            public readonly int CurveBranches;

            public ComplexTopology(int b0, int b1, int b2, int leaves, int junctions, int sheetCount, int curveBranches)
            {
                Betti0 = b0;
                Betti1 = b1;
                Betti2 = b2;
                Leaves = leaves;
                Junctions = junctions;
                SheetCount = sheetCount;
                CurveBranches = curveBranches;
            }
        }

        static ComplexTopology Compute2ComplexTopology(List<MedialNode> normNodes, List<MedialEdge> edges, List<MedialFace> faces)
        {
            int nV = normNodes.Count;
            if (nV == 0)
                return new ComplexTopology(0, 0, 0, 0, 0, 0, 0);

            int nE = edges.Count;
            int nF = faces.Count;

            // 1. Contract cospherical/zero-radius medial-ball clusters and zero-radius degenerate edges via Union-Find
            // so Leaves, Junctions, SheetCount, and CurveBranches reflect distinct medial-ball geometry cleanly.
            int[] ufQ = new int[nV];
            for (int i = 0; i < nV; ++i) ufQ[i] = i;
            int FindQ(int x) { while (ufQ[x] != x) { ufQ[x] = ufQ[ufQ[x]]; x = ufQ[x]; } return x; }

            foreach (MedialEdge e in edges) {
                double rA = normNodes[e.A].Radius;
                double rB = normNodes[e.B].Radius;
                double maxR = Math.Max(rA, rB);
                bool contract = (rA == 0.0 || rB == 0.0)
                    || (maxR > 0 && e.Length <= 0.05 * maxR && Math.Abs(rA - rB) <= 0.05 * maxR);
                if (contract) {
                    int ra = FindQ(e.A), rb = FindQ(e.B);
                    if (ra != rb) ufQ[Math.Max(ra, rb)] = Math.Min(ra, rb);
                }
            }

            int[] repToQ = new int[nV];
            Array.Fill(repToQ, -1);
            int qVCount = 0;
            for (int v = 0; v < nV; ++v) {
                int r = FindQ(v);
                if (repToQ[r] < 0) repToQ[r] = qVCount++;
            }
            int[] vToQ = new int[nV];
            for (int v = 0; v < nV; ++v) vToQ[v] = repToQ[FindQ(v)];

            bool[] origVertHasFace = new bool[nV];
            bool[] origEdgeHasFace = new bool[nE];
            bool[] qVertHasFace = new bool[qVCount];
            int[] ufSheet = new int[qVCount];
            for (int i = 0; i < qVCount; ++i) ufSheet[i] = i;
            int FindSheet(int x) { while (ufSheet[x] != x) { ufSheet[x] = ufSheet[ufSheet[x]]; x = ufSheet[x]; } return x; }

            for (int fid = 0; fid < nF; ++fid) {
                MedialFace f = faces[fid];
                foreach (int eid in f.EdgeIds) origEdgeHasFace[eid] = true;
                int[] fVerts = f.VertexIds;
                if (fVerts.Length == 0) continue;
                int root = FindSheet(vToQ[fVerts[0]]);
                foreach (int vid in fVerts) {
                    origVertHasFace[vid] = true;
                    int r = FindSheet(vToQ[vid]);
                    if (r != root) {
                        int lo = Math.Min(root, r);
                        int hi = Math.Max(root, r);
                        ufSheet[hi] = lo;
                        root = lo;
                    }
                }
            }
            for (int v = 0; v < nV; ++v)
                if (origVertHasFace[v]) qVertHasFace[vToQ[v]] = true;

            int sheetCount = 0;
            for (int qv = 0; qv < qVCount; ++qv) {
                if (qVertHasFace[qv] && ufSheet[qv] == qv)
                    sheetCount++;
            }

            var qEdgeMap = new Dictionary<(int A, int B), int>(Math.Min(nE, 65536));
            var qEdges = new List<(int A, int B)>();
            var qEdgeHasFace = new List<bool>();
            for (int eid = 0; eid < nE; ++eid) {
                MedialEdge e = edges[eid];
                int qa = vToQ[e.A], qb = vToQ[e.B];
                if (qa == qb) continue;
                var key = (Math.Min(qa, qb), Math.Max(qa, qb));
                if (!qEdgeMap.TryGetValue(key, out int qEid)) {
                    qEid = qEdges.Count;
                    qEdgeMap[key] = qEid;
                    qEdges.Add(key);
                    qEdgeHasFace.Add(origEdgeHasFace[eid]);
                } else if (origEdgeHasFace[eid]) {
                    qEdgeHasFace[qEid] = true;
                }
            }

            var curveAdj = new List<int>[qVCount];
            var totalDeg = new int[qVCount];
            for (int eid = 0; eid < qEdges.Count; ++eid) {
                var (qa, qb) = qEdges[eid];
                totalDeg[qa]++;
                totalDeg[qb]++;
                if (!qEdgeHasFace[eid]) {
                    (curveAdj[qa] ??= new List<int>(2)).Add(qb);
                    (curveAdj[qb] ??= new List<int>(2)).Add(qa);
                }
            }

            int leaves = 0, junctions = 0;
            for (int v = 0; v < qVCount; ++v) {
                if (!qVertHasFace[v]) {
                    if (totalDeg[v] == 1) leaves++;
                    else if (totalDeg[v] >= 3) junctions++;
                }
            }

            int curveBranches = 0;
            var visitedCurveEdges = new HashSet<(int, int)>();
            for (int v = 0; v < qVCount; ++v) {
                var adjV = curveAdj[v];
                bool isTerminal = qVertHasFace[v] || adjV == null || adjV.Count != 2;
                if (!isTerminal || adjV == null || adjV.Count == 0)
                    continue;
                foreach (int nb in adjV) {
                    var key = (Math.Min(v, nb), Math.Max(v, nb));
                    if (!visitedCurveEdges.Add(key))
                        continue;
                    curveBranches++;
                    int prev = v, cur = nb;
                    while (!qVertHasFace[cur] && curveAdj[cur] != null && curveAdj[cur].Count == 2) {
                        var adjCur = curveAdj[cur];
                        int nxt = adjCur[0] == prev ? adjCur[1] : adjCur[0];
                        var k2 = (Math.Min(cur, nxt), Math.Max(cur, nxt));
                        if (!visitedCurveEdges.Add(k2))
                            break;
                        prev = cur;
                        cur = nxt;
                    }
                }
            }
            for (int eid = 0; eid < qEdges.Count; ++eid) {
                if (qEdgeHasFace[eid]) continue;
                var (qa, qb) = qEdges[eid];
                var key = (Math.Min(qa, qb), Math.Max(qa, qb));
                if (!visitedCurveEdges.Add(key))
                    continue;
                curveBranches++;
                int prev = qa, cur = qb;
                while (!qVertHasFace[cur] && curveAdj[cur] != null && curveAdj[cur].Count == 2) {
                    var adjCur = curveAdj[cur];
                    int nxt = adjCur[0] == prev ? adjCur[1] : adjCur[0];
                    var k2 = (Math.Min(cur, nxt), Math.Max(cur, nxt));
                    if (!visitedCurveEdges.Add(k2))
                        break;
                    prev = cur;
                    cur = nxt;
                }
            }

            // 2. Exact Z_2 Betti numbers (Betti0, Betti1, Betti2) via zero-HashSet XOR-sum Whitehead collapse + Z_2 Gaussian elimination on d_2.
            bool[] sV = new bool[nV];
            bool[] sE = new bool[nE];
            bool[] sF = new bool[nF];
            Array.Fill(sV, true);
            Array.Fill(sE, true);
            Array.Fill(sF, true);

            int[] svDeg = new int[nV];
            int[] svEdgeXor = new int[nV];
            for (int eid = 0; eid < nE; ++eid) {
                int a = edges[eid].A, b = edges[eid].B;
                svDeg[a]++;
                svEdgeXor[a] ^= eid;
                svDeg[b]++;
                svEdgeXor[b] ^= eid;
            }
            int[] svFaceCnt = new int[nV];
            int[] seFaceCnt = new int[nE];
            int[] seFaceXor = new int[nE];
            for (int fid = 0; fid < nF; ++fid) {
                MedialFace f = faces[fid];
                foreach (int vid in f.VertexIds) svFaceCnt[vid]++;
                foreach (int eid in f.EdgeIds) {
                    seFaceCnt[eid]++;
                    seFaceXor[eid] ^= fid;
                }
            }

            var qV = new Queue<int>();
            var qE = new Queue<int>();
            for (int i = 0; i < nV; ++i) if (svFaceCnt[i] == 0 && svDeg[i] == 1) qV.Enqueue(i);
            for (int i = 0; i < nE; ++i) if (seFaceCnt[i] == 1) qE.Enqueue(i);

            while (qV.Count > 0 || qE.Count > 0) {
                while (qV.Count > 0) {
                    int u = qV.Dequeue();
                    if (!sV[u] || svFaceCnt[u] != 0 || svDeg[u] != 1) continue;
                    int eid = svEdgeXor[u];
                    if (eid < 0 || eid >= nE || !sE[eid]) continue;
                    MedialEdge e = edges[eid];
                    int p = e.A == u ? e.B : e.A;
                    sV[u] = false;
                    sE[eid] = false;
                    svDeg[u]--;
                    svEdgeXor[u] ^= eid;
                    svDeg[p]--;
                    svEdgeXor[p] ^= eid;
                    if (sV[p] && svFaceCnt[p] == 0 && svDeg[p] == 1) qV.Enqueue(p);
                }
                while (qE.Count > 0) {
                    int eid = qE.Dequeue();
                    if (!sE[eid] || seFaceCnt[eid] != 1) continue;
                    int fid = seFaceXor[eid];
                    if (fid < 0 || fid >= nF || !sF[fid]) continue;
                    MedialEdge e = edges[eid];
                    MedialFace f = faces[fid];
                    sF[fid] = false;
                    sE[eid] = false;
                    svDeg[e.A]--;
                    svEdgeXor[e.A] ^= eid;
                    svDeg[e.B]--;
                    svEdgeXor[e.B] ^= eid;
                    foreach (int e2 in f.EdgeIds) {
                        seFaceCnt[e2]--;
                        seFaceXor[e2] ^= fid;
                    }
                    foreach (int v in f.VertexIds) svFaceCnt[v]--;
                    foreach (int e2 in f.EdgeIds) if (sE[e2] && seFaceCnt[e2] == 1) qE.Enqueue(e2);
                    foreach (int v in f.VertexIds) if (sV[v] && svFaceCnt[v] == 0 && svDeg[v] == 1) qV.Enqueue(v);
                }
            }

            int vcCount = 0, ecCount = 0, fcCount = 0;
            int[] uf = new int[nV];
            for (int v = 0; v < nV; ++v) {
                uf[v] = v;
                if (sV[v]) vcCount++;
            }
            int FindUf(int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; }
            for (int eid = 0; eid < nE; ++eid) {
                if (!sE[eid]) continue;
                ecCount++;
                int ra = FindUf(edges[eid].A), rb = FindUf(edges[eid].B);
                if (ra != rb) uf[Math.Max(ra, rb)] = Math.Min(ra, rb);
            }
            int b0 = 0;
            for (int v = 0; v < nV; ++v)
                if (sV[v] && uf[v] == v) b0++;

            int r2 = 0;
            var basis = new Dictionary<int, int[]>();
            for (int fid = 0; fid < nF; ++fid) {
                if (!sF[fid]) continue;
                fcCount++;
                int[] col = faces[fid].EdgeIds.Where(eid => sE[eid]).Distinct().OrderBy(eid => eid).ToArray();
                while (col.Length > 0) {
                    int piv = col[0];
                    if (!basis.TryGetValue(piv, out int[] pivCol)) {
                        basis[piv] = col;
                        r2++;
                        break;
                    }
                    col = XorSortedArrays(col, pivCol);
                }
            }

            int b2 = fcCount - r2;
            int b1 = (ecCount - vcCount + b0) - r2;
            return new ComplexTopology(b0, Math.Max(0, b1), Math.Max(0, b2), leaves, junctions, sheetCount, curveBranches);
        }

        static int[] XorSortedArrays(int[] a, int[] b)
        {
            var res = new List<int>(a.Length + b.Length);
            int i = 0, j = 0;
            while (i < a.Length && j < b.Length) {
                if (a[i] < b[j]) res.Add(a[i++]);
                else if (b[j] < a[i]) res.Add(b[j++]);
                else { i++; j++; }
            }
            while (i < a.Length) res.Add(a[i++]);
            while (j < b.Length) res.Add(b[j++]);
            return res.ToArray();
        }

        static (double CoveredFrac, double MaxGapNorm) EvaluateSurfaceCoverage(
            Vector3d[] samplePosNorm, double[] sampleAreasNorm, List<MedialNode> survNormNodes, double deltaNorm)
        {
            if (samplePosNorm == null || samplePosNorm.Length == 0 || survNormNodes.Count == 0)
                return (0.0, 1.0);

            int mCount = survNormNodes.Count;
            var order = new int[mCount];
            for (int j = 0; j < mCount; ++j) order[j] = j;
            Array.Sort(order, (a, b) => survNormNodes[b].Radius.CompareTo(survNormNodes[a].Radius));

            var cx = new double[mCount];
            var cy = new double[mCount];
            var cz = new double[mCount];
            var radii = new double[mCount];
            var rdArr = new double[mCount];
            var rdSqArr = new double[mCount];
            for (int j = 0; j < mCount; ++j) {
                var node = survNormNodes[order[j]];
                cx[j] = node.Center.x;
                cy[j] = node.Center.y;
                cz[j] = node.Center.z;
                double r = node.Radius;
                radii[j] = r;
                double rd = r + deltaNorm + 1e-9;
                rdArr[j] = rd;
                rdSqArr[j] = rd * rd;
            }

            int step = Math.Max(1, samplePosNorm.Length / 600);
            double totalArea = 0.0, coveredArea = 0.0, maxGap = 0.0;

            for (int i = 0; i < samplePosNorm.Length; i += step) {
                Vector3d p = samplePosNorm[i];
                double px = p.x, py = p.y, pz = p.z;
                double area = sampleAreasNorm[i];
                totalArea += area;

                bool covered = false;
                for (int j = 0; j < mCount; ++j) {
                    double rd = rdArr[j];
                    double dx = px - cx[j];
                    if (dx > rd || dx < -rd) continue;
                    double dy = py - cy[j];
                    if (dy > rd || dy < -rd) continue;
                    double dz = pz - cz[j];
                    if (dz > rd || dz < -rd) continue;
                    if (dx * dx + dy * dy + dz * dz <= rdSqArr[j]) {
                        covered = true;
                        break;
                    }
                }
                if (covered) {
                    coveredArea += area;
                    continue;
                }

                double minDistOutside = double.PositiveInfinity;
                for (int j = 0; j < mCount; ++j) {
                    double dx = px - cx[j];
                    double dy = py - cy[j];
                    double dz = pz - cz[j];
                    if (!double.IsPositiveInfinity(minDistOutside)) {
                        double bound = minDistOutside + radii[j] + 1e-12;
                        if (dx > bound || dx < -bound || dy > bound || dy < -bound || dz > bound || dz < -bound)
                            continue;
                    }
                    double d = Math.Sqrt(dx * dx + dy * dy + dz * dz) - radii[j];
                    if (d < minDistOutside) minDistOutside = d;
                }
                double posGap = Math.Max(0.0, minDistOutside);
                if (posGap > maxGap) maxGap = posGap;
            }
            return (totalArea > 0 ? coveredArea / totalArea : 0.0, maxGap);
        }

        static double SphereLuneVolume(Vector3d ca, double R, Vector3d cb, double r)
        {
            if (!(R > 0)) return 0.0;
            double vA = (4.0 / 3.0) * Math.PI * R * R * R;
            if (!(r > 0)) return vA;

            double d = ca.Distance(cb);
            if (d + R <= r) return 0.0;
            if (d >= R + r) return vA;
            if (d + r <= R) return vA - (4.0 / 3.0) * Math.PI * r * r * r;

            double s = R + r - d;
            double vCap = Math.PI * s * s * (d * d + 2.0 * d * r - 3.0 * r * r + 2.0 * d * R + 6.0 * r * R - 3.0 * R * R) / (12.0 * d);
            if (vCap < 0) vCap = 0;
            if (vCap > vA) vCap = vA;
            return vA - vCap;
        }

        static double MinEnclosingSphereRadius4(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3)
        {
            Vector3d[] pts = { p0, p1, p2, p3 };
            double bestR = double.PositiveInfinity;
            double maxPairDist = 0.0;
            const double eps = 1e-11;

            bool EnclosesAll(Vector3d c, double r)
            {
                double rTol = r * (1.0 + eps) + 1e-12;
                double r2 = rTol * rTol;
                for (int i = 0; i < 4; ++i)
                    if (c.DistanceSquared(pts[i]) > r2) return false;
                return true;
            }

            for (int i = 0; i < 4; ++i) {
                for (int j = i + 1; j < 4; ++j) {
                    Vector3d c = 0.5 * (pts[i] + pts[j]);
                    double pairDist = pts[i].Distance(pts[j]);
                    if (pairDist > maxPairDist) maxPairDist = pairDist;
                    double r = 0.5 * pairDist;
                    if (r < bestR && EnclosesAll(c, r))
                        bestR = r;
                }
            }
            if (!double.IsPositiveInfinity(bestR))
                return bestR;

            for (int skip = 0; skip < 4; ++skip) {
                int idx = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                for (int i = 0; i < 4; ++i) {
                    if (i == skip) continue;
                    if (idx == 0) a = pts[i];
                    else if (idx == 1) b = pts[i];
                    else d = pts[i];
                    idx++;
                }
                Vector3d ab = b - a, ac = d - a;
                Vector3d cr = ab.Cross(ac);
                double denom = 2.0 * cr.LengthSquared;
                if (denom > 1e-30) {
                    Vector3d c = a + (ac.LengthSquared * cr.Cross(ab) + ab.LengthSquared * ac.Cross(cr)) / denom;
                    double r = c.Distance(a);
                    if (r < bestR && EnclosesAll(c, r))
                        bestR = r;
                }
            }
            if (!double.IsPositiveInfinity(bestR))
                return bestR;

            Vector3d c4 = Delaunay3.Circumcenter(p0, p1, p2, p3);
            return IsFinite(c4) ? c4.Distance(p0) : 0.5 * maxPairDist;
        }

        static double MaxSeparationAngleDeg(Vector3d c, Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3)
        {
            Vector3d[] v = {
                (p0 - c).Normalized,
                (p1 - c).Normalized,
                (p2 - c).Normalized,
                (p3 - c).Normalized
            };
            double minDot = 1.0;
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j)
                    minDot = Math.Min(minDot, v[i].Dot(v[j]));
            minDot = Math.Max(-1.0, Math.Min(1.0, minDot));
            return Math.Acos(minDot) * (180.0 / Math.PI);
        }

        static int CompareVecLex(Vector3d u, Vector3d v)
        {
            int cmp = u.x.CompareTo(v.x);
            if (cmp != 0) return cmp;
            cmp = u.y.CompareTo(v.y);
            return cmp != 0 ? cmp : u.z.CompareTo(v.z);
        }

        static ulong ComputeMorton(Vector3d p, AxisAlignedBox3d box)
        {
            Vector3d d = box.Diagonal;
            double ux = d.x > 0 ? Math.Max(0.0, Math.Min(1.0, (p.x - box.Min.x) / d.x)) : 0.5;
            double uy = d.y > 0 ? Math.Max(0.0, Math.Min(1.0, (p.y - box.Min.y) / d.y)) : 0.5;
            double uz = d.z > 0 ? Math.Max(0.0, Math.Min(1.0, (p.z - box.Min.z) / d.z)) : 0.5;
            uint ix = (uint)Math.Min(1023, (int)(ux * 1023.0));
            uint iy = (uint)Math.Min(1023, (int)(uy * 1023.0));
            uint iz = (uint)Math.Min(1023, (int)(uz * 1023.0));
            return (SpreadBits(ix) << 2) | (SpreadBits(iy) << 1) | SpreadBits(iz);
        }

        static ulong SpreadBits(uint v)
        {
            ulong x = v & 0x3FFUL;
            x = (x | (x << 16)) & 0xFF0000FFUL;
            x = (x | (x << 8)) & 0xF00F00F00FUL;
            x = (x | (x << 4)) & 0x30C30C30C3UL;
            x = (x | (x << 2)) & 0x9249249249249UL;
            return x;
        }

        static long ComputeNormalizedChecksum(List<MedialNode> normNodes, List<MedialEdge> normEdges, List<MedialFace> normFaces)
        {
            long h = 1469598103934665603L;
            void Mix(long v) { h = (h ^ v) * 1099511628211L; }
            Mix(normNodes.Count);
            Mix(normEdges.Count);
            Mix(normFaces.Count);
            foreach (var nd in normNodes) {
                Mix(nd.Id);
                Mix(BitConverter.DoubleToInt64Bits(nd.Center.x));
                Mix(BitConverter.DoubleToInt64Bits(nd.Center.y));
                Mix(BitConverter.DoubleToInt64Bits(nd.Center.z));
                Mix(BitConverter.DoubleToInt64Bits(nd.Radius));
            }
            foreach (var ed in normEdges) {
                Mix(ed.A);
                Mix(ed.B);
                Mix(BitConverter.DoubleToInt64Bits(ed.Length));
            }
            foreach (var fc in normFaces) {
                Mix(fc.Id);
                Mix(fc.VertexIds.Length);
                foreach (int v in fc.VertexIds) Mix(v);
            }
            return h;
        }

        static int FirstElement(HashSet<int> set)
        {
            foreach (int v in set) return v;
            return -1;
        }

        static bool IsFinite(Vector3d v)
        {
            return !(double.IsNaN(v.x) || double.IsNaN(v.y) || double.IsNaN(v.z)
                  || double.IsInfinity(v.x) || double.IsInfinity(v.y) || double.IsInfinity(v.z));
        }

        static Vector3d ScaleVec(Vector3d v, int k)
        {
            return new Vector3d(Math.ScaleB(v.x, k), Math.ScaleB(v.y, k), Math.ScaleB(v.z, k));
        }
    }
}
