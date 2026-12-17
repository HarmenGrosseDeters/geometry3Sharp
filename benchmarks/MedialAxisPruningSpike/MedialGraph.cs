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
        LengthPrune0_5x,
        LengthPrune1x,
        LengthPrune1_5x,
        LengthPrune2x,
        LengthPrune2_5x,
        LengthPrune3x,
        LengthPrune3_5x,
        LengthPrune4x,
        LengthPrune4_5x,
        LengthPrune5x,
        LengthPrune6x,
        LengthPrune8x,
        LambdaMA1x,
        LambdaMA2x,
        ThetaSMA30,
        ThetaSMA60,
        CarriedFlowTet,
        CarriedFlowExcl0_25x,
        CarriedFlowExcl,
        CarriedFlowExcl1x,
        CarriedFlowExcl1_5x,
        CarriedFlowExcl2x,
        CarriedFlowExclLegacyLune,
        CarriedFlowGuarded,
        CarriedFlowGuarded1x
    }

    public enum MutantMode
    {
        None = 0,
        DeskNoteThresholdDelta = 1,
        DisableCycleGuard = 2,
        DisableKirchhoffAccumulation = 3,
        DisableBallClip = 4,
        DisableCanonicalSort = 5,
        DisableBaseCollapse = 6,
        DisableCoverageFloorGuard = 7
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
        public int SmallSheets;
        public int LargeSheets;
        public int CurveBranches;
        public int RimChords;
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
        public int InputSolidBetti0;
        public int InputSolidBetti1;
        public int InputSolidBetti2;
        public bool InputSolidManifold;
        public int SampleSites;
        public int DelaunayCells;
        public int RawInteriorTets;
        public int RawPreNodes;
        public int RawPreEdges;
        public int RawPreFaces;
        public int RawPreSheets;
        public int RawPreCurveBranches;
        public int RawPreRimChords;
        public int RawPreBranches;
        public int RawPreBetti0;
        public int RawPreBetti1;
        public int RawPreBetti2;
        public double Diag;
        public int ScaleExp;
        public Vector3d NormShift;
        public double TotalSurfaceArea;
        public double PartitionedFootprintArea;
        public double Stage1BallsMs;
        public double Stage2ConsolidateMs;
        public double Stage3ComplexMs;
        public double BaseCollapseMs;
        public double ExtractMs;
        public bool TimedOut;
        public int FloodFillFlippedCount;
        public int MultiPointRejectedNearBaryCount;
        public int DualFacesRejectedAllDeg2;
        public int PrimalTetBetti0;
        public int PrimalTetBetti1;
        public int PrimalTetBetti2;
        public List<MedialNode> Nodes = new List<MedialNode>();
        public List<MedialEdge> Edges = new List<MedialEdge>();
        public List<MedialFace> Faces = new List<MedialFace>();
        public List<MedialNode> RawPreNodesList;
        public List<MedialEdge> RawPreEdgesList;
        public List<MedialFace> RawPreFacesList;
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
        public bool SkipPocketFloodFill { get; set; } = false;
        public bool UseMultiPointInteriorTest { get; set; } = false;
        public int ForceSubdiv { get; set; } = 0;
        public bool ComputePrimalTetBetti { get; set; } = false;
        public bool CapturePreComplex { get; set; } = false;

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

            var solidBetti = ComputeInputSolidBetti(normMesh);
            res.InputSolidBetti0 = solidBetti.Betti0;
            res.InputSolidBetti1 = solidBetti.Betti1;
            res.InputSolidBetti2 = solidBetti.Betti2;
            res.InputSolidManifold = solidBetti.IsManifold;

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

            // Collect deduplicated surface sample sites with remesh-neutral subdivision and aligned 1e-9 dedup tolerance.
            double normAreaTotal = 0.0;
            var sitePositions = new List<Vector3d>(normMesh.VertexCount * 2);
            var siteAreas = new List<double>(normMesh.VertexCount * 2);
            var vertKeyToSite = new Dictionary<(long, long, long), int>(normMesh.VertexCount * 2);

            int addSite(Vector3d pos, double area)
            {
                var key = (
                    (long)Math.Round(pos.x * 1e9),
                    (long)Math.Round(pos.y * 1e9),
                    (long)Math.Round(pos.z * 1e9)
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

            foreach (int tid in normMesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                normMesh.GetTriVertices(tid, ref a, ref b, ref c);
                double area = normMesh.GetTriArea(tid);
                if (!(area > 0) || double.IsNaN(area))
                    continue;
                normAreaTotal += area;

                double maxEdgeLen = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
                int subdiv = 1;
                if (maxEdgeLen > 0.25) {
                    subdiv = (int)Math.Ceiling(maxEdgeLen / 0.14);
                    if (subdiv < 2) subdiv = 2;
                    if (subdiv > 6) subdiv = 6;
                }
                if (ForceSubdiv >= 2 && subdiv < ForceSubdiv)
                    subdiv = ForceSubdiv;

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
                if (dt.Insert(sortedPos[i], -1, 1e-9, out int v) == Delaunay3.InsertResult.Inserted) {
                    while (dtVertexToSite.Count <= v) dtVertexToSite.Add(-1);
                    dtVertexToSite[v] = i;
                }
            }
            res.DelaunayCells = dt.CellCount;

            static bool IsPointInside(DMeshAABBTree3 aabb, Vector3d pt)
            {
                return Math.Abs(aabb.WindingNumber(pt)) > 0.75;
            }

            AxisAlignedBox3d looseNorm = new AxisAlignedBox3d(
                normBounds.Min - new Vector3d(1e-4, 1e-4, 1e-4),
                normBounds.Max + new Vector3d(1e-4, 1e-4, 1e-4));

            int maxCell = dt.MaxCellID;
            var isFiniteCell = new bool[maxCell];
            var isInterior = new bool[maxCell];
            var cellVols = new double[maxCell];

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
                double tetVol = Math.Abs(Vector3d.Dot(p1 - p0, (p2 - p0).Cross(p3 - p0))) / 6.0;
                isFiniteCell[c] = true;
                cellVols[c] = tetVol;

                Vector3d bary = 0.25 * (p0 + p1 + p2 + p3);
                if (IsPointInside(tree, bary)) {
                    if (UseMultiPointInteriorTest) {
                        bool c0 = IsPointInside(tree, 0.75 * p0 + 0.25 * bary);
                        bool c1 = IsPointInside(tree, 0.75 * p1 + 0.25 * bary);
                        bool c2 = IsPointInside(tree, 0.75 * p2 + 0.25 * bary);
                        bool c3 = IsPointInside(tree, 0.75 * p3 + 0.25 * bary);
                        if (c0 && c1 && c2 && c3)
                            isInterior[c] = true;
                        else
                            res.MultiPointRejectedNearBaryCount++;
                    } else {
                        isInterior[c] = true;
                    }
                }
            }

            // Repair trapped internal non-interior pockets when solid has Betti2 == 0 via exterior flood fill from superbox.
            if (res.InputSolidBetti2 == 0 && !SkipPocketFloodFill) {
                var reached = new bool[maxCell];
                var qInf = new Queue<int>();
                foreach (int c in dt.CellIndices()) {
                    if (!isFiniteCell[c] && !isInterior[c]) {
                        reached[c] = true;
                        qInf.Enqueue(c);
                    }
                }
                while (qInf.Count > 0) {
                    int cur = qInf.Dequeue();
                    for (int f = 0; f < 4; ++f) {
                        int nb = dt.Neighbour(cur, f);
                        if (nb < 0 || nb >= maxCell || reached[nb] || isInterior[nb])
                            continue;
                        reached[nb] = true;
                        qInf.Enqueue(nb);
                    }
                }
                foreach (int c in dt.CellIndices()) {
                    if (isFiniteCell[c] && !isInterior[c] && !reached[c]) {
                        isInterior[c] = true;
                        res.FloodFillFlippedCount++;
                    }
                }
            }

            // Prune detached micro-sliver noise-fold pockets below 0.5% of total interior volume while preserving Betti0 main components.
            var compVisited = new bool[maxCell];
            var components = new List<(double Vol, List<int> Cells)>();
            double totalInteriorVol = 0.0;
            foreach (int c in dt.CellIndices()) {
                if (!isInterior[c] || compVisited[c])
                    continue;
                var cells = new List<int>();
                var qComp = new Queue<int>();
                compVisited[c] = true;
                qComp.Enqueue(c);
                double cVol = 0.0;
                while (qComp.Count > 0) {
                    int cur = qComp.Dequeue();
                    cells.Add(cur);
                    cVol += cellVols[cur];
                    for (int f = 0; f < 4; ++f) {
                        int nb = dt.Neighbour(cur, f);
                        if (nb < 0 || nb >= maxCell || !isInterior[nb] || compVisited[nb])
                            continue;
                        compVisited[nb] = true;
                        qComp.Enqueue(nb);
                    }
                }
                totalInteriorVol += cVol;
                components.Add((cVol, cells));
            }
            if (components.Count > 1) {
                components.Sort((a, b) => b.Vol.CompareTo(a.Vol));
                int keepTop = Math.Max(1, res.InputSolidBetti0);
                double volThresh = 0.005 * totalInteriorVol;
                for (int ci = 0; ci < components.Count; ++ci) {
                    if (ci < keepTop || components[ci].Vol >= volThresh)
                        continue;
                    foreach (int cDrop in components[ci].Cells)
                        isInterior[cDrop] = false;
                }
            }

            if (ComputePrimalTetBetti) {
                var primalBetti = ComputePrimalTetComplexBetti(dt, isInterior);
                res.PrimalTetBetti0 = primalBetti.Betti0;
                res.PrimalTetBetti1 = primalBetti.Betti1;
                res.PrimalTetBetti2 = primalBetti.Betti2;
            }

            var cellRecords = new List<(int CellId, MedialNode Node, Vector3d Bary, Index4i DtVerts, Vector3d[] Pts)>();
            foreach (int c in dt.CellIndices()) {
                if (!isInterior[c])
                    continue;
                Index4i cv = dt.GetCell(c);
                Vector3d p0 = dt.GetVertex(cv.a);
                Vector3d p1 = dt.GetVertex(cv.b);
                Vector3d p2 = dt.GetVertex(cv.c);
                Vector3d p3 = dt.GetVertex(cv.d);
                Vector3d bary = 0.25 * (p0 + p1 + p2 + p3);
                double tetVol = cellVols[c];

                Vector3d cc = dt.Circumcenter(c);
                double ccRad = IsFinite(cc) ? cc.Distance(p0) : 0.0;
                bool hasInteriorCC = IsFinite(cc) && ccRad > 0 && !double.IsInfinity(ccRad) && looseNorm.Contains(cc) && IsPointInside(tree, cc);

                Vector3d nodeCtr;
                double nodeRad;
                double sepAng;
                if (hasInteriorCC) {
                    nodeCtr = cc;
                    int nearestTri = tree.FindNearestTriangle(cc, out double dSurfSq);
                    double dSurf = (nearestTri != DMesh3.InvalidID && dSurfSq >= 0.0 && double.IsFinite(dSurfSq))
                        ? Math.Sqrt(dSurfSq)
                        : ccRad;
                    nodeRad = Math.Min(ccRad, dSurf);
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
                if (!allDeg2) {
                    res.DualFacesRejectedAllDeg2++;
                    continue;
                }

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

            var preTopo = Compute2ComplexTopology(nodesList, edgesList, facesList);
            res.RawPreNodes = nodesList.Count;
            res.RawPreEdges = edgesList.Count;
            res.RawPreFaces = facesList.Count;
            res.RawPreSheets = preTopo.SheetCount;
            res.RawPreCurveBranches = preTopo.CurveBranches;
            res.RawPreRimChords = preTopo.RimChords;
            res.RawPreBranches = preTopo.SheetCount + (preTopo.CurveBranches - preTopo.RimChords);
            res.RawPreBetti0 = preTopo.Betti0;
            res.RawPreBetti1 = preTopo.Betti1;
            res.RawPreBetti2 = preTopo.Betti2;
            if (CapturePreComplex || ComputePrimalTetBetti) {
                res.RawPreNodesList = new List<MedialNode>(nodesList);
                res.RawPreEdgesList = new List<MedialEdge>(edgesList);
                res.RawPreFacesList = new List<MedialFace>(facesList);
            }

            if (Mutant != MutantMode.DisableBaseCollapse) {
                ReduceBaseComplex(nodesList, edgesList, facesList, Mutant != MutantMode.DisableCanonicalSort,
                    out nodesList, out edgesList, out facesList, out double collapseMs);
                res.BaseCollapseMs = collapseMs;
            }

            res.Nodes = nodesList;
            res.Edges = edgesList;
            res.Faces = facesList;
            res.ExtractMs = sw.Elapsed.TotalMilliseconds;
            return res;
        }

        internal static (int Betti0, int Betti1, int Betti2, bool IsManifold) ComputeInputSolidBetti(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return (0, 0, 0, false);

            var edgeToTris = new Dictionary<(int, int), List<int>>(mesh.TriangleCount * 2);
            var triVerts = new Dictionary<int, Index3i>(mesh.TriangleCount);
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                triVerts[tid] = tv;
                void RegEdge(int a, int b)
                {
                    var key = a < b ? (a, b) : (b, a);
                    if (!edgeToTris.TryGetValue(key, out var lst))
                        edgeToTris[key] = lst = new List<int>(2);
                    lst.Add(tid);
                }
                RegEdge(tv.a, tv.b);
                RegEdge(tv.b, tv.c);
                RegEdge(tv.c, tv.a);
            }

            bool isManifold = true;
            foreach (var kv in edgeToTris) {
                if (kv.Value.Count != 2) {
                    isManifold = false;
                    break;
                }
            }

            var visited = new HashSet<int>(mesh.TriangleCount);
            var shells = new List<(double SignedVol, int Genus)>();
            foreach (int startTid in triVerts.Keys) {
                if (!visited.Add(startTid))
                    continue;
                var q = new Queue<int>();
                q.Enqueue(startTid);
                var cVerts = new HashSet<int>();
                var cEdges = new HashSet<(int, int)>();
                int cTris = 0;
                double signedVol6 = 0.0;

                while (q.Count > 0) {
                    int tid = q.Dequeue();
                    cTris++;
                    Index3i tv = triVerts[tid];
                    cVerts.Add(tv.a);
                    cVerts.Add(tv.b);
                    cVerts.Add(tv.c);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    signedVol6 += Vector3d.Dot(a, b.Cross(c));

                    void StepEdge(int u, int v)
                    {
                        var key = u < v ? (u, v) : (v, u);
                        cEdges.Add(key);
                        if (edgeToTris.TryGetValue(key, out var lst)) {
                            foreach (int nb in lst) {
                                if (visited.Add(nb))
                                    q.Enqueue(nb);
                            }
                        }
                    }
                    StepEdge(tv.a, tv.b);
                    StepEdge(tv.b, tv.c);
                    StepEdge(tv.c, tv.a);
                }

                int chi = cVerts.Count - cEdges.Count + cTris;
                int g = Math.Max(0, (2 - chi) / 2);
                shells.Add((signedVol6 / 6.0, g));
            }

            if (shells.Count == 0)
                return (0, 0, 0, isManifold);

            int maxIdx = 0;
            double maxAbsVol = Math.Abs(shells[0].SignedVol);
            for (int i = 1; i < shells.Count; ++i) {
                double av = Math.Abs(shells[i].SignedVol);
                if (av > maxAbsVol) { maxAbsVol = av; maxIdx = i; }
            }
            bool outerPositive = shells[maxIdx].SignedVol >= 0.0;
            int b0 = 0, b1 = 0, b2 = 0;
            foreach (var s in shells) {
                b1 += s.Genus;
                bool isOuter = outerPositive ? (s.SignedVol >= 0.0) : (s.SignedVol <= 0.0);
                if (isOuter) b0++;
                else b2++;
            }
            return (b0, b1, b2, isManifold);
        }

        internal static void ReduceBaseComplex(
            List<MedialNode> rawNodes,
            List<MedialEdge> rawEdges,
            List<MedialFace> rawFaces,
            bool canonicalSort,
            out List<MedialNode> outNodes,
            out List<MedialEdge> outEdges,
            out List<MedialFace> outFaces,
            out double collapseMs)
        {
            var sw = Stopwatch.StartNew();
            int nV = rawNodes.Count;
            int nE = rawEdges.Count;
            int nF = rawFaces.Count;
            if (nV == 0) {
                outNodes = new List<MedialNode>();
                outEdges = new List<MedialEdge>();
                outFaces = new List<MedialFace>();
                collapseMs = 0.0;
                return;
            }

            var nodes = new MedialNode[nV];
            for (int i = 0; i < nV; ++i) {
                MedialNode src = rawNodes[i];
                nodes[i] = new MedialNode {
                    Id = i,
                    Center = src.Center,
                    Radius = src.Radius,
                    TetVolume = src.TetVolume,
                    FootprintArea = src.FootprintArea,
                    CircumradiusF = src.CircumradiusF,
                    SeparationAngle = src.SeparationAngle,
                    HasInteriorCircumcenter = src.HasInteriorCircumcenter,
                    ContactSites = src.ContactSites
                };
            }

            var edges = new MedialEdge[nE];
            for (int eid = 0; eid < nE; ++eid) {
                edges[eid] = new MedialEdge {
                    A = rawEdges[eid].A,
                    B = rawEdges[eid].B,
                    Length = rawEdges[eid].Length
                };
            }

            var faceVerts = new List<int>[nF];
            var faceEdges = new List<int>[nF];
            for (int fid = 0; fid < nF; ++fid) {
                faceVerts[fid] = new List<int>(rawFaces[fid].VertexIds);
                faceEdges[fid] = new List<int>(rawFaces[fid].EdgeIds);
            }

            bool[] vAlive = new bool[nV];
            bool[] eAlive = new bool[nE];
            bool[] fAlive = new bool[nF];
            Array.Fill(vAlive, true);
            Array.Fill(eAlive, true);
            Array.Fill(fAlive, true);

            var vEdges = new HashSet<int>[nV];
            for (int i = 0; i < nV; ++i) vEdges[i] = new HashSet<int>();
            for (int eid = 0; eid < nE; ++eid) {
                vEdges[edges[eid].A].Add(eid);
                vEdges[edges[eid].B].Add(eid);
            }

            var vFaces = new HashSet<int>[nV];
            for (int i = 0; i < nV; ++i) vFaces[i] = new HashSet<int>();
            var eFaces = new HashSet<int>[nE];
            for (int eid = 0; eid < nE; ++eid) eFaces[eid] = new HashSet<int>();
            for (int fid = 0; fid < nF; ++fid) {
                foreach (int vid in faceVerts[fid]) vFaces[vid].Add(fid);
                foreach (int eid in faceEdges[fid]) eFaces[eid].Add(fid);
            }

            int[] vStamp = new int[nV];
            int[] eStamp = new int[nE];

            bool IsFreeArcContiguous(int fid)
            {
                int freeCount = 0;
                foreach (int e2 in faceEdges[fid]) {
                    if (eAlive[e2] && eFaces[e2].Count == 1)
                        freeCount++;
                }
                if (freeCount <= 1) return freeCount == 1;
                var freeEdges = new List<int>(freeCount);
                foreach (int e2 in faceEdges[fid]) {
                    if (eAlive[e2] && eFaces[e2].Count == 1)
                        freeEdges.Add(e2);
                }
                var adj = new Dictionary<int, List<int>>(freeEdges.Count * 2);
                foreach (int e2 in freeEdges) {
                    int a = edges[e2].A, b = edges[e2].B;
                    if (!adj.TryGetValue(a, out var la)) adj[a] = la = new List<int>(2);
                    if (!adj.TryGetValue(b, out var lb)) adj[b] = lb = new List<int>(2);
                    la.Add(b);
                    lb.Add(a);
                }
                int deg1Count = 0;
                int startV = -1;
                foreach (var kv in adj) {
                    if (kv.Value.Count > 2) return false;
                    if (kv.Value.Count == 1) {
                        deg1Count++;
                        if (startV < 0) startV = kv.Key;
                    }
                }
                if (deg1Count != 2 || startV < 0) return false;
                var seen = new HashSet<int> { startV };
                var q = new Queue<int>();
                q.Enqueue(startV);
                while (q.Count > 0) {
                    int cur = q.Dequeue();
                    foreach (int nb in adj[cur]) {
                        if (seen.Add(nb)) q.Enqueue(nb);
                    }
                }
                return seen.Count == adj.Count;
            }

            void CollapseType2Leaf(int u, int eid, int p)
            {
                vAlive[u] = false;
                eAlive[eid] = false;
                vEdges[u].Remove(eid);
                vEdges[p].Remove(eid);
                nodes[p].TetVolume += nodes[u].TetVolume;
                nodes[p].FootprintArea += nodes[u].FootprintArea;
                nodes[p].CircumradiusF = Math.Max(nodes[p].CircumradiusF, nodes[u].CircumradiusF);
                nodes[p].SeparationAngle = Math.Max(nodes[p].SeparationAngle, nodes[u].SeparationAngle);
            }

            void CollapseType1RimFace(int eid, int fid, out int[] fVertsSnap, out int[] fEdgesSnap)
            {
                MedialEdge e = edges[eid];
                fVertsSnap = faceVerts[fid].ToArray();
                fEdgesSnap = faceEdges[fid].ToArray();
                fAlive[fid] = false;
                eAlive[eid] = false;
                vEdges[e.A].Remove(eid);
                vEdges[e.B].Remove(eid);
                foreach (int e2 in fEdgesSnap) eFaces[e2].Remove(fid);
                foreach (int x in fVertsSnap) vFaces[x].Remove(fid);
            }

            static double BallExcessOutsideSegment(
                Vector3d c, double r, Vector3d a, double ra, Vector3d b, double rb, out double refR)
            {
                double signedBest = c.Distance(a) + r - ra;
                double bestEx = Math.Max(0.0, signedBest);
                double localRefR = ra;

                void ConsiderT(double t)
                {
                    Vector3d pt = (1.0 - t) * a + t * b;
                    double rt = (1.0 - t) * ra + t * rb;
                    double signedEx = c.Distance(pt) + r - rt;
                    if (signedEx < signedBest) {
                        signedBest = signedEx;
                        bestEx = Math.Max(0.0, signedEx);
                        localRefR = rt;
                    }
                }

                ConsiderT(1.0);
                Vector3d d = b - a;
                double dLenSq = d.LengthSquared;
                if (dLenSq > 1e-24) {
                    double dLen = Math.Sqrt(dLenSq);
                    double dr = rb - ra;
                    if (Math.Abs(dr) < dLen * (1.0 - 1e-12)) {
                        Vector3d v = c - a;
                        double t0 = v.Dot(d) / dLenSq;
                        double h = (v - t0 * d).Length;
                        double radUnder = dLenSq - dr * dr;
                        double tStar = radUnder > 0.0 ? t0 + (h * dr) / (dLen * Math.Sqrt(radUnder)) : t0;
                        double tClamped = Math.Clamp(tStar, 0.0, 1.0);
                        if (tClamped > 0.0 && tClamped < 1.0)
                            ConsiderT(tClamped);
                    }
                }
                refR = localRefR;
                return bestEx;
            }

            // Global Scale-Axis classification (Giesen-Miklos-Pauly, s = 1.15):
            // Swallows all !HasInteriorCircumcenter / zero-radius sites and any ball strictly enclosed by s*R_core
            // across larger unswallowed core vertices or core segments while keeping flat sheets and >= 90 deg creases intact.
            const double scaleS = 1.15;
            bool[] isSwallowed = new bool[nV];
            var cand = new List<int>(nV);
            for (int v = 0; v < nV; ++v) {
                if (!nodes[v].HasInteriorCircumcenter || !(nodes[v].Radius > 0.0))
                    isSwallowed[v] = true;
                else
                    cand.Add(v);
            }

            cand.Sort((a, b) => {
                int cmp = nodes[b].Radius.CompareTo(nodes[a].Radius);
                if (cmp != 0) return cmp;
                if (canonicalSort) {
                    int lex = CompareVecLex(nodes[a].Center, nodes[b].Center);
                    if (lex != 0) return lex;
                }
                return a.CompareTo(b);
            });

            int candCount = cand.Count;
            var bvhStack0 = new int[128];
            if (candCount > 0) {
                var cPosX = new double[candCount];
                var cPosY = new double[candCount];
                var cPosZ = new double[candCount];
                var cRad = new double[candCount];
                var cSR = new double[candCount];
                var cActive = new bool[candCount];
                var pOrder = new int[candCount];
                var pSortKeys = new double[candCount];
                for (int ci = 0; ci < candCount; ++ci) {
                    int v = cand[ci];
                    Vector3d cV = nodes[v].Center;
                    cPosX[ci] = cV.x;
                    cPosY[ci] = cV.y;
                    cPosZ[ci] = cV.z;
                    double rv = nodes[v].Radius;
                    cRad[ci] = rv;
                    cSR[ci] = scaleS * rv;
                    pOrder[ci] = ci;
                }

                int maxPBvh = 2 * candCount + 4;
                var pParent = new int[maxPBvh];
                var pLeft = new int[maxPBvh];
                var pRight = new int[maxPBvh];
                var pCount = new int[maxPBvh];
                var pLeafOfItem = new int[candCount];
                var aMinX = new double[maxPBvh];
                var aMinY = new double[maxPBvh];
                var aMinZ = new double[maxPBvh];
                var aMaxX = new double[maxPBvh];
                var aMaxY = new double[maxPBvh];
                var aMaxZ = new double[maxPBvh];
                var aMaxR = new double[maxPBvh];
                var aMaxSR = new double[maxPBvh];
                int pBvhNodes = 0;

                int BuildPointBvh(int start, int count, int parent)
                {
                    int nodeId = pBvhNodes++;
                    pParent[nodeId] = parent;
                    aMinX[nodeId] = double.PositiveInfinity;
                    aMinY[nodeId] = double.PositiveInfinity;
                    aMinZ[nodeId] = double.PositiveInfinity;
                    aMaxX[nodeId] = double.NegativeInfinity;
                    aMaxY[nodeId] = double.NegativeInfinity;
                    aMaxZ[nodeId] = double.NegativeInfinity;
                    aMaxR[nodeId] = 0.0;
                    aMaxSR[nodeId] = 0.0;

                    if (count <= 16) {
                        pLeft[nodeId] = start;
                        pCount[nodeId] = count;
                        for (int idx = start; idx < start + count; ++idx)
                            pLeafOfItem[pOrder[idx]] = nodeId;
                        return nodeId;
                    }

                    double cMinX = double.PositiveInfinity, cMinY = double.PositiveInfinity, cMinZ = double.PositiveInfinity;
                    double cMaxX = double.NegativeInfinity, cMaxY = double.NegativeInfinity, cMaxZ = double.NegativeInfinity;
                    int end = start + count;
                    for (int idx = start; idx < end; ++idx) {
                        int j = pOrder[idx];
                        if (cPosX[j] < cMinX) cMinX = cPosX[j];
                        if (cPosX[j] > cMaxX) cMaxX = cPosX[j];
                        if (cPosY[j] < cMinY) cMinY = cPosY[j];
                        if (cPosY[j] > cMaxY) cMaxY = cPosY[j];
                        if (cPosZ[j] < cMinZ) cMinZ = cPosZ[j];
                        if (cPosZ[j] > cMaxZ) cMaxZ = cPosZ[j];
                    }
                    double spanX = cMaxX - cMinX, spanY = cMaxY - cMinY, spanZ = cMaxZ - cMinZ;
                    double maxSpan = Math.Max(spanX, Math.Max(spanY, spanZ));
                    if (maxSpan > 0.0) {
                        double[] coord = spanX >= spanY && spanX >= spanZ ? cPosX
                                       : (spanY >= spanZ ? cPosY : cPosZ);
                        for (int idx = start; idx < end; ++idx)
                            pSortKeys[idx] = coord[pOrder[idx]];
                        Array.Sort(pSortKeys, pOrder, start, count);
                    }

                    int mid = count / 2;
                    pCount[nodeId] = 0;
                    pLeft[nodeId] = BuildPointBvh(start, mid, nodeId);
                    pRight[nodeId] = BuildPointBvh(start + mid, count - mid, nodeId);
                    return nodeId;
                }

                int pRoot = BuildPointBvh(0, candCount, -1);

                for (int ci = 0; ci < candCount; ++ci) {
                    int v = cand[ci];
                    double vx = cPosX[ci], vy = cPosY[ci], vz = cPosZ[ci];
                    double rv = cRad[ci];
                    double srv = cSR[ci];
                    double absVMax = Math.Max(Math.Abs(vx), Math.Max(Math.Abs(vy), Math.Abs(vz)));
                    bool swallowed = false;

                    int sp = 0;
                    bvhStack0[sp++] = pRoot;
                    while (sp > 0) {
                        int bn = bvhStack0[--sp];
                        if (aMaxR[bn] <= rv)
                            continue;
                        double maxDiff = aMaxSR[bn] - srv;
                        double pad = maxDiff + 1e-11 * (aMaxSR[bn] + absVMax);
                        if (vx < aMinX[bn] - pad || vx > aMaxX[bn] + pad ||
                            vy < aMinY[bn] - pad || vy > aMaxY[bn] + pad ||
                            vz < aMinZ[bn] - pad || vz > aMaxZ[bn] + pad)
                            continue;

                        int cnt = pCount[bn];
                        if (cnt > 0) {
                            int s = pLeft[bn];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int j = pOrder[idx];
                                if (!cActive[j] || cRad[j] <= rv)
                                    continue;
                                double diff = cSR[j] - srv;
                                double dx = vx - cPosX[j];
                                if (dx > diff || dx < -diff) continue;
                                double dy = vy - cPosY[j];
                                if (dy > diff || dy < -diff) continue;
                                double dz = vz - cPosZ[j];
                                if (dz > diff || dz < -diff) continue;
                                if (dx * dx + dy * dy + dz * dz <= diff * diff) {
                                    swallowed = true;
                                    sp = 0;
                                    break;
                                }
                            }
                        } else {
                            int L = pLeft[bn], R = pRight[bn];
                            bool okL = aMaxR[L] > rv, okR = aMaxR[R] > rv;
                            if (okL && okR) {
                                if (aMaxR[L] <= aMaxR[R]) {
                                    bvhStack0[sp++] = L;
                                    bvhStack0[sp++] = R;
                                } else {
                                    bvhStack0[sp++] = R;
                                    bvhStack0[sp++] = L;
                                }
                            } else if (okL) {
                                bvhStack0[sp++] = L;
                            } else if (okR) {
                                bvhStack0[sp++] = R;
                            }
                        }
                    }

                    if (swallowed) {
                        isSwallowed[v] = true;
                    } else {
                        cActive[ci] = true;
                        int cur = pLeafOfItem[ci];
                        while (cur >= 0) {
                            bool chg = false;
                            if (vx < aMinX[cur]) { aMinX[cur] = vx; chg = true; }
                            if (vx > aMaxX[cur]) { aMaxX[cur] = vx; chg = true; }
                            if (vy < aMinY[cur]) { aMinY[cur] = vy; chg = true; }
                            if (vy > aMaxY[cur]) { aMaxY[cur] = vy; chg = true; }
                            if (vz < aMinZ[cur]) { aMinZ[cur] = vz; chg = true; }
                            if (vz > aMaxZ[cur]) { aMaxZ[cur] = vz; chg = true; }
                            if (rv > aMaxR[cur]) { aMaxR[cur] = rv; chg = true; }
                            if (srv > aMaxSR[cur]) { aMaxSR[cur] = srv; chg = true; }
                            if (!chg) break;
                            cur = pParent[cur];
                        }
                    }
                }
            }

            // Edge pass: catch near-axis vertices sitting axially between two surviving core poles (descending radius, BVH-accelerated).
            var coreEdgeList = new List<(double MaxR, int A, int B)>();
            for (int eid = 0; eid < nE; ++eid) {
                int a = edges[eid].A, b = edges[eid].B;
                if (!isSwallowed[a] && !isSwallowed[b] && a != b) {
                    double maxR = Math.Max(nodes[a].Radius, nodes[b].Radius);
                    coreEdgeList.Add((maxR, a, b));
                }
            }
            coreEdgeList.Sort((x, y) => {
                int c = y.MaxR.CompareTo(x.MaxR);
                if (c != 0) return c;
                c = x.A.CompareTo(y.A);
                return c != 0 ? c : x.B.CompareTo(y.B);
            });

            int ceCount = coreEdgeList.Count;
            if (ceCount > 0 && candCount > 0) {
                var ceA = new int[ceCount];
                var ceB = new int[ceCount];
                var ceMinX = new double[ceCount];
                var ceMaxX = new double[ceCount];
                var ceMinY = new double[ceCount];
                var ceMaxY = new double[ceCount];
                var ceMinZ = new double[ceCount];
                var ceMaxZ = new double[ceCount];
                var ceCenX = new double[ceCount];
                var ceCenY = new double[ceCount];
                var ceCenZ = new double[ceCount];
                var ceMaxR = new double[ceCount];
                var ceMaxSR = new double[ceCount];
                var eOrder = new int[ceCount];
                var eSortKeys = new double[ceCount];

                for (int k = 0; k < ceCount; ++k) {
                    int a = coreEdgeList[k].A, b = coreEdgeList[k].B;
                    ceA[k] = a;
                    ceB[k] = b;
                    Vector3d pa = nodes[a].Center, pb = nodes[b].Center;
                    ceMinX[k] = Math.Min(pa.x, pb.x);
                    ceMaxX[k] = Math.Max(pa.x, pb.x);
                    ceMinY[k] = Math.Min(pa.y, pb.y);
                    ceMaxY[k] = Math.Max(pa.y, pb.y);
                    ceMinZ[k] = Math.Min(pa.z, pb.z);
                    ceMaxZ[k] = Math.Max(pa.z, pb.z);
                    ceCenX[k] = 0.5 * (ceMinX[k] + ceMaxX[k]);
                    ceCenY[k] = 0.5 * (ceMinY[k] + ceMaxY[k]);
                    ceCenZ[k] = 0.5 * (ceMinZ[k] + ceMaxZ[k]);
                    ceMaxR[k] = coreEdgeList[k].MaxR;
                    ceMaxSR[k] = scaleS * coreEdgeList[k].MaxR;
                    eOrder[k] = k;
                }

                int maxEBvh = 2 * ceCount + 4;
                var ebMinX = new double[maxEBvh];
                var ebMaxX = new double[maxEBvh];
                var ebMinY = new double[maxEBvh];
                var ebMaxY = new double[maxEBvh];
                var ebMinZ = new double[maxEBvh];
                var ebMaxZ = new double[maxEBvh];
                var ebMaxR = new double[maxEBvh];
                var ebMaxSR = new double[maxEBvh];
                var ebLeft = new int[maxEBvh];
                var ebRight = new int[maxEBvh];
                var ebCount = new int[maxEBvh];
                int eBvhNodes = 0;

                int BuildEdgeBvh(int start, int count)
                {
                    int nodeId = eBvhNodes++;
                    double bMinX = double.PositiveInfinity, bMinY = double.PositiveInfinity, bMinZ = double.PositiveInfinity;
                    double bMaxX = double.NegativeInfinity, bMaxY = double.NegativeInfinity, bMaxZ = double.NegativeInfinity;
                    double cMinX = double.PositiveInfinity, cMinY = double.PositiveInfinity, cMinZ = double.PositiveInfinity;
                    double cMaxX = double.NegativeInfinity, cMaxY = double.NegativeInfinity, cMaxZ = double.NegativeInfinity;
                    double bMaxR = 0.0, bMaxSR = 0.0;

                    int end = start + count;
                    for (int idx = start; idx < end; ++idx) {
                        int k = eOrder[idx];
                        if (ceMinX[k] < bMinX) bMinX = ceMinX[k];
                        if (ceMaxX[k] > bMaxX) bMaxX = ceMaxX[k];
                        if (ceMinY[k] < bMinY) bMinY = ceMinY[k];
                        if (ceMaxY[k] > bMaxY) bMaxY = ceMaxY[k];
                        if (ceMinZ[k] < bMinZ) bMinZ = ceMinZ[k];
                        if (ceMaxZ[k] > bMaxZ) bMaxZ = ceMaxZ[k];
                        if (ceMaxR[k] > bMaxR) bMaxR = ceMaxR[k];
                        if (ceMaxSR[k] > bMaxSR) bMaxSR = ceMaxSR[k];
                        if (ceCenX[k] < cMinX) cMinX = ceCenX[k];
                        if (ceCenX[k] > cMaxX) cMaxX = ceCenX[k];
                        if (ceCenY[k] < cMinY) cMinY = ceCenY[k];
                        if (ceCenY[k] > cMaxY) cMaxY = ceCenY[k];
                        if (ceCenZ[k] < cMinZ) cMinZ = ceCenZ[k];
                        if (ceCenZ[k] > cMaxZ) cMaxZ = ceCenZ[k];
                    }
                    ebMinX[nodeId] = bMinX; ebMaxX[nodeId] = bMaxX;
                    ebMinY[nodeId] = bMinY; ebMaxY[nodeId] = bMaxY;
                    ebMinZ[nodeId] = bMinZ; ebMaxZ[nodeId] = bMaxZ;
                    ebMaxR[nodeId] = bMaxR; ebMaxSR[nodeId] = bMaxSR;

                    if (count <= 16) {
                        ebLeft[nodeId] = start;
                        ebCount[nodeId] = count;
                        return nodeId;
                    }

                    double spanX = cMaxX - cMinX, spanY = cMaxY - cMinY, spanZ = cMaxZ - cMinZ;
                    double maxSpan = Math.Max(spanX, Math.Max(spanY, spanZ));
                    if (maxSpan > 0.0) {
                        double[] coord = spanX >= spanY && spanX >= spanZ ? ceCenX
                                       : (spanY >= spanZ ? ceCenY : ceCenZ);
                        for (int idx = start; idx < end; ++idx)
                            eSortKeys[idx] = coord[eOrder[idx]];
                        Array.Sort(eSortKeys, eOrder, start, count);
                    }

                    int mid = count / 2;
                    ebCount[nodeId] = 0;
                    ebLeft[nodeId] = BuildEdgeBvh(start, mid);
                    ebRight[nodeId] = BuildEdgeBvh(start + mid, count - mid);
                    return nodeId;
                }

                int eRoot = BuildEdgeBvh(0, ceCount);

                for (int ci = 0; ci < candCount; ++ci) {
                    int v = cand[ci];
                    if (isSwallowed[v])
                        continue;
                    Vector3d cV = nodes[v].Center;
                    double rV = nodes[v].Radius;
                    double srV = scaleS * rV;
                    double absVMax = Math.Max(Math.Abs(cV.x), Math.Max(Math.Abs(cV.y), Math.Abs(cV.z)));

                    int sp = 0;
                    bvhStack0[sp++] = eRoot;
                    while (sp > 0) {
                        int bn = bvhStack0[--sp];
                        if (ebMaxR[bn] <= rV)
                            continue;
                        double maxDiffN = ebMaxSR[bn] - srV;
                        double pad = maxDiffN + 1e-11 * (ebMaxSR[bn] + absVMax);
                        if (cV.x < ebMinX[bn] - pad || cV.x > ebMaxX[bn] + pad ||
                            cV.y < ebMinY[bn] - pad || cV.y > ebMaxY[bn] + pad ||
                            cV.z < ebMinZ[bn] - pad || cV.z > ebMaxZ[bn] + pad)
                            continue;

                        int cnt = ebCount[bn];
                        if (cnt > 0) {
                            int s = ebLeft[bn];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int k = eOrder[idx];
                                if (ceMaxR[k] <= rV)
                                    continue;
                                int a = ceA[k], b = ceB[k];
                                if (a == v || b == v || isSwallowed[a] || isSwallowed[b])
                                    continue;
                                double maxDiff = ceMaxSR[k] - srV;
                                if (cV.x < ceMinX[k] - maxDiff || cV.x > ceMaxX[k] + maxDiff ||
                                    cV.y < ceMinY[k] - maxDiff || cV.y > ceMaxY[k] + maxDiff ||
                                    cV.z < ceMinZ[k] - maxDiff || cV.z > ceMaxZ[k] + maxDiff)
                                    continue;
                                double ex = BallExcessOutsideSegment(
                                    cV, srV, nodes[a].Center, scaleS * nodes[a].Radius, nodes[b].Center, scaleS * nodes[b].Radius, out double segSR);
                                if (ex <= 0.0 && segSR > srV) {
                                    isSwallowed[v] = true;
                                    sp = 0;
                                    break;
                                }
                            }
                        } else {
                            int L = ebLeft[bn], R = ebRight[bn];
                            bool okL = ebMaxR[L] > rV, okR = ebMaxR[R] > rV;
                            if (okL && okR) {
                                if (ebMaxR[L] <= ebMaxR[R]) {
                                    bvhStack0[sp++] = L;
                                    bvhStack0[sp++] = R;
                                } else {
                                    bvhStack0[sp++] = R;
                                    bvhStack0[sp++] = L;
                                }
                            } else if (okL) {
                                bvhStack0[sp++] = L;
                            } else if (okR) {
                                bvhStack0[sp++] = R;
                            }
                        }
                    }
                }
            }

            // Single-pass elementary Whitehead collapse of all swallowed vertices & incident rim faces.
            void RunSwallowedCollapse()
            {
                var pq = new PriorityQueue<(int Kind, int Id, int Stamp), (int ContigRank, int ExtRank, int BothRank, double Radius, int Kind, int Id)>();

                void TryEnqueueLeaf(int u)
                {
                    if (!vAlive[u] || vFaces[u].Count != 0 || vEdges[u].Count != 1 || !isSwallowed[u])
                        return;
                    int eid = FirstElement(vEdges[u]);
                    int p = edges[eid].A == u ? edges[eid].B : edges[eid].A;
                    if (!vAlive[p])
                        return;
                    int extRank = nodes[u].HasInteriorCircumcenter ? 1 : 0;
                    pq.Enqueue((0, u, ++vStamp[u]), (0, extRank, 0, nodes[u].Radius, 0, u));
                }

                void TryEnqueueRimEdge(int eid)
                {
                    if (!eAlive[eid] || eFaces[eid].Count != 1)
                        return;
                    int fid = FirstElement(eFaces[eid]);
                    if (!fAlive[fid])
                        return;
                    MedialEdge e = edges[eid];
                    bool swA = isSwallowed[e.A], swB = isSwallowed[e.B];
                    if (!((swA && swB) || (swA && vFaces[e.A].Count == 1) || (swB && vFaces[e.B].Count == 1)))
                        return;
                    int contigRank = IsFreeArcContiguous(fid) ? 0 : 1;
                    int extRank = (!nodes[e.A].HasInteriorCircumcenter || !nodes[e.B].HasInteriorCircumcenter) ? 0 : 1;
                    int bothRank = (isSwallowed[e.A] && isSwallowed[e.B]) ? 0 : 1;
                    double maxR = Math.Max(nodes[e.A].Radius, nodes[e.B].Radius);
                    pq.Enqueue((1, eid, ++eStamp[eid]), (contigRank, extRank, bothRank, maxR, 1, eid));
                }

                for (int v = 0; v < nV; ++v) TryEnqueueLeaf(v);
                for (int eid = 0; eid < nE; ++eid) TryEnqueueRimEdge(eid);

                while (pq.TryDequeue(out var item, out _)) {
                    if (item.Kind == 0) {
                        int u = item.Id;
                        if (!vAlive[u] || item.Stamp != vStamp[u] || vFaces[u].Count != 0 || vEdges[u].Count != 1 || !isSwallowed[u])
                            continue;
                        int eid = FirstElement(vEdges[u]);
                        int p = edges[eid].A == u ? edges[eid].B : edges[eid].A;
                        if (!vAlive[p])
                            continue;

                        CollapseType2Leaf(u, eid, p);

                        TryEnqueueLeaf(p);
                        foreach (int e2 in vEdges[p])
                            TryEnqueueRimEdge(e2);
                        foreach (int f2 in vFaces[p])
                            foreach (int e2 in faceEdges[f2])
                                TryEnqueueRimEdge(e2);
                    } else {
                        int eid = item.Id;
                        if (!eAlive[eid] || item.Stamp != eStamp[eid] || eFaces[eid].Count != 1)
                            continue;
                        int fid = FirstElement(eFaces[eid]);
                        if (!fAlive[fid])
                            continue;
                        MedialEdge e = edges[eid];
                        bool swA = isSwallowed[e.A], swB = isSwallowed[e.B];
                        if (!((swA && swB) || (swA && vFaces[e.A].Count == 1) || (swB && vFaces[e.B].Count == 1)))
                            continue;

                        CollapseType1RimFace(eid, fid, out int[] fVertsSnap, out int[] fEdgesSnap);

                        foreach (int e2 in fEdgesSnap)
                            if (e2 != eid) TryEnqueueRimEdge(e2);
                        foreach (int x in fVertsSnap) {
                            TryEnqueueLeaf(x);
                            if (vFaces[x].Count == 1) {
                                int remF = FirstElement(vFaces[x]);
                                foreach (int e2 in faceEdges[remF])
                                    TryEnqueueRimEdge(e2);
                            }
                        }
                    }
                }
            }

            // Phase 2: Component-atomic elementary Whitehead collapse of narrow ribbons using origin-tracked distance (beta=0.55).
            void RunAtomicNarrowRibbonCollapse()
            {
                const double beta = 0.55;
                var hasOrigin = new bool[nV];
                var peelOrig = new Vector3d[nV];
                var peelDist = new double[nV];

                bool TryGetRibbonFaceCollapse(int eid, out int fid, out double maxRatio)
                {
                    fid = -1; maxRatio = 0.0;
                    if (!eAlive[eid] || eFaces[eid].Count != 1)
                        return false;
                    fid = FirstElement(eFaces[eid]);
                    if (!fAlive[fid])
                        return false;

                    MedialEdge e = edges[eid];
                    if (isSwallowed[e.A] || isSwallowed[e.B]) {
                        maxRatio = 0.0;
                        return true;
                    }

                    Vector3d oA = hasOrigin[e.A] ? peelOrig[e.A] : nodes[e.A].Center;
                    Vector3d oB = hasOrigin[e.B] ? peelOrig[e.B] : nodes[e.B].Center;
                    var verts = faceVerts[fid];
                    int oppCount = 0;
                    for (int i = 0; i < verts.Count; ++i) {
                        int o = verts[i];
                        if (o == e.A || o == e.B) continue;
                        oppCount++;
                        if (isSwallowed[o]) continue;
                        double rO = nodes[o].Radius;
                        if (!(rO > 0.0))
                            return false;
                        Vector3d po = nodes[o].Center;
                        double dA = po.Distance(oA);
                        double dB = po.Distance(oB);
                        double dBest = dA < dB ? dA : dB;
                        double rRatio = dBest / rO;
                        if (rRatio > maxRatio) maxRatio = rRatio;
                    }
                    return oppCount > 0 && maxRatio <= beta;
                }

                var fVisited = new bool[nF];
                var compFaceQueue = new Queue<int>();
                var compFaces = new List<int>();
                var compEdgeSet = new HashSet<int>();
                var compEdges = new List<int>();
                var compVertSet = new HashSet<int>();
                var compVerts = new List<int>();
                var popped = new List<(int Eid, int Fid, int[] VertsSnap, int[] EdgesSnap)>();
                var pq = new PriorityQueue<(int Eid, int Stamp), (int SwRank, int ContigRank, double Ratio, double MinEndR, int Eid)>();

                void TryEnqueueRimEdge(int eid)
                {
                    if (!compEdgeSet.Contains(eid))
                        return;
                    if (TryGetRibbonFaceCollapse(eid, out int fid, out double maxRatio)) {
                        MedialEdge e = edges[eid];
                        int swRank = (isSwallowed[e.A] && isSwallowed[e.B]) ? 0
                            : ((isSwallowed[e.A] || isSwallowed[e.B]) ? 1 : 2);
                        int contigRank = IsFreeArcContiguous(fid) ? 0 : 1;
                        double minEndR = Math.Min(nodes[e.A].Radius, nodes[e.B].Radius);
                        pq.Enqueue((eid, ++eStamp[eid]), (swRank, contigRank, maxRatio, minEndR, eid));
                    }
                }

                for (int seedF = 0; seedF < nF; ++seedF) {
                    if (!fAlive[seedF] || fVisited[seedF])
                        continue;

                    compFaces.Clear();
                    compEdgeSet.Clear();
                    compEdges.Clear();
                    compVertSet.Clear();
                    compVerts.Clear();
                    compFaceQueue.Enqueue(seedF);
                    fVisited[seedF] = true;

                    while (compFaceQueue.Count > 0) {
                        int curF = compFaceQueue.Dequeue();
                        compFaces.Add(curF);
                        var fVerts = faceVerts[curF];
                        for (int i = 0; i < fVerts.Count; ++i) {
                            int v = fVerts[i];
                            if (compVertSet.Add(v))
                                compVerts.Add(v);
                        }
                        var fEdges = faceEdges[curF];
                        for (int i = 0; i < fEdges.Count; ++i) {
                            int fe = fEdges[i];
                            if (!eAlive[fe]) continue;
                            if (compEdgeSet.Add(fe))
                                compEdges.Add(fe);
                            foreach (int adjF in eFaces[fe]) {
                                if (fAlive[adjF] && !fVisited[adjF]) {
                                    fVisited[adjF] = true;
                                    compFaceQueue.Enqueue(adjF);
                                }
                            }
                        }
                    }

                    compEdges.Sort();
                    for (int i = 0; i < compEdges.Count; ++i) {
                        int ceid = compEdges[i];
                        if (eFaces[ceid].Count == 1) {
                            int ea = edges[ceid].A, eb = edges[ceid].B;
                            if (!isSwallowed[ea]) { hasOrigin[ea] = true; peelOrig[ea] = nodes[ea].Center; peelDist[ea] = 0.0; }
                            if (!isSwallowed[eb]) { hasOrigin[eb] = true; peelOrig[eb] = nodes[eb].Center; peelDist[eb] = 0.0; }
                        }
                    }

                    popped.Clear();
                    pq.Clear();
                    for (int i = 0; i < compEdges.Count; ++i)
                        TryEnqueueRimEdge(compEdges[i]);

                    while (pq.TryDequeue(out var item, out _)) {
                        int eid = item.Eid;
                        if (!eAlive[eid] || item.Stamp != eStamp[eid])
                            continue;
                        if (!TryGetRibbonFaceCollapse(eid, out int fid, out _))
                            continue;

                        MedialEdge e = edges[eid];
                        bool edgeSwallowed = isSwallowed[e.A] || isSwallowed[e.B];
                        if (!edgeSwallowed) {
                            if (!hasOrigin[e.A]) { hasOrigin[e.A] = true; peelOrig[e.A] = nodes[e.A].Center; peelDist[e.A] = 0.0; }
                            if (!hasOrigin[e.B]) { hasOrigin[e.B] = true; peelOrig[e.B] = nodes[e.B].Center; peelDist[e.B] = 0.0; }
                        }
                        Vector3d oA = peelOrig[e.A], oB = peelOrig[e.B];
                        CollapseType1RimFace(eid, fid, out int[] fVertsSnap, out int[] fEdgesSnap);
                        popped.Add((eid, fid, fVertsSnap, fEdgesSnap));

                        foreach (int e2 in fEdgesSnap)
                            if (e2 != eid) TryEnqueueRimEdge(e2);
                        if (edgeSwallowed) {
                            if (!isSwallowed[e.A] && !hasOrigin[e.A]) { hasOrigin[e.A] = true; peelOrig[e.A] = nodes[e.A].Center; peelDist[e.A] = 0.0; }
                            if (!isSwallowed[e.B] && !hasOrigin[e.B]) { hasOrigin[e.B] = true; peelOrig[e.B] = nodes[e.B].Center; peelDist[e.B] = 0.0; }
                        }
                        foreach (int x in fVertsSnap) {
                            if (!edgeSwallowed && x != e.A && x != e.B && !isSwallowed[x]) {
                                Vector3d px = nodes[x].Center;
                                double dA = px.Distance(oA);
                                double dB = px.Distance(oB);
                                double dBest = dA <= dB ? dA : dB;
                                Vector3d origBest = dA <= dB ? oA : oB;
                                if (!hasOrigin[x] || dBest < peelDist[x]) {
                                    hasOrigin[x] = true;
                                    peelDist[x] = dBest;
                                    peelOrig[x] = origBest;
                                }
                            }
                            foreach (int e2 in vEdges[x])
                                TryEnqueueRimEdge(e2);
                            foreach (int f2 in vFaces[x])
                                foreach (int e2 in faceEdges[f2])
                                    TryEnqueueRimEdge(e2);
                        }
                    }

                    if (popped.Count < compFaces.Count) {
                        for (int idx = popped.Count - 1; idx >= 0; --idx) {
                            var (uEid, uFid, uVerts, uEdges) = popped[idx];
                            fAlive[uFid] = true;
                            eAlive[uEid] = true;
                            MedialEdge ue = edges[uEid];
                            vEdges[ue.A].Add(uEid);
                            vEdges[ue.B].Add(uEid);
                            foreach (int x in uVerts)
                                vFaces[x].Add(uFid);
                            foreach (int fe in uEdges)
                                eFaces[fe].Add(uFid);
                            eFaces[uEid].Add(uFid);
                            if (faceVerts[uFid] is ICollection<int> fvCol && !fvCol.IsReadOnly && fvCol.Count == 0)
                                foreach (int x in uVerts)
                                    fvCol.Add(x);
                            if (faceEdges[uFid] is ICollection<int> feCol && !feCol.IsReadOnly && feCol.Count == 0)
                                foreach (int fe in uEdges)
                                    feCol.Add(fe);
                        }
                    }

                    for (int i = 0; i < compVerts.Count; ++i) {
                        int v = compVerts[i];
                        hasOrigin[v] = false;
                        peelDist[v] = 0.0;
                        peelOrig[v] = Vector3d.Zero;
                    }
                }
            }

            // Phase 3: Global enclosed-leaf collapse against all alive positive-radius vertices and alive edges (leafEta=0.22).
            void RunGlobalEnclosedLeafCollapse()
            {
                const double leafEta = 0.22;
                var ballWitA = new int[nV];
                Array.Fill(ballWitA, -1);
                var ballWitB = new int[nV];
                Array.Fill(ballWitB, -1);
                var carried = new List<int>[nV];
                var rehomeBuf = new List<(int Ball, int WitA, int WitB)>();
                var seenCarried = new HashSet<int>();

                int snapVCount = 0;
                for (int v = 0; v < nV; ++v)
                    if (vAlive[v] && nodes[v].Radius > 0.0)
                        snapVCount++;

                int snapECount = 0;
                for (int e = 0; e < nE; ++e) {
                    if (!eAlive[e]) continue;
                    MedialEdge edge = edges[e];
                    if (!vAlive[edge.A] || !vAlive[edge.B]) continue;
                    if (Math.Max(nodes[edge.A].Radius, nodes[edge.B].Radius) > 0.0)
                        snapECount++;
                }

                int totalItems = snapVCount + snapECount;
                if (totalItems == 0)
                    return;

                var vSnapId = new int[snapVCount];
                var vSnapX = new double[snapVCount];
                var vSnapY = new double[snapVCount];
                var vSnapZ = new double[snapVCount];
                var vSnapR = new double[snapVCount];

                var eSnapId = new int[snapECount];
                var eSnapA = new int[snapECount];
                var eSnapB = new int[snapECount];
                var eSnapMinX = new double[snapECount];
                var eSnapMinY = new double[snapECount];
                var eSnapMinZ = new double[snapECount];
                var eSnapMaxX = new double[snapECount];
                var eSnapMaxY = new double[snapECount];
                var eSnapMaxZ = new double[snapECount];
                var eSnapMaxR = new double[snapECount];

                var itemMinX = new double[totalItems];
                var itemMinY = new double[totalItems];
                var itemMinZ = new double[totalItems];
                var itemMaxX = new double[totalItems];
                var itemMaxY = new double[totalItems];
                var itemMaxZ = new double[totalItems];
                var itemMaxR = new double[totalItems];
                var itemCenX = new double[totalItems];
                var itemCenY = new double[totalItems];
                var itemCenZ = new double[totalItems];

                int vi = 0;
                for (int v = 0; v < nV; ++v) {
                    if (!vAlive[v] || nodes[v].Radius <= 0.0) continue;
                    Vector3d c = nodes[v].Center;
                    double r = nodes[v].Radius;
                    double pad = (1.0 + leafEta) * r + 1e-12;
                    vSnapId[vi] = v;
                    vSnapX[vi] = c.x; vSnapY[vi] = c.y; vSnapZ[vi] = c.z; vSnapR[vi] = r;
                    itemMinX[vi] = c.x - pad; itemMaxX[vi] = c.x + pad;
                    itemMinY[vi] = c.y - pad; itemMaxY[vi] = c.y + pad;
                    itemMinZ[vi] = c.z - pad; itemMaxZ[vi] = c.z + pad;
                    itemMaxR[vi] = r;
                    itemCenX[vi] = c.x; itemCenY[vi] = c.y; itemCenZ[vi] = c.z;
                    vi++;
                }

                int ei = 0;
                for (int e = 0; e < nE; ++e) {
                    if (!eAlive[e]) continue;
                    MedialEdge edge = edges[e];
                    if (!vAlive[edge.A] || !vAlive[edge.B]) continue;
                    double ra = nodes[edge.A].Radius, rb = nodes[edge.B].Radius;
                    double maxR = Math.Max(ra, rb);
                    if (maxR <= 0.0) continue;
                    Vector3d ca = nodes[edge.A].Center, cb = nodes[edge.B].Center;
                    double minX = Math.Min(ca.x, cb.x), maxX = Math.Max(ca.x, cb.x);
                    double minY = Math.Min(ca.y, cb.y), maxY = Math.Max(ca.y, cb.y);
                    double minZ = Math.Min(ca.z, cb.z), maxZ = Math.Max(ca.z, cb.z);
                    double pad = (1.0 + leafEta) * maxR + 1e-12;
                    eSnapId[ei] = e;
                    eSnapA[ei] = edge.A;
                    eSnapB[ei] = edge.B;
                    eSnapMinX[ei] = minX; eSnapMaxX[ei] = maxX;
                    eSnapMinY[ei] = minY; eSnapMaxY[ei] = maxY;
                    eSnapMinZ[ei] = minZ; eSnapMaxZ[ei] = maxZ;
                    eSnapMaxR[ei] = maxR;
                    int k = snapVCount + ei;
                    itemMinX[k] = minX - pad; itemMaxX[k] = maxX + pad;
                    itemMinY[k] = minY - pad; itemMaxY[k] = maxY + pad;
                    itemMinZ[k] = minZ - pad; itemMaxZ[k] = maxZ + pad;
                    itemMaxR[k] = maxR;
                    itemCenX[k] = 0.5 * (ca.x + cb.x);
                    itemCenY[k] = 0.5 * (ca.y + cb.y);
                    itemCenZ[k] = 0.5 * (ca.z + cb.z);
                    ei++;
                }

                var order = new int[totalItems];
                for (int k = 0; k < totalItems; ++k) order[k] = k;
                var sortKeys = new double[totalItems];

                int maxBvhNodes = 2 * totalItems + 4;
                var nMinX = new double[maxBvhNodes];
                var nMinY = new double[maxBvhNodes];
                var nMinZ = new double[maxBvhNodes];
                var nMaxX = new double[maxBvhNodes];
                var nMaxY = new double[maxBvhNodes];
                var nMaxZ = new double[maxBvhNodes];
                var nMaxR = new double[maxBvhNodes];
                var nLeft = new int[maxBvhNodes];
                var nRight = new int[maxBvhNodes];
                var nCount = new int[maxBvhNodes];
                int bvhNodeCount = 0;

                int BuildBvh(int start, int count)
                {
                    int nodeId = bvhNodeCount++;
                    double bMinX = double.PositiveInfinity, bMinY = double.PositiveInfinity, bMinZ = double.PositiveInfinity;
                    double bMaxX = double.NegativeInfinity, bMaxY = double.NegativeInfinity, bMaxZ = double.NegativeInfinity;
                    double cMinX = double.PositiveInfinity, cMinY = double.PositiveInfinity, cMinZ = double.PositiveInfinity;
                    double cMaxX = double.NegativeInfinity, cMaxY = double.NegativeInfinity, cMaxZ = double.NegativeInfinity;
                    double bMaxR = 0.0;

                    int end = start + count;
                    for (int idx = start; idx < end; ++idx) {
                        int k = order[idx];
                        if (itemMinX[k] < bMinX) bMinX = itemMinX[k];
                        if (itemMinY[k] < bMinY) bMinY = itemMinY[k];
                        if (itemMinZ[k] < bMinZ) bMinZ = itemMinZ[k];
                        if (itemMaxX[k] > bMaxX) bMaxX = itemMaxX[k];
                        if (itemMaxY[k] > bMaxY) bMaxY = itemMaxY[k];
                        if (itemMaxZ[k] > bMaxZ) bMaxZ = itemMaxZ[k];
                        if (itemMaxR[k] > bMaxR) bMaxR = itemMaxR[k];
                        if (itemCenX[k] < cMinX) cMinX = itemCenX[k];
                        if (itemCenY[k] < cMinY) cMinY = itemCenY[k];
                        if (itemCenZ[k] < cMinZ) cMinZ = itemCenZ[k];
                        if (itemCenX[k] > cMaxX) cMaxX = itemCenX[k];
                        if (itemCenY[k] > cMaxY) cMaxY = itemCenY[k];
                        if (itemCenZ[k] > cMaxZ) cMaxZ = itemCenZ[k];
                    }
                    nMinX[nodeId] = bMinX; nMinY[nodeId] = bMinY; nMinZ[nodeId] = bMinZ;
                    nMaxX[nodeId] = bMaxX; nMaxY[nodeId] = bMaxY; nMaxZ[nodeId] = bMaxZ;
                    nMaxR[nodeId] = bMaxR;

                    if (count <= 16) {
                        nLeft[nodeId] = start;
                        nCount[nodeId] = count;
                        return nodeId;
                    }

                    double spanX = cMaxX - cMinX, spanY = cMaxY - cMinY, spanZ = cMaxZ - cMinZ;
                    double maxSpan = Math.Max(spanX, Math.Max(spanY, spanZ));
                    if (maxSpan > 1e-15) {
                        double[] cen = spanX >= spanY && spanX >= spanZ ? itemCenX
                                     : (spanY >= spanZ ? itemCenY : itemCenZ);
                        for (int idx = start; idx < end; ++idx)
                            sortKeys[idx] = cen[order[idx]];
                        Array.Sort(sortKeys, order, start, count);
                    }

                    int mid = count / 2;
                    nCount[nodeId] = 0;
                    nLeft[nodeId] = BuildBvh(start, mid);
                    nRight[nodeId] = BuildBvh(start + mid, count - mid);
                    return nodeId;
                }

                int rootNode = BuildBvh(0, totalItems);
                var bvhStack = new int[128];

                bool FindWitnessForBall(int b, int excludeU, int preferNotV, out double bestRatio, out int witA, out int witB)
                {
                    bestRatio = double.PositiveInfinity;
                    witA = -1;
                    witB = -1;

                    Vector3d cB = nodes[b].Center;
                    double rB = nodes[b].Radius;
                    int bestTouch = int.MaxValue;
                    double bestRefR = 0.0;
                    int bestK = int.MaxValue;

                    int sp = 0;
                    bvhStack[sp++] = rootNode;
                    while (sp > 0) {
                        int bNode = bvhStack[--sp];
                        if (rB > (1.0 + leafEta) * nMaxR[bNode] + 1e-12)
                            continue;
                        if (cB.x < nMinX[bNode] || cB.x > nMaxX[bNode] ||
                            cB.y < nMinY[bNode] || cB.y > nMaxY[bNode] ||
                            cB.z < nMinZ[bNode] || cB.z > nMaxZ[bNode])
                            continue;

                        int cnt = nCount[bNode];
                        if (cnt > 0) {
                            int s = nLeft[bNode];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int k = order[idx];
                                if (k < snapVCount) {
                                    int v = vSnapId[k];
                                    if (!vAlive[v] || v == b || v == excludeU) continue;
                                    double rV = vSnapR[k];
                                    double bound = (1.0 + leafEta) * rV - rB + 1e-12;
                                    if (bound < 0.0) continue;
                                    double dx = Math.Abs(cB.x - vSnapX[k]); if (dx > bound) continue;
                                    double dy = Math.Abs(cB.y - vSnapY[k]); if (dy > bound) continue;
                                    double dz = Math.Abs(cB.z - vSnapZ[k]); if (dz > bound) continue;

                                    double dist = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                                    double ex = Math.Max(0.0, dist + rB - rV);
                                    if (ex <= leafEta * rV) {
                                        double ratio = ex / rV;
                                        int touch = (v == preferNotV) ? 1 : 0;
                                        bool better = touch < bestTouch
                                            || (touch == bestTouch && (ratio < bestRatio
                                                || (ratio == bestRatio && (rV > bestRefR || (rV == bestRefR && k < bestK)))));
                                        if (better) {
                                            bestTouch = touch;
                                            bestRatio = ratio;
                                            bestRefR = rV;
                                            witA = v;
                                            witB = -1;
                                            bestK = k;
                                        }
                                    }
                                } else {
                                    int ek = k - snapVCount;
                                    int wid = eSnapId[ek];
                                    if (!eAlive[wid]) continue;
                                    int ea = eSnapA[ek], eb = eSnapB[ek];
                                    if (!vAlive[ea] || !vAlive[eb] || ea == b || eb == b || ea == excludeU || eb == excludeU) continue;
                                    double bound = (1.0 + leafEta) * eSnapMaxR[ek] - rB + 1e-12;
                                    if (bound < 0.0) continue;
                                    if (cB.x < eSnapMinX[ek] - bound || cB.x > eSnapMaxX[ek] + bound ||
                                        cB.y < eSnapMinY[ek] - bound || cB.y > eSnapMaxY[ek] + bound ||
                                        cB.z < eSnapMinZ[ek] - bound || cB.z > eSnapMaxZ[ek] + bound)
                                        continue;

                                    double exSeg = BallExcessOutsideSegment(
                                        cB, rB, nodes[ea].Center, nodes[ea].Radius, nodes[eb].Center, nodes[eb].Radius, out double segRefR);
                                    if (segRefR > 0.0 && exSeg <= leafEta * segRefR) {
                                        double ratio = exSeg / segRefR;
                                        int touch = (ea == preferNotV || eb == preferNotV) ? 1 : 0;
                                        bool better = touch < bestTouch
                                            || (touch == bestTouch && (ratio < bestRatio
                                                || (ratio == bestRatio && (segRefR > bestRefR || (segRefR == bestRefR && k < bestK)))));
                                        if (better) {
                                            bestTouch = touch;
                                            bestRatio = ratio;
                                            bestRefR = segRefR;
                                            witA = ea;
                                            witB = eb;
                                            bestK = k;
                                        }
                                    }
                                }
                            }
                        } else {
                            bvhStack[sp++] = nLeft[bNode];
                            bvhStack[sp++] = nRight[bNode];
                        }
                    }

                    return witA >= 0;
                }

                bool CanCollapseLeaf(int u, out int eid, out int p, out double uRatio, out int uWitA, out int uWitB)
                {
                    eid = -1; p = -1; uRatio = 0.0; uWitA = -1; uWitB = -1;
                    if (!vAlive[u] || vFaces[u].Count != 0 || vEdges[u].Count != 1)
                        return false;
                    eid = FirstElement(vEdges[u]);
                    if (!eAlive[eid]) return false;
                    p = edges[eid].A == u ? edges[eid].B : edges[eid].A;
                    if (!vAlive[p]) return false;

                    if (!FindWitnessForBall(u, excludeU: u, preferNotV: p, out uRatio, out uWitA, out uWitB))
                        return false;

                    var cList = carried[u];
                    if (cList != null && cList.Count > 0) {
                        rehomeBuf.Clear();
                        seenCarried.Clear();
                        for (int i = 0; i < cList.Count; ++i) {
                            int b = cList[i];
                            if ((ballWitA[b] != u && ballWitB[b] != u) || !seenCarried.Add(b))
                                continue;
                            if (!FindWitnessForBall(b, excludeU: u, preferNotV: p, out _, out int nbA, out int nbB))
                                return false;
                            rehomeBuf.Add((b, nbA, nbB));
                        }
                    }

                    return true;
                }

                var pq = new PriorityQueue<(int U, int Stamp), (double Ratio, int U)>();

                void TryEnqueueLeaf(int u)
                {
                    if (!vAlive[u] || vFaces[u].Count != 0 || vEdges[u].Count != 1)
                        return;
                    int eid = FirstElement(vEdges[u]);
                    if (!eAlive[eid]) return;
                    int p = edges[eid].A == u ? edges[eid].B : edges[eid].A;
                    if (!vAlive[p]) return;
                    if (FindWitnessForBall(u, excludeU: u, preferNotV: p, out double uRatio, out _, out _))
                        pq.Enqueue((u, ++vStamp[u]), (uRatio, u));
                }

                for (int v = 0; v < nV; ++v)
                    TryEnqueueLeaf(v);

                while (pq.TryDequeue(out var item, out _)) {
                    int u = item.U;
                    if (!vAlive[u] || item.Stamp != vStamp[u])
                        continue;
                    rehomeBuf.Clear();
                    if (!CanCollapseLeaf(u, out int eid, out int p, out _, out int uWitA, out int uWitB))
                        continue;

                    CollapseType2Leaf(u, eid, p);
                    ballWitA[u] = uWitA;
                    ballWitB[u] = uWitB;
                    (carried[uWitA] ??= new List<int>()).Add(u);
                    if (uWitB >= 0)
                        (carried[uWitB] ??= new List<int>()).Add(u);

                    for (int i = 0; i < rehomeBuf.Count; ++i) {
                        var (b, nbA, nbB) = rehomeBuf[i];
                        ballWitA[b] = nbA;
                        ballWitB[b] = nbB;
                        (carried[nbA] ??= new List<int>()).Add(b);
                        if (nbB >= 0)
                            (carried[nbB] ??= new List<int>()).Add(b);
                    }
                    carried[u] = null;

                    TryEnqueueLeaf(p);
                }
            }

            // Phase 4: Contract surviving degree-2 globally swallowed (isSwallowed[v]) 1D bridges exposed by
            // Phase 2 peeling (isSwallowed already strictly includes all !HasInteriorCircumcenter / Radius <= 0 nodes).
            // Preconditions guarantee an exact 1D topological homeomorphism (Betti0/Betti1/Betti2 invariant):
            // v has 0 incident faces, exactly 2 alive 1D edges (a,v) and (v,b) with a != b, and a,b are not
            // already connected by an alive edge (so no 2-cycle is collapsed and Betti1 cannot change).
            void RunDeg2SliverBridgeContraction()
            {
                var q = new Queue<int>();
                var inQ = new bool[nV];
                for (int v = 0; v < nV; ++v) {
                    if (vAlive[v] && isSwallowed[v] && vFaces[v].Count == 0 && vEdges[v].Count == 2) {
                        q.Enqueue(v);
                        inQ[v] = true;
                    }
                }

                while (q.Count > 0) {
                    int v = q.Dequeue();
                    inQ[v] = false;
                    if (!vAlive[v] || !isSwallowed[v] || vFaces[v].Count != 0 || vEdges[v].Count != 2)
                        continue;
                    int e0 = -1, e1 = -1;
                    foreach (int eid in vEdges[v]) {
                        if (e0 < 0) e0 = eid;
                        else e1 = eid;
                    }
                    if (e0 < 0 || e1 < 0) continue;
                    int eKeep = Math.Min(e0, e1);
                    int eDrop = Math.Max(e0, e1);
                    if (!eAlive[eKeep] || !eAlive[eDrop] || eFaces[eKeep].Count != 0 || eFaces[eDrop].Count != 0)
                        continue;
                    int a = edges[eKeep].A == v ? edges[eKeep].B : edges[eKeep].A;
                    int b = edges[eDrop].A == v ? edges[eDrop].B : edges[eDrop].A;
                    if (a == v || b == v || a == b || !vAlive[a] || !vAlive[b])
                        continue;
                    bool alreadyConnected = false;
                    foreach (int ea in vEdges[a]) {
                        if (!eAlive[ea]) continue;
                        int other = edges[ea].A == a ? edges[ea].B : edges[ea].A;
                        if (other == b) {
                            alreadyConnected = true;
                            break;
                        }
                    }
                    if (alreadyConnected)
                        continue;

                    vAlive[v] = false;
                    eAlive[eDrop] = false;
                    vEdges[v].Clear();
                    vEdges[b].Remove(eDrop);
                    vEdges[b].Add(eKeep);
                    int lo = Math.Min(a, b), hi = Math.Max(a, b);
                    edges[eKeep] = new MedialEdge {
                        A = lo,
                        B = hi,
                        Length = nodes[lo].Center.Distance(nodes[hi].Center)
                    };
                    double halfVol = 0.5 * nodes[v].TetVolume;
                    double halfArea = 0.5 * nodes[v].FootprintArea;
                    nodes[a].TetVolume += halfVol;
                    nodes[b].TetVolume += halfVol;
                    nodes[a].FootprintArea += halfArea;
                    nodes[b].FootprintArea += halfArea;
                    nodes[a].CircumradiusF = Math.Max(nodes[a].CircumradiusF, nodes[v].CircumradiusF);
                    nodes[b].CircumradiusF = Math.Max(nodes[b].CircumradiusF, nodes[v].CircumradiusF);
                    nodes[a].SeparationAngle = Math.Max(nodes[a].SeparationAngle, nodes[v].SeparationAngle);
                    nodes[b].SeparationAngle = Math.Max(nodes[b].SeparationAngle, nodes[v].SeparationAngle);

                    if (vAlive[a] && isSwallowed[a] && vFaces[a].Count == 0 && vEdges[a].Count == 2 && !inQ[a]) {
                        q.Enqueue(a);
                        inQ[a] = true;
                    }
                    if (vAlive[b] && isSwallowed[b] && vFaces[b].Count == 0 && vEdges[b].Count == 2 && !inQ[b]) {
                        q.Enqueue(b);
                        inQ[b] = true;
                    }
                }
            }

            RunSwallowedCollapse();
            RunAtomicNarrowRibbonCollapse();
            RunGlobalEnclosedLeafCollapse();
            RunDeg2SliverBridgeContraction();

            // Compact surviving vertices, edges, and faces cleanly into outNodes, outEdges, outFaces.
            var nodeItems = new List<(int OldId, MedialNode Node)>();
            for (int i = 0; i < nV; ++i)
                if (vAlive[i]) nodeItems.Add((i, nodes[i]));
            if (canonicalSort) {
                nodeItems.Sort((x, y) => {
                    int c = CompareVecLex(x.Node.Center, y.Node.Center);
                    return c != 0 ? c : x.OldId.CompareTo(y.OldId);
                });
            }

            outNodes = new List<MedialNode>(nodeItems.Count);
            int[] oldToNewV = new int[nV];
            Array.Fill(oldToNewV, -1);
            for (int i = 0; i < nodeItems.Count; ++i) {
                oldToNewV[nodeItems[i].OldId] = i;
                MedialNode nd = nodeItems[i].Node;
                nd.Id = i;
                outNodes.Add(nd);
            }

            var edgeItems = new List<(int OldEid, int A, int B)>();
            var seenEdges = new HashSet<(int, int)>();
            for (int eid = 0; eid < nE; ++eid) {
                if (!eAlive[eid]) continue;
                int na = oldToNewV[edges[eid].A], nb = oldToNewV[edges[eid].B];
                if (na < 0 || nb < 0 || na == nb) continue;
                int lo = Math.Min(na, nb), hi = Math.Max(na, nb);
                if (seenEdges.Add((lo, hi)))
                    edgeItems.Add((eid, lo, hi));
            }
            if (canonicalSort)
                edgeItems.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));

            outEdges = new List<MedialEdge>(edgeItems.Count);
            var pairToNewEid = new Dictionary<(int, int), int>(edgeItems.Count);
            for (int i = 0; i < edgeItems.Count; ++i) {
                var (_, a, b) = edgeItems[i];
                pairToNewEid[(a, b)] = i;
                outEdges.Add(new MedialEdge {
                    A = a,
                    B = b,
                    Length = outNodes[a].Center.Distance(outNodes[b].Center)
                });
            }

            outFaces = new List<MedialFace>();
            for (int fid = 0; fid < nF; ++fid) {
                if (!fAlive[fid]) continue;
                var fvOld = faceVerts[fid];
                var nVerts = new List<int>(fvOld.Count);
                foreach (int ov in fvOld) {
                    int nv = oldToNewV[ov];
                    if (nv >= 0 && !nVerts.Contains(nv))
                        nVerts.Add(nv);
                }
                if (nVerts.Count < 3) continue;
                var nEdges = new List<int>(nVerts.Count);
                bool ok = true;
                for (int k = 0; k < nVerts.Count; ++k) {
                    int va = nVerts[k], vb = nVerts[(k + 1) % nVerts.Count];
                    if (!pairToNewEid.TryGetValue((Math.Min(va, vb), Math.Max(va, vb)), out int newEid)) {
                        ok = false;
                        break;
                    }
                    nEdges.Add(newEid);
                }
                if (ok) {
                    outFaces.Add(new MedialFace {
                        Id = outFaces.Count,
                        VertexIds = nVerts.ToArray(),
                        EdgeIds = nEdges.ToArray()
                    });
                }
            }
            if (canonicalSort) {
                outFaces.Sort((x, y) => {
                    int n = Math.Min(x.VertexIds.Length, y.VertexIds.Length);
                    for (int k = 0; k < n; ++k) {
                        int c = x.VertexIds[k].CompareTo(y.VertexIds[k]);
                        if (c != 0) return c;
                    }
                    return x.VertexIds.Length.CompareTo(y.VertexIds.Length);
                });
                for (int i = 0; i < outFaces.Count; ++i)
                    outFaces[i].Id = i;
            }
            collapseMs = sw.Elapsed.TotalMilliseconds;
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

            bool needsAdjacency = method == PruningMethod.LengthPrune0_5x
                || method == PruningMethod.LengthPrune1x
                || method == PruningMethod.LengthPrune1_5x
                || method == PruningMethod.LengthPrune2x
                || method == PruningMethod.LengthPrune2_5x
                || method == PruningMethod.LengthPrune3x
                || method == PruningMethod.LengthPrune3_5x
                || method == PruningMethod.LengthPrune4x
                || method == PruningMethod.LengthPrune4_5x
                || method == PruningMethod.LengthPrune5x
                || method == PruningMethod.LengthPrune6x
                || method == PruningMethod.LengthPrune8x
                || method == PruningMethod.CarriedFlowTet
                || method == PruningMethod.CarriedFlowExcl0_25x
                || method == PruningMethod.CarriedFlowExcl
                || method == PruningMethod.CarriedFlowExcl1x
                || method == PruningMethod.CarriedFlowExcl1_5x
                || method == PruningMethod.CarriedFlowExcl2x
                || method == PruningMethod.CarriedFlowExclLegacyLune
                || method == PruningMethod.CarriedFlowGuarded
                || method == PruningMethod.CarriedFlowGuarded1x;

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

                case PruningMethod.LengthPrune0_5x:
                case PruningMethod.LengthPrune1x:
                case PruningMethod.LengthPrune1_5x:
                case PruningMethod.LengthPrune2x:
                case PruningMethod.LengthPrune2_5x:
                case PruningMethod.LengthPrune3x:
                case PruningMethod.LengthPrune3_5x:
                case PruningMethod.LengthPrune4x:
                case PruningMethod.LengthPrune4_5x:
                case PruningMethod.LengthPrune5x:
                case PruningMethod.LengthPrune6x:
                case PruningMethod.LengthPrune8x: {
                    double mult = method == PruningMethod.LengthPrune0_5x ? 0.5
                        : method == PruningMethod.LengthPrune1x ? 1.0
                        : method == PruningMethod.LengthPrune1_5x ? 1.5
                        : method == PruningMethod.LengthPrune2x ? 2.0
                        : method == PruningMethod.LengthPrune2_5x ? 2.5
                        : method == PruningMethod.LengthPrune3x ? 3.0
                        : method == PruningMethod.LengthPrune3_5x ? 3.5
                        : method == PruningMethod.LengthPrune4x ? 4.0
                        : method == PruningMethod.LengthPrune4_5x ? 4.5
                        : method == PruningMethod.LengthPrune5x ? 5.0
                        : method == PruningMethod.LengthPrune6x ? 6.0 : 8.0;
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
                case PruningMethod.CarriedFlowExcl0_25x:
                case PruningMethod.CarriedFlowExcl:
                case PruningMethod.CarriedFlowExcl1x:
                case PruningMethod.CarriedFlowExcl1_5x:
                case PruningMethod.CarriedFlowExcl2x:
                case PruningMethod.CarriedFlowExclLegacyLune:
                case PruningMethod.CarriedFlowGuarded:
                case PruningMethod.CarriedFlowGuarded1x: {
                    bool useBallClip = (method != PruningMethod.CarriedFlowTet) && (Mutant != MutantMode.DisableBallClip);
                    bool useLegacy = method == PruningMethod.CarriedFlowExclLegacyLune;
                    bool isGuarded = method == PruningMethod.CarriedFlowGuarded || method == PruningMethod.CarriedFlowGuarded1x;
                    double mult = method == PruningMethod.CarriedFlowExcl0_25x ? 0.25
                        : (method == PruningMethod.CarriedFlowExcl || method == PruningMethod.CarriedFlowTet || method == PruningMethod.CarriedFlowExclLegacyLune || method == PruningMethod.CarriedFlowGuarded) ? 0.5
                        : (method == PruningMethod.CarriedFlowExcl1x || method == PruningMethod.CarriedFlowGuarded1x) ? 1.0
                        : method == PruningMethod.CarriedFlowExcl1_5x ? 1.5 : 2.0;
                    double tauDepth = (Mutant == MutantMode.DeskNoteThresholdDelta && (method == PruningMethod.CarriedFlowExcl || method == PruningMethod.CarriedFlowGuarded))
                        ? deltaNorm : mult * deltaNorm;
                    double maxCovDrop = (isGuarded && Mutant != MutantMode.DisableCoverageFloorGuard) ? 0.05 : -1.0;
                    double maxGapReach = (isGuarded && Mutant != MutantMode.DisableCoverageFloorGuard) ? 1.5 * deltaNorm : -1.0;
                    Prune2ComplexByCarriedFlow(ext.Nodes, ext.Edges, ext.Faces, vAlive, eAlive, fAlive, vEdges, vFaces, eFaces,
                        tauDepth, useBallClip, accumulate: Mutant != MutantMode.DisableKirchhoffAccumulation,
                        disableCycleGuard: Mutant == MutantMode.DisableCycleGuard, useLegacyLune: useLegacy,
                        maxCovDrop: maxCovDrop, samplePosNorm: ext.SamplePositionsNorm, sampleAreasNorm: ext.SampleAreasNorm, deltaNorm: deltaNorm,
                        maxGapReach: maxGapReach);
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
            m.SmallSheets = topo.SmallSheets;
            m.LargeSheets = topo.LargeSheets;
            m.CurveBranches = topo.CurveBranches;
            m.RimChords = topo.RimChords;
            m.Branches = topo.SheetCount + (topo.CurveBranches - topo.RimChords);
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

        static double DistPointSegment(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double len2 = ab.LengthSquared;
            if (len2 <= 1e-30)
                return (p - a).Length;
            double t = Math.Max(0.0, Math.Min(1.0, (p - a).Dot(ab) / len2));
            return (p - (a + t * ab)).Length;
        }

        static void Prune2ComplexByCarriedFlow(
            List<MedialNode> nodes, List<MedialEdge> edges, List<MedialFace> faces,
            bool[] vAlive, bool[] eAlive, bool[] fAlive,
            HashSet<int>[] vEdges, HashSet<int>[] vFaces, HashSet<int>[] eFaces,
            double tauDepth, bool useBallClip, bool accumulate, bool disableCycleGuard = false, bool useLegacyLune = false,
            double maxCovDrop = -1.0, Vector3d[] samplePosNorm = null, double[] sampleAreasNorm = null, double deltaNorm = 0.0,
            double maxGapReach = -1.0)
        {
            int nV = nodes.Count;
            int nE = edges.Count;
            double[] qTet = new double[nV];
            double[] qBall = new double[nV];
            double[] aAcc = new double[nV];
            double[] reach = new double[nV];
            for (int i = 0; i < nV; ++i) {
                qTet[i] = nodes[i].TetVolume;
                aAcc[i] = nodes[i].FootprintArea;
                reach[i] = nodes[i].Radius;
            }

            // Optional incremental shadow-coverage-floor guard (2^k bit-identical and deterministic)
            // paired with monotone ball-containment Hausdorff gap bound (normalized by diag).
            bool useCovGuard = maxCovDrop >= 0.0 && samplePosNorm != null && sampleAreasNorm != null && samplePosNorm.Length > 0 && nV > 0;
            bool useGapGuard = maxGapReach >= 0.0 && nV > 0;
            int[][] ballSites = null;
            int[] shadowCover = null;
            bool[] vShadowRemoved = null;
            double[] sArea = null;
            double maxAllowedLoss = 0.0;
            double shadowLoss = 0.0;

            if (useCovGuard) {
                int step = Math.Max(1, samplePosNorm.Length / 600);
                int sCount = (samplePosNorm.Length + step - 1) / step;
                var sPosX = new double[sCount];
                var sPosY = new double[sCount];
                var sPosZ = new double[sCount];
                sArea = new double[sCount];
                var sOrder = new int[sCount];
                int si = 0;
                for (int i = 0; i < samplePosNorm.Length; i += step) {
                    Vector3d sp = samplePosNorm[i];
                    sPosX[si] = sp.x;
                    sPosY[si] = sp.y;
                    sPosZ[si] = sp.z;
                    sArea[si] = sampleAreasNorm[i];
                    sOrder[si] = si;
                    si++;
                }
                Array.Sort(sOrder, (a, b) => {
                    int c = sPosX[a].CompareTo(sPosX[b]);
                    return c != 0 ? c : a.CompareTo(b);
                });
                var sortedX = new double[sCount];
                for (int m = 0; m < sCount; ++m)
                    sortedX[m] = sPosX[sOrder[m]];

                ballSites = new int[nV][];
                shadowCover = new int[sCount];
                vShadowRemoved = new bool[nV];
                var hits = new List<int>(64);

                for (int u = 0; u < nV; ++u) {
                    Vector3d cu = nodes[u].Center;
                    double ux = cu.x, uy = cu.y, uz = cu.z;
                    double rd = nodes[u].Radius + deltaNorm + 1e-9;
                    double rdSq = rd * rd;
                    double xMin = ux - rd;
                    double xMax = ux + rd;

                    int lo = 0, hi = sCount;
                    while (lo < hi) {
                        int mid = lo + ((hi - lo) >> 1);
                        if (sortedX[mid] < xMin) lo = mid + 1;
                        else hi = mid;
                    }

                    hits.Clear();
                    for (int m = lo; m < sCount; ++m) {
                        if (sortedX[m] > xMax) break;
                        int k = sOrder[m];
                        double dy = uy - sPosY[k];
                        if (dy > rd || dy < -rd) continue;
                        double dz = uz - sPosZ[k];
                        if (dz > rd || dz < -rd) continue;
                        double dx = ux - sPosX[k];
                        if (dx * dx + dy * dy + dz * dz <= rdSq) {
                            hits.Add(k);
                            shadowCover[k]++;
                        }
                    }
                    if (hits.Count > 1) hits.Sort();
                    ballSites[u] = hits.Count == 0 ? Array.Empty<int>() : hits.ToArray();
                }

                double initCoveredArea = 0.0;
                for (int k = 0; k < sCount; ++k) {
                    if (shadowCover[k] > 0)
                        initCoveredArea += sArea[k];
                }
                if (!(initCoveredArea > 0.0))
                    useCovGuard = false;
                else
                    maxAllowedLoss = maxCovDrop * initCoveredArea;
            }

            bool TryShadowRemoveOne(int u)
            {
                if (!useCovGuard || vShadowRemoved[u])
                    return true;
                int[] sites = ballSites[u];
                double deltaLoss = 0.0;
                for (int k = 0; k < sites.Length; ++k) {
                    int s = sites[k];
                    if (shadowCover[s] == 1)
                        deltaLoss += sArea[s];
                }
                if (shadowLoss + deltaLoss > maxAllowedLoss)
                    return false;
                vShadowRemoved[u] = true;
                for (int k = 0; k < sites.Length; ++k)
                    shadowCover[sites[k]]--;
                shadowLoss += deltaLoss;
                return true;
            }

            bool TryShadowRemoveSet(int u0, int u1, int u2, int count)
            {
                if (!useCovGuard || count == 0)
                    return true;
                if (count == 1)
                    return TryShadowRemoveOne(u0);
                // Sort up to 3 unique vertex IDs for canonical addition order.
                if (count == 2 && u0 > u1) (u0, u1) = (u1, u0);
                else if (count == 3) {
                    if (u0 > u1) (u0, u1) = (u1, u0);
                    if (u1 > u2) (u1, u2) = (u2, u1);
                    if (u0 > u1) (u0, u1) = (u1, u0);
                }
                double deltaLoss = 0.0;
                for (int idx = 0; idx < count; ++idx) {
                    int u = idx == 0 ? u0 : (idx == 1 ? u1 : u2);
                    if (vShadowRemoved[u]) continue;
                    int[] sites = ballSites[u];
                    for (int k = 0; k < sites.Length; ++k) {
                        int s = sites[k];
                        if (--shadowCover[s] == 0)
                            deltaLoss += sArea[s];
                    }
                }
                if (shadowLoss + deltaLoss > maxAllowedLoss) {
                    for (int idx = 0; idx < count; ++idx) {
                        int u = idx == 0 ? u0 : (idx == 1 ? u1 : u2);
                        if (vShadowRemoved[u]) continue;
                        int[] sites = ballSites[u];
                        for (int k = 0; k < sites.Length; ++k)
                            shadowCover[sites[k]]++;
                    }
                    return false;
                }
                for (int idx = 0; idx < count; ++idx) {
                    int u = idx == 0 ? u0 : (idx == 1 ? u1 : u2);
                    vShadowRemoved[u] = true;
                }
                shadowLoss += deltaLoss;
                return true;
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
                        double lune = useLegacyLune
                            ? SphereLuneVolumeLegacy(nodes[u].Center, rU, nodes[p].Center, rP)
                            : SphereLuneVolumeStable(nodes[u].Center, rU, nodes[p].Center, rP);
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

            double VertexMinDepthOnFace(int x, int excludeEid, MedialFace f)
            {
                double minD = double.PositiveInfinity;
                bool foundOnFace = false;
                foreach (int eOther in f.EdgeIds) {
                    if (eOther == excludeEid || !eAlive[eOther]) continue;
                    MedialEdge eo = edges[eOther];
                    if (eo.A == x || eo.B == x) {
                        foundOnFace = true;
                        int nb = eo.A == x ? eo.B : eo.A;
                        double d = VertexDepthAgainst(x, nb, allowBallClip: true, blockCosphericalTwin: true, allowZeroAreaLeaf: false, out _);
                        if (d < minD) minD = d;
                    }
                }
                if (!foundOnFace) {
                    foreach (int eOther in vEdges[x]) {
                        if (eOther == excludeEid || !eAlive[eOther]) continue;
                        MedialEdge eo = edges[eOther];
                        int nb = eo.A == x ? eo.B : eo.A;
                        double d = VertexDepthAgainst(x, nb, allowBallClip: true, blockCosphericalTwin: true, allowZeroAreaLeaf: false, out _);
                        if (d < minD) minD = d;
                    }
                }
                return double.IsPositiveInfinity(minD)
                    ? VertexDepthAgainst(x, x, allowBallClip: false, blockCosphericalTwin: false, allowZeroAreaLeaf: false, out _)
                    : minD;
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
                    double d = VertexMinDepthOnFace(x, eid, f);
                    if (d > exposedMax) exposedMax = d;
                }
                if (anyExposed)
                    return exposedMax;
                MedialEdge e = edges[eid];
                return Math.Max(
                    VertexMinDepthOnFace(e.A, eid, f),
                    VertexMinDepthOnFace(e.B, eid, f));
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

                    double candReachP = 0.0;
                    if (useGapGuard) {
                        double stepLen = (nodes[u].Center - nodes[p].Center).Length;
                        candReachP = Math.Max(reach[p], stepLen + reach[u]);
                        if (candReachP - nodes[p].Radius > maxGapReach)
                            continue;
                    }

                    if (!TryShadowRemoveOne(u))
                        continue;

                    vAlive[u] = false;
                    eAlive[eid] = false;
                    vEdges[u].Remove(eid);
                    vEdges[p].Remove(eid);

                    if (useGapGuard)
                        reach[p] = candReachP;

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

                    // Precompute gap-guard containment checks BEFORE TryShadowRemoveSet mutates shadowCover.
                    int gapKeepV = -1;
                    double gapKeepReach = 0.0;
                    int gapExpAnchor0 = -1, gapExpAnchor1 = -1, gapExpAnchor2 = -1;
                    double gapExpReach0 = 0.0, gapExpReach1 = 0.0, gapExpReach2 = 0.0;
                    int oppV = -1;
                    double oppCandReach = 0.0;

                    if (useGapGuard) {
                        int fv0 = -1, fv1 = -1, fv2 = -1, fvCnt = 0;
                        foreach (int x in f.VertexIds) {
                            if (fvCnt == 0) { fv0 = x; fvCnt = 1; }
                            else if (fvCnt == 1 && x != fv0) { fv1 = x; fvCnt = 2; }
                            else if (fvCnt == 2 && x != fv0 && x != fv1) { fv2 = x; fvCnt = 3; }
                        }

                        static int CompareGeomTie(List<MedialNode> ns, int va, int vb) {
                            Vector3d ca = ns[va].Center, cb = ns[vb].Center;
                            int cx = ca.x.CompareTo(cb.x);
                            if (cx != 0) return cx;
                            int cy = ca.y.CompareTo(cb.y);
                            if (cy != 0) return cy;
                            int cz = ca.z.CompareTo(cb.z);
                            if (cz != 0) return cz;
                            return va.CompareTo(vb);
                        }

                        oppV = (fvCnt >= 1 && fv0 != e.A && fv0 != e.B) ? fv0 :
                               (fvCnt >= 2 && fv1 != e.A && fv1 != e.B) ? fv1 :
                               (fvCnt >= 3 && fv2 != e.A && fv2 != e.B) ? fv2 : -1;

                        bool hasExposed = (fvCnt >= 1 && vFaces[fv0].Count == 1) || (fvCnt >= 2 && vFaces[fv1].Count == 1) || (fvCnt >= 3 && vFaces[fv2].Count == 1);
                        if (hasExposed) {
                            bool hasSurvFaceV = (fvCnt >= 1 && vFaces[fv0].Count > 1) || (fvCnt >= 2 && vFaces[fv1].Count > 1) || (fvCnt >= 3 && vFaces[fv2].Count > 1);
                            if (!hasSurvFaceV) {
                                int bestKeep = -1;
                                for (int k = 0; k < fvCnt; ++k) {
                                    int vk = (k == 0) ? fv0 : (k == 1 ? fv1 : fv2);
                                    if (bestKeep < 0) { bestKeep = vk; continue; }
                                    bool kHasSpine = vEdges[vk].Count > 2;
                                    bool bHasSpine = vEdges[bestKeep].Count > 2;
                                    if (kHasSpine != bHasSpine) {
                                        if (kHasSpine) bestKeep = vk;
                                    } else if (nodes[vk].Radius != nodes[bestKeep].Radius) {
                                        if (nodes[vk].Radius > nodes[bestKeep].Radius) bestKeep = vk;
                                    } else if (CompareGeomTie(nodes, vk, bestKeep) < 0) {
                                        bestKeep = vk;
                                    }
                                }
                                if (bestKeep >= 0) {
                                    gapKeepV = bestKeep;
                                    gapKeepReach = reach[bestKeep];
                                    bool rejectIso = false;
                                    for (int k = 0; k < fvCnt; ++k) {
                                        int vk = (k == 0) ? fv0 : (k == 1 ? fv1 : fv2);
                                        if (vk == bestKeep) continue;
                                        double cand = Math.Max(gapKeepReach, (nodes[vk].Center - nodes[bestKeep].Center).Length + reach[vk]);
                                        if (cand - nodes[bestKeep].Radius > maxGapReach) { rejectIso = true; break; }
                                        // Also ensure any leaf edge left after removing eid is itself collapsible in Kind == 0.
                                        if ((vk == e.A || vk == e.B) && vEdges[vk].Count == 2) {
                                            int remE = -1;
                                            foreach (int e2 in vEdges[vk])
                                                if (e2 != eid) { remE = e2; break; }
                                            if (remE >= 0) {
                                                int remV = (edges[remE].A == vk) ? edges[remE].B : edges[remE].A;
                                                double leafCand = Math.Max(reach[remV], (nodes[vk].Center - nodes[remV].Center).Length + reach[vk]);
                                                if (leafCand - nodes[remV].Radius > maxGapReach) { rejectIso = true; break; }
                                            }
                                        }
                                        gapKeepReach = cand;
                                    }
                                    if (rejectIso)
                                        continue;
                                }
                            } else {
                                bool rejectExp = false;
                                for (int k = 0; k < fvCnt; ++k) {
                                    int vk = (k == 0) ? fv0 : (k == 1 ? fv1 : fv2);
                                    if (vFaces[vk].Count != 1) continue;

                                    // If vk is oppV with only 2 edges, removing eid leaves a degree-2 1D handle loop.
                                    if (vk == oppV && vEdges[vk].Count == 2) {
                                        rejectExp = true;
                                        break;
                                    }

                                    // If vk loses its last face and has degree 2 (eid + one remaining edge),
                                    // Kind == 0 can ONLY collapse vk into that exact remaining neighbor remV.
                                    if ((vk == e.A || vk == e.B) && vEdges[vk].Count == 2) {
                                        int remE = -1;
                                        foreach (int e2 in vEdges[vk])
                                            if (e2 != eid) { remE = e2; break; }
                                        if (remE < 0) { rejectExp = true; break; }
                                        int remV = (edges[remE].A == vk) ? edges[remE].B : edges[remE].A;
                                        double cand = Math.Max(reach[remV], (nodes[vk].Center - nodes[remV].Center).Length + reach[vk]);
                                        if (cand - nodes[remV].Radius > maxGapReach) { rejectExp = true; break; }
                                        if (gapExpAnchor0 < 0) { gapExpAnchor0 = remV; gapExpReach0 = cand; }
                                        else if (gapExpAnchor1 < 0) { gapExpAnchor1 = remV; gapExpReach1 = cand; }
                                        else { gapExpAnchor2 = remV; gapExpReach2 = cand; }
                                        continue;
                                    }

                                    int bestY = -1;
                                    double bestGap = double.PositiveInfinity, bestCand = 0.0;
                                    for (int j = 0; j < fvCnt; ++j) {
                                        int yj = (j == 0) ? fv0 : (j == 1 ? fv1 : fv2);
                                        if (yj == vk || vFaces[yj].Count <= 1) continue;
                                        double cand = Math.Max(reach[yj], (nodes[vk].Center - nodes[yj].Center).Length + reach[vk]);
                                        double gap = cand - nodes[yj].Radius;
                                        if (bestY < 0 || gap < bestGap || (gap == bestGap && CompareGeomTie(nodes, yj, bestY) < 0)) {
                                            bestGap = gap; bestCand = cand; bestY = yj;
                                        }
                                    }
                                    if (bestY < 0 || bestGap > maxGapReach) { rejectExp = true; break; }
                                    if (gapExpAnchor0 < 0) { gapExpAnchor0 = bestY; gapExpReach0 = bestCand; }
                                    else if (gapExpAnchor1 < 0) { gapExpAnchor1 = bestY; gapExpReach1 = bestCand; }
                                    else { gapExpAnchor2 = bestY; gapExpReach2 = bestCand; }
                                }
                                if (rejectExp)
                                    continue;
                            }
                        }

                        if (oppV >= 0 && vFaces[oppV].Count > 1) {
                            double hRetract = DistPointSegment(nodes[oppV].Center, nodes[e.A].Center, nodes[e.B].Center);
                            double rimReach = Math.Max(reach[e.A], reach[e.B]);
                            oppCandReach = Math.Max(reach[oppV], rimReach + hRetract);
                            if (oppCandReach - nodes[oppV].Radius > maxGapReach)
                                continue;
                        } else {
                            oppV = -1;
                        }
                    }

                    if (useCovGuard) {
                        int exp0 = -1, exp1 = -1, exp2 = -1, expCnt = 0;
                        foreach (int x in f.VertexIds) {
                            if (vFaces[x].Count == 1 && !vShadowRemoved[x]) {
                                if (expCnt == 0) { exp0 = x; expCnt = 1; }
                                else if (expCnt == 1 && x != exp0) { exp1 = x; expCnt = 2; }
                                else if (expCnt == 2 && x != exp0 && x != exp1) { exp2 = x; expCnt = 3; }
                            }
                        }
                        if (expCnt > 0 && !TryShadowRemoveSet(exp0, exp1, exp2, expCnt))
                            continue;
                    }

                    if (useGapGuard) {
                        if (gapKeepV >= 0) reach[gapKeepV] = Math.Max(reach[gapKeepV], gapKeepReach);
                        if (gapExpAnchor0 >= 0) reach[gapExpAnchor0] = Math.Max(reach[gapExpAnchor0], gapExpReach0);
                        if (gapExpAnchor1 >= 0) reach[gapExpAnchor1] = Math.Max(reach[gapExpAnchor1], gapExpReach1);
                        if (gapExpAnchor2 >= 0) reach[gapExpAnchor2] = Math.Max(reach[gapExpAnchor2], gapExpReach2);
                        if (oppV >= 0) reach[oppV] = Math.Max(reach[oppV], oppCandReach);
                    }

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

        internal readonly struct ComplexTopology
        {
            public readonly int Betti0;
            public readonly int Betti1;
            public readonly int Betti2;
            public readonly int Leaves;
            public readonly int Junctions;
            public readonly int SheetCount;
            public readonly int SmallSheets;
            public readonly int LargeSheets;
            public readonly int CurveBranches;
            public readonly int RimChords;

            public ComplexTopology(
                int b0, int b1, int b2,
                int leaves, int junctions,
                int sheetCount, int smallSheets, int largeSheets,
                int curveBranches, int rimChords)
            {
                Betti0 = b0;
                Betti1 = b1;
                Betti2 = b2;
                Leaves = leaves;
                Junctions = junctions;
                SheetCount = sheetCount;
                SmallSheets = smallSheets;
                LargeSheets = largeSheets;
                CurveBranches = curveBranches;
                RimChords = rimChords;
            }
        }

        internal static ComplexTopology Compute2ComplexTopology(List<MedialNode> normNodes, List<MedialEdge> edges, List<MedialFace> faces)
        {
            int nV = normNodes.Count;
            if (nV == 0)
                return new ComplexTopology(0, 0, 0, 0, 0, 0, 0, 0, 0, 0);

            int nE = edges.Count;
            int nF = faces.Count;

            // 1. Contract zero-radius / tight 0.05-cluster degenerate edges (if BaseCollapse was disabled) so branch counts stay clean.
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

            int[] sheetOfVertex = new int[qVCount];
            Array.Fill(sheetOfVertex, -1);
            var rootToSheetId = new Dictionary<int, int>();
            int sheetCount = 0;
            for (int qv = 0; qv < qVCount; ++qv) {
                if (!qVertHasFace[qv]) continue;
                int r = FindSheet(qv);
                if (!rootToSheetId.TryGetValue(r, out int sid))
                    rootToSheetId[r] = sid = sheetCount++;
                sheetOfVertex[qv] = sid;
            }
            int[] sheetFaceCount = new int[sheetCount];
            for (int fid = 0; fid < nF; ++fid) {
                int[] fVerts = faces[fid].VertexIds;
                if (fVerts.Length == 0) continue;
                int sid = sheetOfVertex[vToQ[fVerts[0]]];
                if (sid >= 0) sheetFaceCount[sid]++;
            }
            int smallSheets = 0, largeSheets = 0;
            for (int sid = 0; sid < sheetCount; ++sid) {
                if (sheetFaceCount[sid] < 3) smallSheets++;
                else largeSheets++;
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
            int rimChords = 0;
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
                    int edgesInPath = 1;
                    int prev = v, cur = nb;
                    bool closedSelf = false;
                    while (!qVertHasFace[cur] && curveAdj[cur] != null && curveAdj[cur].Count == 2) {
                        var adjCur = curveAdj[cur];
                        int nxt = adjCur[0] == prev ? adjCur[1] : adjCur[0];
                        var k2 = (Math.Min(cur, nxt), Math.Max(cur, nxt));
                        if (!visitedCurveEdges.Add(k2)) {
                            closedSelf = (nxt == v);
                            break;
                        }
                        edgesInPath++;
                        prev = cur;
                        cur = nxt;
                    }
                    if (!closedSelf && edgesInPath <= 2
                        && sheetOfVertex[v] >= 0 && sheetOfVertex[v] == sheetOfVertex[cur]) {
                        rimChords++;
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
            return new ComplexTopology(b0, Math.Max(0, b1), Math.Max(0, b2), leaves, junctions, sheetCount, smallSheets, largeSheets, curveBranches, rimChords);
        }

        internal static int[] XorSortedArrays(int[] a, int[] b)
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

        public static double SphereLuneVolume(Vector3d ca, double R, Vector3d cb, double r)
            => SphereLuneVolumeStable(ca, R, cb, r);

        public static double SphereLuneVolumeStable(Vector3d ca, double R, Vector3d cb, double r)
        {
            if (!(R > 0)) return 0.0;
            double vA = (4.0 / 3.0) * Math.PI * R * R * R;
            if (!(r > 0)) return vA;

            double d = ca.Distance(cb);
            double diffRr = R - r;
            if (d + diffRr <= 0.0) return 0.0;
            if (d >= R + r) return vA;
            if (d <= diffRr) {
                // B is strictly inside A: (4/3)*pi*(R^3 - r^3) factored against R ~ r cancellation.
                return (4.0 / 3.0) * Math.PI * diffRr * (R * R + R * r + r * r);
            }

            // Strictly positive cancellation-free algebraic factorization of Vol(B(ca,R) \ B(cb,r)):
            // eps = d + (R - r) > 0, s = R + r - d > 0.
            double eps = d + diffRr;
            double s = R + r - d;
            double num = Math.PI * eps * eps * (6.0 * d * s + 3.0 * s * s + 2.0 * d * eps);
            double res = num / (12.0 * d);
            return Math.Min(vA, Math.Max(0.0, res));
        }

        public static double SphereLuneVolumeLegacy(Vector3d ca, double R, Vector3d cb, double r)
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

        public readonly struct MedialDriftMetrics
        {
            public readonly double SymChamferOverDiag;
            public readonly double HausAToBOverDiag;
            public readonly double HausBToAOverDiag;
            public readonly double TwoSidedHausdorffOverDiag;

            public MedialDriftMetrics(double symChamfer, double hAB, double hBA, double twoSided)
            {
                SymChamferOverDiag = symChamfer;
                HausAToBOverDiag = hAB;
                HausBToAOverDiag = hBA;
                TwoSidedHausdorffOverDiag = twoSided;
            }
        }

        public static MedialDriftMetrics ComputeMedialDriftMetrics(
            IReadOnlyList<Vector3d> ptsA, IReadOnlyList<Vector3d> ptsB, double diag)
        {
            bool aEmpty = ptsA == null || ptsA.Count == 0;
            bool bEmpty = ptsB == null || ptsB.Count == 0;
            if (aEmpty && bEmpty)
                return new MedialDriftMetrics(0.0, 0.0, 0.0, 0.0);
            if (aEmpty || bEmpty || !(diag > 0))
                return new MedialDriftMetrics(1.0, 1.0, 1.0, 1.0);

            static (double Mean, double Max) OneWay(IReadOnlyList<Vector3d> src, IReadOnlyList<Vector3d> dst, double diagVal)
            {
                double nDiv = Math.Clamp(Math.Cbrt(dst.Count), 16.0, 48.0);
                double h = Math.Max(1e-9, diagVal / nDiv);
                double invH = 1.0 / h;
                bool useGrid = dst.Count > 128;
                if (useGrid) {
                    for (int j = 0; j < dst.Count; ++j) {
                        Vector3d c = dst[j];
                        if (Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z))) * invH > 1e7) {
                            useGrid = false;
                            break;
                        }
                    }
                }
                if (useGrid) {
                    for (int i = 0; i < src.Count; ++i) {
                        Vector3d p = src[i];
                        if (Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) * invH > 1e7) {
                            useGrid = false;
                            break;
                        }
                    }
                }

                Dictionary<(int, int, int), List<int>> grid = null;
                if (useGrid) {
                    grid = new Dictionary<(int, int, int), List<int>>(Math.Min(dst.Count, 4096));
                    for (int j = 0; j < dst.Count; ++j) {
                        Vector3d c = dst[j];
                        var key = ((int)Math.Floor(c.x * invH), (int)Math.Floor(c.y * invH), (int)Math.Floor(c.z * invH));
                        if (!grid.TryGetValue(key, out var list))
                            grid[key] = list = new List<int>(8);
                        list.Add(j);
                    }
                }

                const int maxShellR = 6;
                double sum = 0.0;
                double maxD = 0.0;
                for (int i = 0; i < src.Count; ++i) {
                    Vector3d p = src[i];
                    double minD2 = double.PositiveInfinity;
                    if (grid != null) {
                        int ix = (int)Math.Floor(p.x * invH);
                        int iy = (int)Math.Floor(p.y * invH);
                        int iz = (int)Math.Floor(p.z * invH);
                        bool coveredByShell = false;
                        for (int r = 0; r <= maxShellR; ++r) {
                            for (int dx = -r; dx <= r; ++dx) {
                                for (int dy = -r; dy <= r; ++dy) {
                                    for (int dz = -r; dz <= r; ++dz) {
                                        if (Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz))) != r)
                                            continue;
                                        if (!grid.TryGetValue((ix + dx, iy + dy, iz + dz), out var bucket))
                                            continue;
                                        for (int k = 0; k < bucket.Count; ++k) {
                                            double d2 = p.DistanceSquared(dst[bucket[k]]);
                                            if (d2 < minD2) minD2 = d2;
                                        }
                                    }
                                }
                            }
                            double safeBound = r == 0 ? 0.0 : r * h * (1.0 - 1e-12);
                            if (minD2 <= safeBound * safeBound) {
                                coveredByShell = true;
                                break;
                            }
                        }
                        if (!coveredByShell) {
                            for (int j = 0; j < dst.Count; ++j) {
                                double d2 = p.DistanceSquared(dst[j]);
                                if (d2 < minD2) minD2 = d2;
                            }
                        }
                    } else {
                        for (int j = 0; j < dst.Count; ++j) {
                            double d2 = p.DistanceSquared(dst[j]);
                            if (d2 < minD2) minD2 = d2;
                        }
                    }
                    double dist = Math.Sqrt(minD2);
                    sum += dist;
                    if (dist > maxD) maxD = dist;
                }
                return (sum / src.Count, maxD);
            }

            var (meanAB, maxAB) = OneWay(ptsA, ptsB, diag);
            var (meanBA, maxBA) = OneWay(ptsB, ptsA, diag);
            double symCh = 0.5 * (meanAB + meanBA) / diag;
            double hAB = maxAB / diag;
            double hBA = maxBA / diag;
            return new MedialDriftMetrics(symCh, hAB, hBA, Math.Max(hAB, hBA));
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

        internal static int CompareVecLex(Vector3d u, Vector3d v)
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

        internal static bool IsFinite(Vector3d v)
        {
            return !(double.IsNaN(v.x) || double.IsNaN(v.y) || double.IsNaN(v.z)
                  || double.IsInfinity(v.x) || double.IsInfinity(v.y) || double.IsInfinity(v.z));
        }

        static Vector3d ScaleVec(Vector3d v, int k)
        {
            return new Vector3d(Math.ScaleB(v.x, k), Math.ScaleB(v.y, k), Math.ScaleB(v.z, k));
        }

        internal static Vector3d ScaleVector(Vector3d v, int k) => ScaleVec(v, k);

        internal enum BranchKind
        {
            LargeSheet,
            SmallSheet,
            CurveBranch,
            RimChord
        }

        internal sealed class BranchRecord
        {
            public int Index;
            public BranchKind Kind;
            public int FaceCount;
            public int EdgeCount;
            public List<int> OrigNodeIds = new List<int>();
        }

        internal static List<BranchRecord> ExtractBranchDecomposition(
            List<MedialNode> normNodes, List<MedialEdge> edges, List<MedialFace> faces)
        {
            var result = new List<BranchRecord>();
            int nV = normNodes.Count;
            if (nV == 0)
                return result;

            int nE = edges.Count;
            int nF = faces.Count;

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
            var qToOrigVerts = new List<int>[qVCount];
            for (int i = 0; i < qVCount; ++i) qToOrigVerts[i] = new List<int>(1);
            for (int v = 0; v < nV; ++v) {
                int qv = repToQ[FindQ(v)];
                vToQ[v] = qv;
                qToOrigVerts[qv].Add(v);
            }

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

            int[] sheetOfVertex = new int[qVCount];
            Array.Fill(sheetOfVertex, -1);
            var rootToSheetId = new Dictionary<int, int>();
            int sheetCount = 0;
            for (int qv = 0; qv < qVCount; ++qv) {
                if (!qVertHasFace[qv]) continue;
                int r = FindSheet(qv);
                if (!rootToSheetId.TryGetValue(r, out int sid))
                    rootToSheetId[r] = sid = sheetCount++;
                sheetOfVertex[qv] = sid;
            }
            int[] sheetFaceCount = new int[sheetCount];
            var sheetEdgeSets = new HashSet<(int, int)>[sheetCount];
            var sheetVertLists = new List<int>[sheetCount];
            for (int sid = 0; sid < sheetCount; ++sid) {
                sheetEdgeSets[sid] = new HashSet<(int, int)>();
                sheetVertLists[sid] = new List<int>();
            }
            for (int qv = 0; qv < qVCount; ++qv) {
                int sid = sheetOfVertex[qv];
                if (sid >= 0) sheetVertLists[sid].AddRange(qToOrigVerts[qv]);
            }
            for (int fid = 0; fid < nF; ++fid) {
                int[] fVerts = faces[fid].VertexIds;
                if (fVerts.Length == 0) continue;
                int sid = sheetOfVertex[vToQ[fVerts[0]]];
                if (sid < 0) continue;
                sheetFaceCount[sid]++;
                foreach (int eid in faces[fid].EdgeIds) {
                    int qa = vToQ[edges[eid].A], qb = vToQ[edges[eid].B];
                    if (qa != qb)
                        sheetEdgeSets[sid].Add((Math.Min(qa, qb), Math.Max(qa, qb)));
                }
            }
            for (int sid = 0; sid < sheetCount; ++sid) {
                result.Add(new BranchRecord {
                    Index = result.Count,
                    Kind = sheetFaceCount[sid] < 3 ? BranchKind.SmallSheet : BranchKind.LargeSheet,
                    FaceCount = sheetFaceCount[sid],
                    EdgeCount = sheetEdgeSets[sid].Count,
                    OrigNodeIds = sheetVertLists[sid].Distinct().ToList()
                });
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
            for (int eid = 0; eid < qEdges.Count; ++eid) {
                var (qa, qb) = qEdges[eid];
                if (!qEdgeHasFace[eid]) {
                    (curveAdj[qa] ??= new List<int>(2)).Add(qb);
                    (curveAdj[qb] ??= new List<int>(2)).Add(qa);
                }
            }

            var visitedCurveEdges = new HashSet<(int, int)>();
            void AddCurveBranch(List<int> pathQVerts, int edgeCount, bool isRimChord)
            {
                var origIds = new List<int>();
                var seenO = new HashSet<int>();
                foreach (int qv in pathQVerts) {
                    foreach (int ov in qToOrigVerts[qv]) {
                        if (seenO.Add(ov)) origIds.Add(ov);
                    }
                }
                result.Add(new BranchRecord {
                    Index = result.Count,
                    Kind = isRimChord ? BranchKind.RimChord : BranchKind.CurveBranch,
                    FaceCount = 0,
                    EdgeCount = edgeCount,
                    OrigNodeIds = origIds
                });
            }

            for (int v = 0; v < qVCount; ++v) {
                var adjV = curveAdj[v];
                bool isTerminal = qVertHasFace[v] || adjV == null || adjV.Count != 2;
                if (!isTerminal || adjV == null || adjV.Count == 0)
                    continue;
                foreach (int nb in adjV) {
                    var key = (Math.Min(v, nb), Math.Max(v, nb));
                    if (!visitedCurveEdges.Add(key))
                        continue;
                    var pathQ = new List<int> { v, nb };
                    int edgesInPath = 1;
                    int prev = v, cur = nb;
                    bool closedSelf = false;
                    while (!qVertHasFace[cur] && curveAdj[cur] != null && curveAdj[cur].Count == 2) {
                        var adjCur = curveAdj[cur];
                        int nxt = adjCur[0] == prev ? adjCur[1] : adjCur[0];
                        var k2 = (Math.Min(cur, nxt), Math.Max(cur, nxt));
                        if (!visitedCurveEdges.Add(k2)) {
                            closedSelf = (nxt == v);
                            break;
                        }
                        edgesInPath++;
                        pathQ.Add(nxt);
                        prev = cur;
                        cur = nxt;
                    }
                    bool isRim = !closedSelf && edgesInPath <= 2
                        && sheetOfVertex[v] >= 0 && sheetOfVertex[v] == sheetOfVertex[cur];
                    AddCurveBranch(pathQ, edgesInPath, isRim);
                }
            }
            for (int eid = 0; eid < qEdges.Count; ++eid) {
                if (qEdgeHasFace[eid]) continue;
                var (qa, qb) = qEdges[eid];
                var key = (Math.Min(qa, qb), Math.Max(qa, qb));
                if (!visitedCurveEdges.Add(key))
                    continue;
                var pathQ = new List<int> { qa, qb };
                int edgesInPath = 1;
                int prev = qa, cur = qb;
                while (!qVertHasFace[cur] && curveAdj[cur] != null && curveAdj[cur].Count == 2) {
                    var adjCur = curveAdj[cur];
                    int nxt = adjCur[0] == prev ? adjCur[1] : adjCur[0];
                    var k2 = (Math.Min(cur, nxt), Math.Max(cur, nxt));
                    if (!visitedCurveEdges.Add(k2))
                        break;
                    edgesInPath++;
                    pathQ.Add(nxt);
                    prev = cur;
                    cur = nxt;
                }
                AddCurveBranch(pathQ, edgesInPath, false);
            }

            return result;
        }

        internal static (int Betti0, int Betti1, int Betti2) ComputePrimalTetComplexBetti(Delaunay3 dt, bool[] isInterior)
        {
            var vertMap = new Dictionary<int, int>();
            var edgeMap = new Dictionary<(int, int), int>();
            var faceMap = new Dictionary<(int, int, int), int>();

            var edgeVerts = new List<(int A, int B)>();
            var faceVerts = new List<(int A, int B, int C)>();
            var faceEdges = new List<(int E0, int E1, int E2)>();
            var tetFaces = new List<(int F0, int F1, int F2, int F3)>();

            int RegVert(int dv)
            {
                if (!vertMap.TryGetValue(dv, out int id))
                    vertMap[dv] = id = vertMap.Count;
                return id;
            }
            int RegEdge(int u, int v)
            {
                if (u > v) (u, v) = (v, u);
                if (!edgeMap.TryGetValue((u, v), out int id)) {
                    id = edgeVerts.Count;
                    edgeMap[(u, v)] = id;
                    edgeVerts.Add((u, v));
                }
                return id;
            }
            int RegFace(int u, int v, int w)
            {
                if (u > v) (u, v) = (v, u);
                if (v > w) (v, w) = (w, v);
                if (u > v) (u, v) = (v, u);
                var key = (u, v, w);
                if (!faceMap.TryGetValue(key, out int id)) {
                    id = faceVerts.Count;
                    faceMap[key] = id;
                    faceVerts.Add(key);
                    int e0 = RegEdge(u, v);
                    int e1 = RegEdge(v, w);
                    int e2 = RegEdge(u, w);
                    faceEdges.Add((e0, e1, e2));
                }
                return id;
            }

            foreach (int c in dt.CellIndices()) {
                if (c < 0 || c >= isInterior.Length || !isInterior[c])
                    continue;
                Index4i cv = dt.GetCell(c);
                int v0 = RegVert(cv.a), v1 = RegVert(cv.b), v2 = RegVert(cv.c), v3 = RegVert(cv.d);
                int f0 = RegFace(v1, v2, v3);
                int f1 = RegFace(v0, v2, v3);
                int f2 = RegFace(v0, v1, v3);
                int f3 = RegFace(v0, v1, v2);
                tetFaces.Add((f0, f1, f2, f3));
            }

            int nV = vertMap.Count;
            int nE = edgeVerts.Count;
            int nF = faceVerts.Count;
            int nT = tetFaces.Count;
            if (nV == 0)
                return (0, 0, 0);

            bool[] sV = new bool[nV];
            bool[] sE = new bool[nE];
            bool[] sF = new bool[nF];
            bool[] sT = new bool[nT];
            Array.Fill(sV, true);
            Array.Fill(sE, true);
            Array.Fill(sF, true);
            Array.Fill(sT, true);

            int[] svDeg = new int[nV];
            int[] svEdgeXor = new int[nV];
            for (int eid = 0; eid < nE; ++eid) {
                var (a, b) = edgeVerts[eid];
                svDeg[a]++; svEdgeXor[a] ^= eid;
                svDeg[b]++; svEdgeXor[b] ^= eid;
            }
            int[] svFaceCnt = new int[nV];
            int[] seFaceCnt = new int[nE];
            int[] seFaceXor = new int[nE];
            for (int fid = 0; fid < nF; ++fid) {
                var (va, vb, vc) = faceVerts[fid];
                svFaceCnt[va]++; svFaceCnt[vb]++; svFaceCnt[vc]++;
                var (e0, e1, e2) = faceEdges[fid];
                seFaceCnt[e0]++; seFaceXor[e0] ^= fid;
                seFaceCnt[e1]++; seFaceXor[e1] ^= fid;
                seFaceCnt[e2]++; seFaceXor[e2] ^= fid;
            }
            int[] sfTetCnt = new int[nF];
            int[] sfTetXor = new int[nF];
            for (int tid = 0; tid < nT; ++tid) {
                var (f0, f1, f2, f3) = tetFaces[tid];
                sfTetCnt[f0]++; sfTetXor[f0] ^= tid;
                sfTetCnt[f1]++; sfTetXor[f1] ^= tid;
                sfTetCnt[f2]++; sfTetXor[f2] ^= tid;
                sfTetCnt[f3]++; sfTetXor[f3] ^= tid;
            }

            var qV = new Queue<int>();
            var qE = new Queue<int>();
            var qF = new Queue<int>();
            for (int f = 0; f < nF; ++f) if (sfTetCnt[f] == 1) qF.Enqueue(f);
            for (int e = 0; e < nE; ++e) if (seFaceCnt[e] == 1) qE.Enqueue(e);
            for (int v = 0; v < nV; ++v) if (svFaceCnt[v] == 0 && svDeg[v] == 1) qV.Enqueue(v);

            while (qF.Count > 0 || qE.Count > 0 || qV.Count > 0) {
                while (qF.Count > 0) {
                    int fid = qF.Dequeue();
                    if (!sF[fid] || sfTetCnt[fid] != 1) continue;
                    int tid = sfTetXor[fid];
                    if (tid < 0 || tid >= nT || !sT[tid]) continue;
                    sT[tid] = false;
                    sF[fid] = false;

                    var tf = tetFaces[tid];
                    void DropFaceFromTet(int f2)
                    {
                        sfTetCnt[f2]--;
                        sfTetXor[f2] ^= tid;
                        if (sF[f2] && sfTetCnt[f2] == 1) qF.Enqueue(f2);
                    }
                    DropFaceFromTet(tf.F0);
                    DropFaceFromTet(tf.F1);
                    DropFaceFromTet(tf.F2);
                    DropFaceFromTet(tf.F3);

                    var fe = faceEdges[fid];
                    void DropEdgeFromFace(int e2)
                    {
                        seFaceCnt[e2]--;
                        seFaceXor[e2] ^= fid;
                        if (sE[e2] && seFaceCnt[e2] == 1) qE.Enqueue(e2);
                    }
                    DropEdgeFromFace(fe.E0);
                    DropEdgeFromFace(fe.E1);
                    DropEdgeFromFace(fe.E2);

                    var fv = faceVerts[fid];
                    if (--svFaceCnt[fv.A] == 0 && sV[fv.A] && svDeg[fv.A] == 1) qV.Enqueue(fv.A);
                    if (--svFaceCnt[fv.B] == 0 && sV[fv.B] && svDeg[fv.B] == 1) qV.Enqueue(fv.B);
                    if (--svFaceCnt[fv.C] == 0 && sV[fv.C] && svDeg[fv.C] == 1) qV.Enqueue(fv.C);
                }
                while (qE.Count > 0) {
                    int eid = qE.Dequeue();
                    if (!sE[eid] || seFaceCnt[eid] != 1) continue;
                    int fid = seFaceXor[eid];
                    if (fid < 0 || fid >= nF || !sF[fid] || sfTetCnt[fid] != 0) continue;
                    sF[fid] = false;
                    sE[eid] = false;

                    var (ea, eb) = edgeVerts[eid];
                    svDeg[ea]--; svEdgeXor[ea] ^= eid;
                    svDeg[eb]--; svEdgeXor[eb] ^= eid;

                    var fe = faceEdges[fid];
                    void DropEdge(int e2)
                    {
                        seFaceCnt[e2]--;
                        seFaceXor[e2] ^= fid;
                        if (sE[e2] && seFaceCnt[e2] == 1) qE.Enqueue(e2);
                    }
                    DropEdge(fe.E0);
                    DropEdge(fe.E1);
                    DropEdge(fe.E2);

                    var fv = faceVerts[fid];
                    if (--svFaceCnt[fv.A] == 0 && sV[fv.A] && svDeg[fv.A] == 1) qV.Enqueue(fv.A);
                    if (--svFaceCnt[fv.B] == 0 && sV[fv.B] && svDeg[fv.B] == 1) qV.Enqueue(fv.B);
                    if (--svFaceCnt[fv.C] == 0 && sV[fv.C] && svDeg[fv.C] == 1) qV.Enqueue(fv.C);
                }
                while (qV.Count > 0) {
                    int u = qV.Dequeue();
                    if (!sV[u] || svFaceCnt[u] != 0 || svDeg[u] != 1) continue;
                    int eid = svEdgeXor[u];
                    if (eid < 0 || eid >= nE || !sE[eid]) continue;
                    var (ea, eb) = edgeVerts[eid];
                    int p = ea == u ? eb : ea;
                    sV[u] = false;
                    sE[eid] = false;
                    svDeg[u]--; svEdgeXor[u] ^= eid;
                    svDeg[p]--; svEdgeXor[p] ^= eid;
                    if (sV[p] && svFaceCnt[p] == 0 && svDeg[p] == 1) qV.Enqueue(p);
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
                var (ea, eb) = edgeVerts[eid];
                int ra = FindUf(ea), rb = FindUf(eb);
                if (ra != rb) uf[Math.Max(ra, rb)] = Math.Min(ra, rb);
            }
            int b0 = 0;
            for (int v = 0; v < nV; ++v)
                if (sV[v] && uf[v] == v) b0++;

            int r2 = 0;
            var basis2 = new Dictionary<int, int[]>();
            for (int fid = 0; fid < nF; ++fid) {
                if (!sF[fid]) continue;
                fcCount++;
                var fe = faceEdges[fid];
                var colList = new List<int>(3);
                if (sE[fe.E0]) colList.Add(fe.E0);
                if (sE[fe.E1] && !colList.Contains(fe.E1)) colList.Add(fe.E1);
                if (sE[fe.E2] && !colList.Contains(fe.E2)) colList.Add(fe.E2);
                colList.Sort();
                int[] col = colList.ToArray();
                while (col.Length > 0) {
                    int piv = col[0];
                    if (!basis2.TryGetValue(piv, out int[] pivCol)) {
                        basis2[piv] = col;
                        r2++;
                        break;
                    }
                    col = XorSortedArrays(col, pivCol);
                }
            }

            int r3 = 0;
            var basis3 = new Dictionary<int, int[]>();
            for (int tid = 0; tid < nT; ++tid) {
                if (!sT[tid]) continue;
                var tf = tetFaces[tid];
                var colList = new List<int>(4);
                if (sF[tf.F0]) colList.Add(tf.F0);
                if (sF[tf.F1] && !colList.Contains(tf.F1)) colList.Add(tf.F1);
                if (sF[tf.F2] && !colList.Contains(tf.F2)) colList.Add(tf.F2);
                if (sF[tf.F3] && !colList.Contains(tf.F3)) colList.Add(tf.F3);
                colList.Sort();
                int[] col = colList.ToArray();
                while (col.Length > 0) {
                    int piv = col[0];
                    if (!basis3.TryGetValue(piv, out int[] pivCol)) {
                        basis3[piv] = col;
                        r3++;
                        break;
                    }
                    col = XorSortedArrays(col, pivCol);
                }
            }

            int b1 = Math.Max(0, (ecCount - vcCount + b0) - r2);
            int b2 = Math.Max(0, (fcCount - r2) - r3);
            return (b0, b1, b2);
        }
    }
}
