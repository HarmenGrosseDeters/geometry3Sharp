// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    public sealed partial class MeshEdgeBevel
    {
        internal sealed class FaceBoundaryHalfEdge
        {
            public int StartV;
            public int EndV;
            public int EdgeId;
            public int TriId;
            public int SelIndex; // -1 if unselected
            public bool IsOpenBoundary;
        }

        internal struct CachedTri2D
        {
            public int Tid;
            public Vector2d A, B, C;
            public double MinX, MinY, MaxX, MaxY;
        }

        internal sealed class CoplanarFace
        {
            public int Id;
            public int[] Tris = new int[0];
            public Vector3d Normal;
            public Vector3d Origin;
            public Vector3d BasisU;
            public Vector3d BasisV;
            public bool TouchesSelected;
            public bool HasMixedGroups;
            public int PrimaryGroup;
            public List<List<FaceBoundaryHalfEdge>> BoundaryLoops = new List<List<FaceBoundaryHalfEdge>>();
            public Vector2d[][] ProjectedBoundaryLoops = new Vector2d[0][];
            public CachedTri2D[]? CachedTris2D;

            public Vector2d Project(Vector3d p)
            {
                Vector3d d = p - Origin;
                return new Vector2d(d.Dot(BasisU), d.Dot(BasisV));
            }

            public CachedTri2D[] EnsureTriCache2D(DMesh3 input, Vector3d[] inputWorkPos)
            {
                if (CachedTris2D != null)
                    return CachedTris2D;
                var cache = new CachedTri2D[Tris.Length];
                for (int ti = 0; ti < Tris.Length; ++ti) {
                    int tid = Tris[ti];
                    Index3i tv = input.GetTriangle(tid);
                    Vector2d a = Project(inputWorkPos[tv.a]);
                    Vector2d b = Project(inputWorkPos[tv.b]);
                    Vector2d c = Project(inputWorkPos[tv.c]);
                    cache[ti] = new CachedTri2D {
                        Tid = tid,
                        A = a,
                        B = b,
                        C = c,
                        MinX = Math.Min(a.x, Math.Min(b.x, c.x)),
                        MinY = Math.Min(a.y, Math.Min(b.y, c.y)),
                        MaxX = Math.Max(a.x, Math.Max(b.x, c.x)),
                        MaxY = Math.Max(a.y, Math.Max(b.y, c.y))
                    };
                }
                CachedTris2D = cache;
                return cache;
            }
        }

        internal sealed class CoplanarFaceSet
        {
            public int[] TriToFace = new int[0];
            public CoplanarFace[] Faces = new CoplanarFace[0];
        }

        internal sealed class VertexSector
        {
            public int SectorIndex;
            public bool StartsAtBoundary;
            public bool EndsAtBoundary;
            public int StartEdgePos;
            public int EndEdgePos;
            public int StartEdgeId;
            public int EndEdgeId;
            public int StartSelIdx; // -1 if boundary
            public int EndSelIdx;   // -1 if boundary
            public int[] Tris = new int[0];
            public int[] InteriorCreaseEdgeIds = new int[0];
            public int[] InteriorCreaseEdgePos = new int[0];
            public int[] SubFaceIds = new int[0];
            public bool IsSingleFace => SubFaceIds.Length == 1;
            public int FirstTri => Tris[0];
            public int LastTri => Tris[Tris.Length - 1];
            public int FirstCreaseEdgePos => InteriorCreaseEdgePos[0];
            public int LastCreaseEdgePos => InteriorCreaseEdgePos[InteriorCreaseEdgePos.Length - 1];
        }

        internal sealed class VertexStar
        {
            public int VertexId;
            public Vector3d Pos;
            public bool IsBoundary;
            public int[] OrderedEdges = new int[0];
            public Vector3d[] OrderedEdgeOtherPos = new Vector3d[0];
            public int[] OrderedTris = new int[0];
            public int[] SelectedPositions = new int[0];
            public int[] SelectedEdgeIndices = new int[0];
            public VertexSector[] Sectors = new VertexSector[0];
        }

        internal struct CornerKey : IEquatable<CornerKey>
        {
            public readonly int VertexId;
            public readonly int PrevEdgeId;
            public readonly int NextEdgeId;

            public CornerKey(int vertexId, int prevEdgeId, int nextEdgeId)
            {
                VertexId = vertexId;
                PrevEdgeId = prevEdgeId;
                NextEdgeId = nextEdgeId;
            }

            public bool Equals(CornerKey other)
            {
                return VertexId == other.VertexId && PrevEdgeId == other.PrevEdgeId && NextEdgeId == other.NextEdgeId;
            }

            public override bool Equals(object? obj)
            {
                return obj is CornerKey ck && Equals(ck);
            }

            public override int GetHashCode()
            {
                unchecked {
                    int h = VertexId;
                    h = h * 397 ^ PrevEdgeId;
                    h = h * 397 ^ NextEdgeId;
                    return h;
                }
            }
        }

        static CoplanarFaceSet BuildCoplanarFaces(
            DMesh3 mesh,
            Vector3d[] wPos,
            Dictionary<int, int> eidToSelIndex)
        {
            int maxTid = mesh.MaxTriangleID;
            var triToFace = new int[maxTid];
            for (int i = 0; i < maxTid; ++i)
                triToFace[i] = -1;

            var triNormals = new Vector3d[maxTid];
            var triValid = new bool[maxTid];
            Vector3d minB = Vector3d.Zero, maxB = Vector3d.Zero;
            bool anyB = false;
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!mesh.IsTriangle(tid))
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = wPos[tv.a], b = wPos[tv.b], c = wPos[tv.c];
                triValid[tid] = TryUnitCrossScaled(b - a, c - a, out triNormals[tid]);
                if (!anyB) {
                    minB = new Vector3d(Math.Min(a.x, Math.Min(b.x, c.x)), Math.Min(a.y, Math.Min(b.y, c.y)), Math.Min(a.z, Math.Min(b.z, c.z)));
                    maxB = new Vector3d(Math.Max(a.x, Math.Max(b.x, c.x)), Math.Max(a.y, Math.Max(b.y, c.y)), Math.Max(a.z, Math.Max(b.z, c.z)));
                    anyB = true;
                } else {
                    minB.x = Math.Min(minB.x, Math.Min(a.x, Math.Min(b.x, c.x)));
                    minB.y = Math.Min(minB.y, Math.Min(a.y, Math.Min(b.y, c.y)));
                    minB.z = Math.Min(minB.z, Math.Min(a.z, Math.Min(b.z, c.z)));
                    maxB.x = Math.Max(maxB.x, Math.Max(a.x, Math.Max(b.x, c.x)));
                    maxB.y = Math.Max(maxB.y, Math.Max(a.y, Math.Max(b.y, c.y)));
                    maxB.z = Math.Max(maxB.z, Math.Max(a.z, Math.Max(b.z, c.z)));
                }
            }
            double planeTol = anyB ? 1e-11 * new AxisAlignedBox3d(minB, maxB).DiagonalLength : 1e-11;

            var faces = new List<CoplanarFace>();
            var queue = new Queue<int>();
            var members = new List<int>();

            for (int seed = 0; seed < maxTid; ++seed) {
                if (!mesh.IsTriangle(seed) || triToFace[seed] >= 0)
                    continue;
                int fid = faces.Count;
                triToFace[seed] = fid;
                members.Clear();
                members.Add(seed);

                Vector3d nSeed = triValid[seed] ? triNormals[seed] : Vector3d.AxisZ;
                Index3i seedTv = mesh.GetTriangle(seed);
                Vector3d pSeed = wPos[seedTv.a];

                if (triValid[seed]) {
                    queue.Clear();
                    queue.Enqueue(seed);
                    while (queue.Count > 0) {
                        int curr = queue.Dequeue();
                        Index3i te = mesh.GetTriEdges(curr);
                        for (int j = 0; j < 3; ++j) {
                            int eid = te[j];
                            if (eidToSelIndex.ContainsKey(eid))
                                continue;
                            Index2i et = mesh.GetEdgeT(eid);
                            if (et.b == DMesh3.InvalidID)
                                continue;
                            int next = et.a == curr ? et.b : et.a;
                            if (triToFace[next] >= 0 || !triValid[next])
                                continue;
                            if (ScaledLength(nSeed - triNormals[next]) >= CoplanarNormalTol)
                                continue;
                            if (ScaledLength(triNormals[curr] - triNormals[next]) >= CoplanarNormalTol)
                                continue;
                            Index3i ntv = mesh.GetTriangle(next);
                            if (Math.Abs((wPos[ntv.a] - pSeed).Dot(nSeed)) > planeTol ||
                                Math.Abs((wPos[ntv.b] - pSeed).Dot(nSeed)) > planeTol ||
                                Math.Abs((wPos[ntv.c] - pSeed).Dot(nSeed)) > planeTol)
                                continue;
                            triToFace[next] = fid;
                            members.Add(next);
                            queue.Enqueue(next);
                        }
                    }
                }

                members.Sort();
                BuildTangentBasis(nSeed, out Vector3d bU, out Vector3d bV);
                int primaryGroup = mesh.HasTriangleGroups ? mesh.GetTriangleGroup(members[0]) : 0;
                bool mixedGroups = false;
                if (mesh.HasTriangleGroups) {
                    for (int i = 1; i < members.Count; ++i) {
                        if (mesh.GetTriangleGroup(members[i]) != primaryGroup) {
                            mixedGroups = true;
                            break;
                        }
                    }
                }

                faces.Add(new CoplanarFace {
                    Id = fid,
                    Tris = members.ToArray(),
                    Normal = nSeed,
                    Origin = pSeed,
                    BasisU = bU,
                    BasisV = bV,
                    PrimaryGroup = primaryGroup,
                    HasMixedGroups = mixedGroups
                });
            }

            return new CoplanarFaceSet {
                TriToFace = triToFace,
                Faces = faces.ToArray()
            };
        }

        static void MarkAndExtractFaceBoundaries(
            DMesh3 mesh,
            Vector3d[] wPos,
            CoplanarFaceSet faceSet,
            Dictionary<int, int> eidToSelIndex,
            Dictionary<int, int> vidToStar)
        {
            for (int fi = 0; fi < faceSet.Faces.Length; ++fi) {
                CoplanarFace face = faceSet.Faces[fi];
                bool touched = false;
                for (int ti = 0; ti < face.Tris.Length && !touched; ++ti) {
                    int tid = face.Tris[ti];
                    Index3i tv = mesh.GetTriangle(tid);
                    if (vidToStar.ContainsKey(tv.a) || vidToStar.ContainsKey(tv.b) || vidToStar.ContainsKey(tv.c)) {
                        touched = true;
                        break;
                    }
                    Index3i te = mesh.GetTriEdges(tid);
                    if (eidToSelIndex.ContainsKey(te.a) || eidToSelIndex.ContainsKey(te.b) || eidToSelIndex.ContainsKey(te.c)) {
                        touched = true;
                        break;
                    }
                }
                face.TouchesSelected = touched;
                if (!touched)
                    continue;

                // Extract all directed boundary half-edges of this coplanar face patch.
                var halfEdges = new List<FaceBoundaryHalfEdge>();
                var startMap = new Dictionary<long, FaceBoundaryHalfEdge>(EdgeKeyComparer.Instance);
                for (int ti = 0; ti < face.Tris.Length; ++ti) {
                    int tid = face.Tris[ti];
                    Index3i tv = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3; ++j) {
                        int u = tv[j];
                        int v = tv[(j + 1) % 3];
                        int eid = mesh.GetTriEdge(tid, j);
                        Index2i et = mesh.GetEdgeT(eid);
                        int otherT = et.a == tid ? et.b : et.a;
                        if (otherT != DMesh3.InvalidID && faceSet.TriToFace[otherT] == face.Id)
                            continue;
                        int selIdx = eidToSelIndex.TryGetValue(eid, out int si) ? si : -1;
                        var he = new FaceBoundaryHalfEdge {
                            StartV = u,
                            EndV = v,
                            EdgeId = eid,
                            TriId = tid,
                            SelIndex = selIdx,
                            IsOpenBoundary = otherT == DMesh3.InvalidID
                        };
                        halfEdges.Add(he);
                        startMap[DirectedEdgeKey(tid, u)] = he;
                    }
                }

                // Chain into simple closed loops by walking strictly inside face around EndV (pinch-safe).
                var visited = new HashSet<FaceBoundaryHalfEdge>();
                halfEdges.Sort((a, b) => {
                    int c = a.StartV.CompareTo(b.StartV);
                    if (c != 0) return c;
                    c = a.EndV.CompareTo(b.EndV);
                    if (c != 0) return c;
                    return a.EdgeId.CompareTo(b.EdgeId);
                });

                for (int i = 0; i < halfEdges.Count; ++i) {
                    var start = halfEdges[i];
                    if (visited.Contains(start))
                        continue;
                    var loop = new List<FaceBoundaryHalfEdge>();
                    var curr = start;
                    int safety = halfEdges.Count + 4;
                    while (curr != null && !visited.Contains(curr) && safety-- > 0) {
                        visited.Add(curr);
                        loop.Add(curr);

                        // Walk inside face around curr.EndV starting from curr.TriId.
                        int v = curr.EndV;
                        int t = curr.TriId;
                        int w = OtherVertex(mesh.GetTriangle(t), curr.StartV, v);
                        FaceBoundaryHalfEdge? nextHe = null;
                        int fanSafety = 65536;
                        while (fanSafety-- > 0) {
                            int eidVW = mesh.FindEdgeFromTri(v, w, t);
                            Index2i et = mesh.GetEdgeT(eidVW);
                            int otherT = et.a == t ? et.b : et.a;
                            if (otherT == DMesh3.InvalidID || faceSet.TriToFace[otherT] != face.Id) {
                                nextHe = startMap[DirectedEdgeKey(t, v)];
                                break;
                            }
                            t = otherT;
                            w = OtherVertex(mesh.GetTriangle(t), v, w);
                        }
                        curr = nextHe;
                        if (curr == start)
                            break;
                    }
                    if (loop.Count > 0)
                        face.BoundaryLoops.Add(loop);
                }

                face.ProjectedBoundaryLoops = new Vector2d[face.BoundaryLoops.Count][];
                for (int li = 0; li < face.BoundaryLoops.Count; ++li) {
                    var loop = face.BoundaryLoops[li];
                    var poly = new Vector2d[loop.Count];
                    for (int i = 0; i < loop.Count; ++i)
                        poly[i] = face.Project(wPos[loop[i].StartV]);
                    face.ProjectedBoundaryLoops[li] = poly;
                }
            }
        }

        static bool BuildAffectedVertexStars(
            DMesh3 mesh,
            Vector3d[] wPos,
            SelectedEdgeData[] edgeData,
            Dictionary<int, int> eidToSelIndex,
            CoplanarFaceSet faceSet,
            out VertexStar[] stars,
            out Dictionary<int, int> vidToStar,
            out string error)
        {
            error = "";
            var vSet = new HashSet<int>();
            for (int i = 0; i < edgeData.Length; ++i) {
                vSet.Add(edgeData[i].A);
                vSet.Add(edgeData[i].B);
            }
            var vList = new List<int>(vSet);
            vList.Sort();

            stars = new VertexStar[vList.Count];
            vidToStar = new Dictionary<int, int>(vList.Count);

            for (int vi = 0; vi < vList.Count; ++vi) {
                int vid = vList[vi];
                vidToStar[vid] = vi;
                if (!BuildSingleVertexStar(mesh, wPos, vid, edgeData, eidToSelIndex, faceSet, out VertexStar star, out error))
                    return false;
                stars[vi] = star;
            }

            MarkAndExtractFaceBoundaries(mesh, wPos, faceSet, eidToSelIndex, vidToStar);
            return true;
        }

        static bool BuildSingleVertexStar(
            DMesh3 mesh,
            Vector3d[] wPos,
            int vid,
            SelectedEdgeData[] edgeData,
            Dictionary<int, int> eidToSelIndex,
            CoplanarFaceSet faceSet,
            out VertexStar star,
            out string error)
        {
            star = new VertexStar { VertexId = vid, Pos = wPos[vid] };
            error = "";

            int tStart = DMesh3.InvalidID;
            int expectedTriCount = 0;
            foreach (int tid in mesh.VtxTrianglesItr(vid)) {
                if (tStart == DMesh3.InvalidID)
                    tStart = tid;
                expectedTriCount++;
            }
            if (tStart == DMesh3.InvalidID) {
                error = "Affected vertex " + vid + " has no incident triangles.";
                return false;
            }

            // Walk backward (via leaving edge eOut of each CCW triangle) to find boundary start if open.
            bool isBoundary = false;
            int tCurr = tStart;
            int eStart = GetTriLeavingEdge(mesh, tCurr, vid);
            int guard = expectedTriCount + 2;
            while (guard-- > 0) {
                Index2i et = mesh.GetEdgeT(eStart);
                int tPrev = et.a == tCurr ? et.b : et.a;
                if (tPrev == DMesh3.InvalidID) {
                    isBoundary = true;
                    break;
                }
                if (tPrev == tStart)
                    break;
                tCurr = tPrev;
                eStart = GetTriLeavingEdge(mesh, tCurr, vid);
            }

            // Walk forward (via entering edge eIn of each CCW triangle) to build CCW star order.
            var edges = new List<int>(expectedTriCount + 1);
            var tris = new List<int>(expectedTriCount);
            int tWalk = tCurr;
            int tOrigin = tCurr;
            edges.Add(eStart);
            guard = expectedTriCount + 2;
            while (guard-- > 0) {
                tris.Add(tWalk);
                int eIn = GetTriEnteringEdge(mesh, tWalk, vid);
                Index2i et = mesh.GetEdgeT(eIn);
                int tNext = et.a == tWalk ? et.b : et.a;
                if (tNext == DMesh3.InvalidID) {
                    edges.Add(eIn);
                    break;
                }
                if (!isBoundary && tNext == tOrigin)
                    break;
                edges.Add(eIn);
                tWalk = tNext;
            }

            if (tris.Count != expectedTriCount) {
                error = "Vertex " + vid + " has a non-manifold or disconnected triangle fan.";
                return false;
            }

            // Canonicalize closed stars so OrderedEdges[0] is the smallest selected edge ID.
            int edgeCount = edges.Count;
            if (!isBoundary) {
                int bestPos = -1;
                int bestEid = int.MaxValue;
                for (int i = 0; i < edgeCount; ++i) {
                    if (eidToSelIndex.ContainsKey(edges[i]) && edges[i] < bestEid) {
                        bestEid = edges[i];
                        bestPos = i;
                    }
                }
                if (bestPos < 0) {
                    error = "Affected vertex " + vid + " has no selected edges in its fan.";
                    return false;
                }
                if (bestPos > 0) {
                    var rotEdges = new int[edgeCount];
                    var rotTris = new int[tris.Count];
                    for (int i = 0; i < edgeCount; ++i)
                        rotEdges[i] = edges[(bestPos + i) % edgeCount];
                    for (int i = 0; i < tris.Count; ++i)
                        rotTris[i] = tris[(bestPos + i) % tris.Count];
                    edges.Clear();
                    edges.AddRange(rotEdges);
                    tris.Clear();
                    tris.AddRange(rotTris);
                }
            }

            var selPositions = new List<int>();
            var selIndices = new List<int>();
            var otherPos = new Vector3d[edges.Count];
            for (int i = 0; i < edges.Count; ++i) {
                int eid = edges[i];
                Index2i ev = mesh.GetEdgeV(eid);
                int otherV = ev.a == vid ? ev.b : ev.a;
                otherPos[i] = wPos[otherV];
                if (eidToSelIndex.TryGetValue(eid, out int si)) {
                    selPositions.Add(i);
                    selIndices.Add(si);
                }
            }

            // Partition star into face sectors separated by selected edges.
            var sectors = new List<VertexSector>();
            if (!isBoundary) {
                int n = selPositions.Count;
                for (int s = 0; s < n; ++s) {
                    int pStart = selPositions[s];
                    int pEnd = selPositions[(s + 1) % n];
                    int triSpan = (pEnd - pStart + tris.Count) % tris.Count;
                    if (triSpan == 0) triSpan = tris.Count; // valence 1 wraps entire fan

                    var secTris = new int[triSpan];
                    var creaseEids = new List<int>();
                    var creasePos = new List<int>();
                    var subFaces = new List<int>();
                    for (int k = 0; k < triSpan; ++k) {
                        int t = tris[(pStart + k) % tris.Count];
                        secTris[k] = t;
                        int fid = faceSet.TriToFace[t];
                        if (subFaces.Count == 0 || subFaces[subFaces.Count - 1] != fid) {
                            if (subFaces.Count > 0) {
                                int cp = (pStart + k) % edges.Count;
                                creasePos.Add(cp);
                                creaseEids.Add(edges[cp]);
                            }
                            subFaces.Add(fid);
                        }
                    }
                    sectors.Add(new VertexSector {
                        SectorIndex = s,
                        StartsAtBoundary = false,
                        EndsAtBoundary = false,
                        StartEdgePos = pStart,
                        EndEdgePos = pEnd,
                        StartEdgeId = edges[pStart],
                        EndEdgeId = edges[pEnd],
                        StartSelIdx = selIndices[s],
                        EndSelIdx = selIndices[(s + 1) % n],
                        Tris = secTris,
                        InteriorCreaseEdgeIds = creaseEids.ToArray(),
                        InteriorCreaseEdgePos = creasePos.ToArray(),
                        SubFaceIds = subFaces.ToArray()
                    });
                }
            } else {
                // Open boundary star: sectors between boundary edges and selected edges.
                var bounds = new List<int>();
                bounds.Add(0);
                for (int i = 0; i < selPositions.Count; ++i) {
                    if (selPositions[i] != 0 && selPositions[i] != edges.Count - 1)
                        bounds.Add(selPositions[i]);
                }
                bounds.Add(edges.Count - 1);
                for (int s = 0; s < bounds.Count - 1; ++s) {
                    int pStart = bounds[s];
                    int pEnd = bounds[s + 1];
                    int triSpan = pEnd - pStart;
                    var secTris = new int[triSpan];
                    var creaseEids = new List<int>();
                    var creasePos = new List<int>();
                    var subFaces = new List<int>();
                    for (int k = 0; k < triSpan; ++k) {
                        int t = tris[pStart + k];
                        secTris[k] = t;
                        int fid = faceSet.TriToFace[t];
                        if (subFaces.Count == 0 || subFaces[subFaces.Count - 1] != fid) {
                            if (subFaces.Count > 0) {
                                int cp = pStart + k;
                                creasePos.Add(cp);
                                creaseEids.Add(edges[cp]);
                            }
                            subFaces.Add(fid);
                        }
                    }
                    int startSel = eidToSelIndex.TryGetValue(edges[pStart], out int ss) ? ss : -1;
                    int endSel = eidToSelIndex.TryGetValue(edges[pEnd], out int es) ? es : -1;
                    sectors.Add(new VertexSector {
                        SectorIndex = s,
                        StartsAtBoundary = startSel < 0,
                        EndsAtBoundary = endSel < 0,
                        StartEdgePos = pStart,
                        EndEdgePos = pEnd,
                        StartEdgeId = edges[pStart],
                        EndEdgeId = edges[pEnd],
                        StartSelIdx = startSel,
                        EndSelIdx = endSel,
                        Tris = secTris,
                        InteriorCreaseEdgeIds = creaseEids.ToArray(),
                        InteriorCreaseEdgePos = creasePos.ToArray(),
                        SubFaceIds = subFaces.ToArray()
                    });
                }
            }

            star = new VertexStar {
                VertexId = vid,
                Pos = wPos[vid],
                IsBoundary = isBoundary,
                OrderedEdges = edges.ToArray(),
                OrderedEdgeOtherPos = otherPos,
                OrderedTris = tris.ToArray(),
                SelectedPositions = selPositions.ToArray(),
                SelectedEdgeIndices = selIndices.ToArray(),
                Sectors = sectors.ToArray()
            };
            return true;
        }

        static int GetTriLeavingEdge(DMesh3 mesh, int tid, int vid)
        {
            Index3i tv = mesh.GetTriangle(tid);
            if (tv.a == vid) return mesh.GetTriEdge(tid, 0);
            if (tv.b == vid) return mesh.GetTriEdge(tid, 1);
            return mesh.GetTriEdge(tid, 2);
        }

        static int GetTriEnteringEdge(DMesh3 mesh, int tid, int vid)
        {
            Index3i tv = mesh.GetTriangle(tid);
            if (tv.a == vid) return mesh.GetTriEdge(tid, 2);
            if (tv.b == vid) return mesh.GetTriEdge(tid, 0);
            return mesh.GetTriEdge(tid, 1);
        }

        static void BuildTangentBasis(Vector3d normal, out Vector3d bU, out Vector3d bV)
        {
            Vector3d cX = normal.Cross(Vector3d.AxisX);
            Vector3d cY = normal.Cross(Vector3d.AxisY);
            Vector3d cZ = normal.Cross(Vector3d.AxisZ);
            double lx = ScaledLength(cX);
            double ly = ScaledLength(cY);
            double lz = ScaledLength(cZ);
            Vector3d best = cX;
            double bestL = lx;
            if (ly > bestL) { best = cY; bestL = ly; }
            if (lz > bestL) { best = cZ; }
            if (!TryNormalizeScaled(best, out bU, out _)) {
                bU = Vector3d.AxisX;
                bV = Vector3d.AxisY;
                return;
            }
            if (!TryUnitCrossScaled(normal, bU, out bV))
                bV = normal.Cross(bU);
        }

        static bool IsPinchCapEndpoint(VertexStar star, CoplanarFaceSet faceSet, in SelectedEdgeData e)
        {
            if (star.IsBoundary || star.SelectedEdgeIndices.Length != 1)
                return false;
            VertexSector sec = star.Sectors[0];
            if (sec.SubFaceIds.Length != 3)
                return true;
            if (sec.SubFaceIds[1] == sec.SubFaceIds[0] || sec.SubFaceIds[1] == sec.SubFaceIds[2])
                return true;
            CoplanarFace endFace = faceSet.Faces[sec.SubFaceIds[1]];
            double dot = Math.Abs(e.OutwardDirFrom(star.VertexId).Dot(endFace.Normal));
            return dot < SinGammaMin;
        }

        static bool IsFlushEndEligible(
            VertexStar star,
            CoplanarFaceSet faceSet,
            in SelectedEdgeData e,
            out CoplanarFace? endFace,
            out double maxS)
        {
            endFace = null;
            maxS = 0.0;
            if (IsPinchCapEndpoint(star, faceSet, e))
                return false;
            VertexSector sec = star.Sectors[0];
            endFace = faceSet.Faces[sec.SubFaceIds[1]];
            Vector3d eOut = e.OutwardDirFrom(star.VertexId);
            double denom = eOut.Dot(endFace.Normal);
            if (Math.Abs(denom) < SinGammaMin)
                return false;
            double sL = -(e.Setback * e.TanL.Dot(endFace.Normal)) / denom;
            double sR = -(e.Setback * e.TanR.Dot(endFace.Normal)) / denom;
            if (!MathUtil.IsFinite(sL) || !MathUtil.IsFinite(sR))
                return false;
            maxS = Math.Max(sL, sR);
            return true;
        }

        static bool CanAttemptValence2Weld(
            VertexStar star,
            in SelectedEdgeData e0,
            in SelectedEdgeData e1,
            CoplanarFaceSet faceSet,
            MeshEdgeBevelOptions options)
        {
            if (star.IsBoundary || star.SelectedEdgeIndices.Length != 2)
                return false;
            if (e0.Sign != e1.Sign)
                return false;
            double maxD = Math.Max(e0.Setback, e1.Setback);
            if (maxD <= 0.0 || Math.Abs(e0.Setback - e1.Setback) > 1e-12 * maxD)
                return false;
            if (options.WidthMode == BevelWidthMode.RollingBallRadius && Math.Abs(e0.Radius - e1.Radius) > 1e-12 * Math.Max(e0.Radius, e1.Radius))
                return false;
            for (int si = 0; si < 2; ++si) {
                VertexSector sec = star.Sectors[si];
                if (sec.SubFaceIds.Length > 2)
                    return false;
            }
            return true;
        }

        static Vector3d ComputeSingleFaceSectorCorner(
            int vid,
            Vector3d vPos,
            CoplanarFace face,
            in SelectedEdgeData eStart,
            bool leftStart,
            in SelectedEdgeData eEnd,
            bool leftEnd,
            double miterLimit,
            bool checkConvexWedge,
            out bool usedCut,
            out Vector3d cut0,
            out Vector3d cut1,
            out bool bridged,
            out bool cutFailed)
        {
            usedCut = false;
            bridged = false;
            cutFailed = false;
            cut0 = vPos;
            cut1 = vPos;

            Vector3d d0Out = eStart.OutwardDirFrom(vid);
            Vector3d d1Out = eEnd.OutwardDirFrom(vid);
            Vector3d t0 = eStart.TangentForSide(leftStart);
            Vector3d t1 = eEnd.TangentForSide(leftEnd);
            Vector3d p0 = vPos + eStart.Setback * t0;
            Vector3d p1 = vPos + eEnd.Setback * t1;
            double maxD = Math.Max(eStart.Setback, eEnd.Setback);

            Vector2d o0 = new Vector2d((p0 - vPos).Dot(face.BasisU), (p0 - vPos).Dot(face.BasisV));
            Vector2d o1 = new Vector2d((p1 - vPos).Dot(face.BasisU), (p1 - vPos).Dot(face.BasisV));
            Vector2d u0 = new Vector2d(d0Out.Dot(face.BasisU), d0Out.Dot(face.BasisV));
            Vector2d u1 = new Vector2d(d1Out.Dot(face.BasisU), d1Out.Dot(face.BasisV));

            double det = u0.x * u1.y - u0.y * u1.x;
            double u0Len = Math.Sqrt(u0.x * u0.x + u0.y * u0.y);
            double u1Len = Math.Sqrt(u1.x * u1.x + u1.y * u1.y);
            double sinBeta = (u0Len > 0.0 && u1Len > 0.0) ? Math.Abs(det) / (u0Len * u1Len) : 0.0;

            if (sinBeta < ParallelRailSinTol) {
                if (Math.Abs(eStart.Setback - eEnd.Setback) <= 1e-12 * maxD)
                    return 0.5 * (p0 + p1);
                bridged = true;
                return p0;
            }

            Vector2d rhs = o1 - o0;
            double lam = (rhs.x * u1.y - rhs.y * u1.x) / det;
            if (!MathUtil.IsFinite(lam)) {
                bridged = true;
                return p0;
            }
            Vector2d m2 = o0 + lam * u0;
            Vector3d m3 = vPos + m2.x * face.BasisU + m2.y * face.BasisV;
            double mLen = ScaledLength(m3 - vPos);
            double limit = miterLimit * maxD;
            if (mLen <= limit)
                return m3;

            // MiterLimit perpendicular bisector cut at distance limit along sector bisector toward M.
            if (!TryNormalizeScaled(m3 - vPos, out Vector3d bHat, out _)) {
                bridged = true;
                return p0;
            }
            Vector2d b2 = new Vector2d(bHat.Dot(face.BasisU), bHat.Dot(face.BasisV));
            double den0 = u0.Dot(b2);
            double den1 = u1.Dot(b2);
            if (Math.Abs(den0) < 1e-12 || Math.Abs(den1) < 1e-12 || den0 * den1 < 0.0) {
                bridged = true;
                return p0;
            }
            double s0 = (limit - o0.Dot(b2)) / den0;
            double s1 = (limit - o1.Dot(b2)) / den1;
            if (!MathUtil.IsFinite(s0) || !MathUtil.IsFinite(s1) ||
                (checkConvexWedge ? (s0 < 0.0 || s1 < 0.0) : (s0 > 0.0 || s1 > 0.0))) {
                cutFailed = true;
                return p0;
            }
            Vector2d q0 = o0 + s0 * u0;
            Vector2d q1 = o1 + s1 * u1;
            cut0 = vPos + q0.x * face.BasisU + q0.y * face.BasisV;
            cut1 = vPos + q1.x * face.BasisU + q1.y * face.BasisV;
            if (!cut0.IsFinite || !cut1.IsFinite) {
                bridged = true;
                return p0;
            }
            if ((cut0 - cut1).Dot(d0Out - d1Out) < -1e-12 * maxD) {
                cutFailed = true;
                return p0;
            }
            if (checkConvexWedge) {
                Vector3d dc0 = cut0 - vPos;
                Vector3d dc1 = cut1 - vPos;
                double wTol = -1e-12 * maxD;
                if (dc0.Cross(d1Out).Dot(face.Normal) < wTol || d0Out.Cross(dc0).Dot(face.Normal) < wTol ||
                    dc1.Cross(d1Out).Dot(face.Normal) < wTol || d0Out.Cross(dc1).Dot(face.Normal) < wTol) {
                    cutFailed = true;
                    return p0;
                }
            }
            usedCut = true;
            return 0.5 * (cut0 + cut1);
        }

        // Exact 2D simplicity certificate (§4.4 item 2) using ExactPredicates.Orient2d.
        static bool IsSimpleCCWPolygon2D(IReadOnlyList<Vector2d> pts, out string failReason)
        {
            failReason = "";
            int n = pts.Count;
            if (n < 3) {
                failReason = "fewer than 3 vertices";
                return false;
            }

            // Duplicate vertices and zero-length edges.
            for (int i = 0; i < n; ++i) {
                if (!pts[i].IsFinite) {
                    failReason = "non-finite projected vertex";
                    return false;
                }
                for (int j = i + 1; j < n; ++j) {
                    if (pts[i].x == pts[j].x && pts[i].y == pts[j].y) {
                        failReason = "duplicate projected vertices";
                        return false;
                    }
                }
            }

            // Adjacent 180-degree foldbacks.
            for (int i = 0; i < n; ++i) {
                Vector2d prev = pts[(i + n - 1) % n];
                Vector2d curr = pts[i];
                Vector2d next = pts[(i + 1) % n];
                if (ExactPredicates.Orient2d(prev, curr, next) == 0) {
                    Vector2d d0 = prev - curr;
                    Vector2d d1 = next - curr;
                    if (d0.x * d1.x + d0.y * d1.y > 0.0) {
                        failReason = "180-degree adjacent foldback";
                        return false;
                    }
                }
            }

            // Non-adjacent segment intersection or closed-segment touch/overlap.
            for (int i = 0; i < n; ++i) {
                Vector2d a = pts[i];
                Vector2d b = pts[(i + 1) % n];
                for (int j = i + 2; j < n; ++j) {
                    if (i == 0 && j == n - 1)
                        continue;
                    Vector2d c = pts[j];
                    Vector2d d = pts[(j + 1) % n];
                    if (SegmentsIntersectClosed2D(a, b, c, d)) {
                        failReason = "self-intersecting or touching edges";
                        return false;
                    }
                }
            }

            // Strictly positive CCW signed area (scaled for robustness).
            double area2 = SignedArea2(pts);
            if (!(area2 > 0.0) || !MathUtil.IsFinite(area2)) {
                failReason = "non-positive CCW signed area";
                return false;
            }
            return true;
        }

        static double SignedArea2(IReadOnlyList<Vector2d> pts)
        {
            int n = pts.Count;
            double ox = pts[0].x, oy = pts[0].y;
            double sum = 0.0;
            for (int i = 1; i < n - 1; ++i) {
                double ax = pts[i].x - ox, ay = pts[i].y - oy;
                double bx = pts[i + 1].x - ox, by = pts[i + 1].y - oy;
                sum += ax * by - ay * bx;
            }
            return sum;
        }

        static bool SegmentsIntersectClosed2D(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            // Fast bounding-box reject.
            if (Math.Max(a.x, b.x) < Math.Min(c.x, d.x) || Math.Max(c.x, d.x) < Math.Min(a.x, b.x) ||
                Math.Max(a.y, b.y) < Math.Min(c.y, d.y) || Math.Max(c.y, d.y) < Math.Min(a.y, b.y))
                return false;

            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);

            if (o1 != o2 && o3 != o4)
                return true;
            if (o1 == 0 && OnSegmentClosed2D(a, b, c)) return true;
            if (o2 == 0 && OnSegmentClosed2D(a, b, d)) return true;
            if (o3 == 0 && OnSegmentClosed2D(c, d, a)) return true;
            if (o4 == 0 && OnSegmentClosed2D(c, d, b)) return true;
            return false;
        }

        static bool OnSegmentClosed2D(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static bool PointInPolygon2D(IReadOnlyList<Vector2d> poly, Vector2d p, out bool onBoundary)
        {
            onBoundary = false;
            bool inside = false;
            int n = poly.Count;
            for (int i = 0, j = n - 1; i < n; j = i++) {
                Vector2d pi = poly[i], pj = poly[j];
                if (ExactPredicates.Orient2d(pj, pi, p) == 0 && OnSegmentClosed2D(pj, pi, p)) {
                    onBoundary = true;
                    return false;
                }
                bool piAbove = pi.y > p.y;
                bool pjAbove = pj.y > p.y;
                if (piAbove != pjAbove) {
                    int o = piAbove
                        ? ExactPredicates.Orient2d(pj, pi, p)
                        : ExactPredicates.Orient2d(pi, pj, p);
                    if (o > 0)
                        inside = !inside;
                }
            }
            return inside;
        }

        static bool PointStrictlyInsideFace2D(CoplanarFace face, Vector2d p2)
        {
            int insideCount = 0;
            Vector2d[][] loops = face.ProjectedBoundaryLoops;
            for (int li = 0; li < loops.Length; ++li) {
                if (PointInPolygon2D(loops[li], p2, out bool onBoundary)) {
                    insideCount++;
                } else if (onBoundary) {
                    return false;
                }
            }
            return (insideCount & 1) == 1;
        }

        // Floater (2003) mean-value coordinate weights (with cancellation-free algebraic half-angle tan).
        static bool TryComputeMeanValueWeights(
            IReadOnlyList<Vector2d> ring,
            Vector2d q,
            double[] weights,
            out int edgeHitA,
            out int edgeHitB,
            out double edgeHitT)
        {
            edgeHitA = -1;
            edgeHitB = -1;
            edgeHitT = 0.0;
            int n = ring.Count;
            var d = new double[n];
            var vec = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                vec[i] = ring[i] - q;
                d[i] = Math.Sqrt(vec[i].x * vec[i].x + vec[i].y * vec[i].y);
                if (d[i] == 0.0) {
                    for (int k = 0; k < n; ++k) weights[k] = 0.0;
                    weights[i] = 1.0;
                    return true;
                }
            }

            var tanHalf = new double[n];
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                double denomD = d[i] * d[j];
                double cosA = (vec[i].x * vec[j].x + vec[i].y * vec[j].y) / denomD;
                double sinA = (vec[i].x * vec[j].y - vec[i].y * vec[j].x) / denomD;
                double onePlusCos = 1.0 + cosA;
                if (onePlusCos <= 1e-15) {
                    // Collinear strictly on boundary segment (i, j) -> exact linear interpolation.
                    edgeHitA = i;
                    edgeHitB = j;
                    edgeHitT = d[i] / (d[i] + d[j]);
                    return false;
                }
                tanHalf[i] = sinA / onePlusCos;
                if (!MathUtil.IsFinite(tanHalf[i]))
                    return false;
            }

            double sumW = 0.0;
            for (int i = 0; i < n; ++i) {
                int prev = (i + n - 1) % n;
                double wi = (tanHalf[prev] + tanHalf[i]) / d[i];
                if (!MathUtil.IsFinite(wi))
                    return false;
                weights[i] = wi;
                sumW += wi;
            }
            if (!(Math.Abs(sumW) > 0.0) || !MathUtil.IsFinite(sumW))
                return false;
            for (int i = 0; i < n; ++i)
                weights[i] /= sumW;
            return true;
        }

        static bool TryFindCommonRollingSphere(
            Vector3d vPos,
            in SelectedEdgeData e0,
            in SelectedEdgeData e1,
            in SelectedEdgeData e2,
            MeshEdgeBevelOptions options,
            out Vector3d sphereCenter,
            out double sphereRadius)
        {
            sphereCenter = Vector3d.Zero;
            sphereRadius = 0.0;
            bool eligibleProfile = options.Profile == BevelProfile.CircularArc ||
                (options.Profile == BevelProfile.SuperEllipse && options.SuperEllipseExponent == 2.0 &&
                 Math.Abs(e0.EHat.Dot(e1.EHat)) < 1e-9 && Math.Abs(e1.EHat.Dot(e2.EHat)) < 1e-9 && Math.Abs(e2.EHat.Dot(e0.EHat)) < 1e-9);
            if (!eligibleProfile)
                return false;
            if (e0.Sign != e1.Sign || e1.Sign != e2.Sign)
                return false;
            double maxR = Math.Max(e0.Radius, Math.Max(e1.Radius, e2.Radius));
            if (!(maxR > 0.0))
                return false;
            if (Math.Abs(e0.Radius - e1.Radius) > PointMergeRelTol * maxR ||
                Math.Abs(e1.Radius - e2.Radius) > PointMergeRelTol * maxR ||
                Math.Abs(e2.Radius - e0.Radius) > PointMergeRelTol * maxR)
                return false;

            Vector3d c0 = vPos + e0.Setback * e0.TanL - (e0.Sign * e0.Radius) * e0.NL;
            Vector3d c1 = vPos + e1.Setback * e1.TanL - (e1.Sign * e1.Radius) * e1.NL;
            Vector3d c2 = vPos + e2.Setback * e2.TanL - (e2.Sign * e2.Radius) * e2.NL;

            if (!TryIntersectLines3D(c0, e0.EHat, c1, e1.EHat, out Vector3d o01, out double g01)) return false;
            if (!TryIntersectLines3D(c1, e1.EHat, c2, e2.EHat, out Vector3d o12, out double g12)) return false;
            if (!TryIntersectLines3D(c2, e2.EHat, c0, e0.EHat, out Vector3d o20, out double g20)) return false;

            double tol = PointMergeRelTol * maxR;
            if (g01 > tol || g12 > tol || g20 > tol) return false;
            if (ScaledLength(o01 - o12) > tol || ScaledLength(o12 - o20) > tol || ScaledLength(o20 - o01) > tol) return false;

            sphereCenter = (o01 + o12 + o20) / 3.0;
            sphereRadius = (e0.Radius + e1.Radius + e2.Radius) / 3.0;
            return sphereCenter.IsFinite && MathUtil.IsFinite(sphereRadius) && sphereRadius > 0.0;
        }

        static bool TryFindCommonRollingSphereN(
            Vector3d vPos,
            VertexStar star,
            SelectedEdgeData[] edgeData,
            MeshEdgeBevelOptions options,
            IReadOnlyList<Vector3d> boundaryPts,
            out Vector3d sphereCenter,
            out double sphereRadius)
        {
            sphereCenter = Vector3d.Zero;
            sphereRadius = 0.0;
            int n = star.SelectedEdgeIndices.Length;
            if (n < 3)
                return false;
            if (options.Profile != BevelProfile.CircularArc) {
                if (!(options.Profile == BevelProfile.SuperEllipse && options.SuperEllipseExponent == 2.0))
                    return false;
                for (int i = 0; i < n; ++i) {
                    for (int j = i + 1; j < n; ++j) {
                        if (Math.Abs(edgeData[star.SelectedEdgeIndices[i]].EHat.Dot(edgeData[star.SelectedEdgeIndices[j]].EHat)) >= 1e-9)
                            return false;
                    }
                }
            }
            ref readonly SelectedEdgeData e0 = ref edgeData[star.SelectedEdgeIndices[0]];
            double maxR = e0.Radius;
            for (int i = 1; i < n; ++i) {
                ref readonly SelectedEdgeData ei = ref edgeData[star.SelectedEdgeIndices[i]];
                if (ei.Sign != e0.Sign) return false;
                maxR = Math.Max(maxR, ei.Radius);
            }
            if (!(maxR > 0.0)) return false;
            double rTol = PointMergeRelTol * maxR;
            for (int i = 0; i < n; ++i) {
                if (Math.Abs(edgeData[star.SelectedEdgeIndices[i]].Radius - e0.Radius) > rTol)
                    return false;
            }
            ref readonly SelectedEdgeData e1 = ref edgeData[star.SelectedEdgeIndices[1]];
            Vector3d c0 = vPos + e0.Setback * e0.TanL - (e0.Sign * e0.Radius) * e0.NL;
            Vector3d c1 = vPos + e1.Setback * e1.TanL - (e1.Sign * e1.Radius) * e1.NL;
            if (!TryIntersectLines3D(c0, e0.EHat, c1, e1.EHat, out Vector3d center, out double gap) || gap > rTol)
                return false;

            double rad = e0.Radius;
            double bTol = 1e-6 * rad;
            for (int i = 0; i < boundaryPts.Count; ++i) {
                double d = ScaledLength(boundaryPts[i] - center);
                if (Math.Abs(d - rad) > bTol)
                    return false;
            }
            sphereCenter = center;
            sphereRadius = rad;
            return true;
        }
    }
}
