// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Implemented from:
//   C. Loop, "Smooth Subdivision Surfaces Based on Triangles", M.S. thesis, University of Utah, 1987.
//   T. DeRose, M. Kass, T. Truong, "Subdivision surfaces in character animation",
//     SIGGRAPH 1998, pp. 85-94.
//   H. Biermann, A. Levin, D. Zorin, "Piecewise smooth subdivision surfaces with normal control",
//     SIGGRAPH 2000, pp. 113-120.
#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary>
    /// Deterministic, crease-aware Loop subdivision on manifold <see cref="DMesh3"/> triangle meshes.
    /// Supports sparse input meshes, boundary modes, DeRose-Kass-Truong (1998) semi-sharp creases,
    /// exact limit-surface projection, analytic limit normals, and attribute propagation.
    /// </summary>
    public sealed class LoopSubdivision
    {
        /// <summary> Input triangle mesh. Never modified by <see cref="Compute"/>. </summary>
        public DMesh3? Input;

        /// <summary> Number of subdivision levels to apply. Must be non-negative. </summary>
        public int Levels = 1;

        /// <summary> Rule applied to boundary edges and vertices. </summary>
        public SubdivisionBoundaryMode BoundaryMode = SubdivisionBoundaryMode.Smooth;

        /// <summary> When true, projects final vertices onto the exact Loop limit surface. </summary>
        public bool ProjectToLimitSurface = false;

        /// <summary> When true, interpolates UVs and vertex colors, propagates triangle groups, and computes analytic limit normals when present on <see cref="Input"/>. </summary>
        public bool PreserveAttributes = true;

        /// <summary> Maximum allowed triangle count before allocating each subdivision level. </summary>
        public int MaxOutputTriangles = 4_000_000;

        /// <summary> Enables deterministic parallel execution above the internal work threshold. </summary>
        public bool UseParallel = true;

        /// <summary> Optional cancellation token checked between phases and inside large loops. </summary>
        public CancellationToken Cancellation = default;

        /// <summary> Outcome of the most recent <see cref="Compute"/> call. </summary>
        public SubdivisionStatus Status { get; private set; } = SubdivisionStatus.NotComputed;

        /// <summary> Diagnostic message describing failure when <see cref="Status"/> is not <see cref="SubdivisionStatus.Success"/>. </summary>
        public string Error { get; private set; } = "";

        /// <summary> Compact subdivided triangle mesh produced by the most recent successful <see cref="Compute"/> call. </summary>
        public DMesh3? Result { get; private set; }

        private readonly Dictionary<long, double> vertexCreases = new Dictionary<long, double>(EdgeKeyComparer.Instance);
        private readonly Dictionary<int, double> edgeCreases = new Dictionary<int, double>();

        /// <summary> Creates a new uninitialized Loop subdivision operator. </summary>
        public LoopSubdivision() { }

        /// <summary> Creates a new Loop subdivision operator for <paramref name="input"/>. </summary>
        public LoopSubdivision(DMesh3 input)
        {
            Input = input;
        }

        /// <summary>
        /// Sets the semi-sharp crease sharpness on the undirected edge identified by <see cref="Input"/> vertex IDs
        /// (<paramref name="v0"/>, <paramref name="v1"/>). A sharpness of <c>0</c> removes the crease;
        /// <see cref="double.PositiveInfinity"/> marks an infinitely sharp crease.
        /// Negative or NaN sharpness values cause <see cref="Compute"/> to return <see cref="SubdivisionStatus.InvalidInput"/>.
        /// </summary>
        public void SetCrease(int v0, int v1, double sharpness)
        {
            long key = SubdivisionHelpers.PackEdgeKey(v0, v1);
            if (sharpness == 0.0)
                vertexCreases.Remove(key);
            else
                vertexCreases[key] = sharpness;
        }

        /// <summary>
        /// Sets the semi-sharp crease sharpness on <see cref="Input"/> edge ID <paramref name="eid"/>.
        /// A sharpness of <c>0</c> removes the crease; <see cref="double.PositiveInfinity"/> marks an infinitely sharp crease.
        /// </summary>
        public void SetCreaseEdge(int eid, double sharpness)
        {
            if (sharpness == 0.0)
                edgeCreases.Remove(eid);
            else
                edgeCreases[eid] = sharpness;
        }

        /// <summary> Removes all configured vertex-pair and edge-ID crease sharpnesses. </summary>
        public void ClearCreases()
        {
            vertexCreases.Clear();
            edgeCreases.Clear();
        }

        /// <summary>
        /// Runs Loop subdivision according to the current settings.
        /// Safe to call repeatedly on the same instance; all output state is reset on entry.
        /// </summary>
        public bool Compute()
        {
            Status = SubdivisionStatus.NotComputed;
            Error = "";
            Result = null;

            if (Cancellation.IsCancellationRequested)
                return Fail(SubdivisionStatus.Cancelled, "Cancelled before starting subdivision.");

            if (Input == null)
                return Fail(SubdivisionStatus.InvalidInput, "Input mesh is null.");
            if (Levels < 0)
                return Fail(SubdivisionStatus.InvalidInput, "Levels must be non-negative.");
            if (MaxOutputTriangles < 0)
                return Fail(SubdivisionStatus.InvalidInput, "MaxOutputTriangles must be non-negative.");
            if (Input.VertexCount == 0 || Input.TriangleCount == 0)
                return Fail(SubdivisionStatus.InvalidInput, "Input mesh must contain at least one vertex and one triangle.");

            foreach (KeyValuePair<long, double> kv in vertexCreases) {
                if (!SubdivisionHelpers.IsValidSharpness(kv.Value))
                    return Fail(SubdivisionStatus.InvalidInput, "Crease sharpness must be non-negative and not NaN.");
                int a = (int)(kv.Key >> 32);
                int b = (int)(uint)kv.Key;
                if (a < 0 || b < 0 || a == b)
                    return Fail(SubdivisionStatus.InvalidInput, "Crease vertex indices must be non-negative and distinct.");
            }
            foreach (KeyValuePair<int, double> kv in edgeCreases) {
                if (!SubdivisionHelpers.IsValidSharpness(kv.Value))
                    return Fail(SubdivisionStatus.InvalidInput, "Crease sharpness must be non-negative and not NaN.");
                if (kv.Key < 0 || !Input.IsEdge(kv.Key))
                    return Fail(SubdivisionStatus.InvalidInput, $"Crease edge ID {kv.Key} does not exist in the input mesh.");
            }

            if (Input.TriangleCount > MaxOutputTriangles)
                return Fail(SubdivisionStatus.FaceLimitExceeded, $"Input triangle count {Input.TriangleCount} exceeds MaxOutputTriangles {MaxOutputTriangles}.");

            bool keepGroups = PreserveAttributes && Input.HasTriangleGroups;
            bool keepUVs = PreserveAttributes && Input.HasVertexUVs;
            bool keepColors = PreserveAttributes && Input.HasVertexColors;
            bool keepNormals = PreserveAttributes && Input.HasVertexNormals;

            TriLevel? level = BuildInitialLevel(Input, keepGroups, keepUVs, keepColors, out Vector3d localOrigin, out SubdivisionStatus buildStatus, out string buildError);
            if (level == null)
                return Fail(buildStatus, buildError);

            for (int lvl = 0; lvl < Levels; ++lvl) {
                if (Cancellation.IsCancellationRequested)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during subdivision.");

                long nextTris = 4L * level.TriCount;
                if (nextTris > MaxOutputTriangles || nextTris > int.MaxValue)
                    return Fail(SubdivisionStatus.FaceLimitExceeded, $"Subdivision level {lvl + 1} would produce {nextTris} triangles, exceeding MaxOutputTriangles {MaxOutputTriangles}.");

                bool needRingsOnChild = (lvl + 1 < Levels) || ProjectToLimitSurface || keepNormals;
                TriLevel? next = SubdivideOnce(level, needRingsOnChild, out SubdivisionStatus stepStatus, out string stepError);
                if (next == null)
                    return Fail(stepStatus, stepError);
                level = next;
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(SubdivisionStatus.Cancelled, "Cancelled before limit evaluation.");

            Vector3d[]? limitPos = null;
            Vector2d[]? limitUVs = null;
            Vector3d[]? limitColors = null;
            if (ProjectToLimitSurface) {
                limitPos = new Vector3d[level.VertexCount];
                if (level.UVs != null)
                    limitUVs = new Vector2d[level.VertexCount];
                if (level.Colors != null)
                    limitColors = new Vector3d[level.VertexCount];

                bool ok = SubdivisionHelpers.ForEachIndexCancellable(level.VertexCount, UseParallel, Cancellation, v => {
                    ComputeLimitVertex(level, v, out Vector3d p, out Vector2d uv, out Vector3d col);
                    limitPos[v] = p;
                    if (limitUVs != null)
                        limitUVs[v] = uv;
                    if (limitColors != null)
                        limitColors[v] = col;
                });
                if (!ok)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during limit surface projection.");
            }

            Vector3d[]? limitNormals = null;
            if (keepNormals) {
                limitNormals = new Vector3d[level.VertexCount];
                bool ok = SubdivisionHelpers.ForEachIndexCancellable(level.VertexCount, UseParallel, Cancellation, v => {
                    limitNormals[v] = ComputeLimitNormal(level, v);
                });
                if (!ok)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during limit normal computation.");
            }

            if (limitPos != null)
                level.Verts = limitPos;
            if (limitUVs != null)
                level.UVs = limitUVs;
            if (limitColors != null)
                level.Colors = limitColors;

            Result = BuildOutputMesh(level, localOrigin, keepGroups, keepUVs, keepColors, limitNormals);
            Status = SubdivisionStatus.Success;
            return true;
        }

        private bool Fail(SubdivisionStatus status, string message)
        {
            Status = status;
            Error = message;
            Result = null;
            return false;
        }

        private sealed class TriLevel
        {
            public int VertexCount;
            public int TriCount;
            public int EdgeCount;
            public Vector3d[] Verts = Array.Empty<Vector3d>();
            public Vector2d[]? UVs;
            public Vector3d[]? Colors;
            public int[] TriVerts = Array.Empty<int>();
            public int[] TriEdges = Array.Empty<int>();
            public int[]? TriGroups;
            public int[] EdgeV0 = Array.Empty<int>();
            public int[] EdgeV1 = Array.Empty<int>();
            public int[] EdgeF0 = Array.Empty<int>();
            public int[] EdgeF1 = Array.Empty<int>();
            public byte[] EdgeF0Dir = Array.Empty<byte>();
            public bool[] EdgeIsBoundary = Array.Empty<bool>();
            public double[] EdgeSharpness = Array.Empty<double>();
            public int[] VertRingOffsets = Array.Empty<int>();
            public int[] VertRingEdges = Array.Empty<int>();
            public int[] VertRingNbrs = Array.Empty<int>();
            public bool[] VertIsBoundary = Array.Empty<bool>();
        }

        private TriLevel? BuildInitialLevel(DMesh3 input, bool keepGroups, bool keepUVs, bool keepColors, out Vector3d localOrigin, out SubdivisionStatus status, out string error)
        {
            localOrigin = Vector3d.Zero;
            status = SubdivisionStatus.Success;
            error = "";

            int maxVid = input.MaxVertexID;
            int[] oldToNew = new int[maxVid];
            for (int i = 0; i < maxVid; ++i)
                oldToNew[i] = -1;

            int nv = input.VertexCount;
            Vector3d[] verts = new Vector3d[nv];
            Vector2d[]? uvs = keepUVs ? new Vector2d[nv] : null;
            Vector3d[]? colors = keepColors ? new Vector3d[nv] : null;

            int writeV = 0;
            foreach (int vid in input.VertexIndices()) {
                Vector3d p = input.GetVertex(vid);
                if (!p.IsFinite) {
                    status = SubdivisionStatus.InvalidInput;
                    error = $"Vertex {vid} has non-finite coordinates.";
                    return null;
                }
                oldToNew[vid] = writeV;
                verts[writeV] = p;
                if (uvs != null) {
                    Vector2f uv = input.GetVertexUV(vid);
                    uvs[writeV] = new Vector2d(uv.x, uv.y);
                }
                if (colors != null) {
                    Vector3f c = input.GetVertexColor(vid);
                    colors[writeV] = new Vector3d(c.x, c.y, c.z);
                }
                writeV++;
            }
            localOrigin = SubdivisionHelpers.ComputeLocalOrigin(verts);
            if (localOrigin != Vector3d.Zero) {
                for (int i = 0; i < nv; ++i)
                    verts[i] -= localOrigin;
            }

            // Build compact-keyed crease map combining vertex-pair and edge-ID creases.
            Dictionary<long, double>? compactCreases = null;
            if (vertexCreases.Count > 0 || edgeCreases.Count > 0) {
                compactCreases = new Dictionary<long, double>(vertexCreases.Count + edgeCreases.Count, EdgeKeyComparer.Instance);
                foreach (KeyValuePair<long, double> kv in vertexCreases) {
                    int oa = (int)(kv.Key >> 32);
                    int ob = (int)(uint)kv.Key;
                    if (oa >= maxVid || ob >= maxVid)
                        continue;
                    int na = oldToNew[oa];
                    int nb = oldToNew[ob];
                    if (na < 0 || nb < 0 || na == nb)
                        continue;
                    MergeCrease(compactCreases, SubdivisionHelpers.PackEdgeKey(na, nb), kv.Value);
                }
                foreach (KeyValuePair<int, double> kv in edgeCreases) {
                    Index2i ev = input.GetEdgeV(kv.Key);
                    int na = oldToNew[ev.a];
                    int nb = oldToNew[ev.b];
                    if (na < 0 || nb < 0 || na == nb)
                        continue;
                    MergeCrease(compactCreases, SubdivisionHelpers.PackEdgeKey(na, nb), kv.Value);
                }
            }

            int nt = input.TriangleCount;
            int[] triVerts = new int[nt * 3];
            int[] triEdges = new int[nt * 3];
            int[]? triGroups = keepGroups ? new int[nt] : null;

            var edgeMap = new Dictionary<long, int>(nt * 3 / 2 + 1, EdgeKeyComparer.Instance);
            var ev0 = new List<int>(nt * 3 / 2 + 1);
            var ev1 = new List<int>(nt * 3 / 2 + 1);
            var ef0 = new List<int>(nt * 3 / 2 + 1);
            var ef1 = new List<int>(nt * 3 / 2 + 1);
            var ef0Dir = new List<byte>(nt * 3 / 2 + 1);

            int f = 0;
            foreach (int tid in input.TriangleIndices()) {
                if ((f & 1023) == 0 && Cancellation.IsCancellationRequested) {
                    status = SubdivisionStatus.Cancelled;
                    error = "Cancelled while building input topology.";
                    return null;
                }
                Index3i t = input.GetTriangle(tid);
                int a = oldToNew[t.a];
                int b = oldToNew[t.b];
                int c = oldToNew[t.c];
                if (a < 0 || b < 0 || c < 0 || a == b || b == c || c == a) {
                    status = SubdivisionStatus.InvalidInput;
                    error = $"Triangle {tid} has invalid or repeated vertex indices.";
                    return null;
                }

                int o = f * 3;
                triVerts[o] = a;
                triVerts[o + 1] = b;
                triVerts[o + 2] = c;
                if (triGroups != null)
                    triGroups[f] = input.GetTriangleGroup(tid);

                for (int k = 0; k < 3; ++k) {
                    int u = triVerts[o + k];
                    int v = triVerts[o + (k == 2 ? 0 : k + 1)];
                    byte dir = u < v ? (byte)0 : (byte)1;
                    long key = SubdivisionHelpers.PackEdgeKey(u, v);
                    if (!edgeMap.TryGetValue(key, out int eid)) {
                        eid = ev0.Count;
                        edgeMap.Add(key, eid);
                        ev0.Add(u < v ? u : v);
                        ev1.Add(u < v ? v : u);
                        ef0.Add(f);
                        ef1.Add(-1);
                        ef0Dir.Add(dir);
                    } else {
                        if (ef1[eid] != -1) {
                            status = SubdivisionStatus.NonManifoldEdge;
                            error = $"Edge ({ev0[eid]}, {ev1[eid]}) is shared by more than two triangles.";
                            return null;
                        }
                        if (ef0Dir[eid] == dir) {
                            status = SubdivisionStatus.NonManifoldEdge;
                            error = $"Edge ({ev0[eid]}, {ev1[eid]}) is traversed in the same direction by triangles {ef0[eid]} and {f}.";
                            return null;
                        }
                        ef1[eid] = f;
                    }
                    triEdges[o + k] = eid;
                }
                f++;
            }

            int ne = ev0.Count;
            bool[] edgeIsBoundary = new bool[ne];
            double[] edgeSharpness = new double[ne];
            for (int e = 0; e < ne; ++e) {
                if (ef1[e] == -1) {
                    edgeIsBoundary[e] = true;
                    edgeSharpness[e] = double.PositiveInfinity;
                } else if (compactCreases != null && compactCreases.TryGetValue(SubdivisionHelpers.PackEdgeKey(ev0[e], ev1[e]), out double s)) {
                    edgeSharpness[e] = s;
                }
            }

            var level = new TriLevel {
                VertexCount = nv,
                TriCount = nt,
                EdgeCount = ne,
                Verts = verts,
                UVs = uvs,
                Colors = colors,
                TriVerts = triVerts,
                TriEdges = triEdges,
                TriGroups = triGroups,
                EdgeV0 = ev0.ToArray(),
                EdgeV1 = ev1.ToArray(),
                EdgeF0 = ef0.ToArray(),
                EdgeF1 = ef1.ToArray(),
                EdgeF0Dir = ef0Dir.ToArray(),
                EdgeIsBoundary = edgeIsBoundary,
                EdgeSharpness = edgeSharpness
            };

            if (!BuildRingsFromEdges(level, out status, out error))
                return null;
            return level;
        }

        private static void MergeCrease(Dictionary<long, double> map, long key, double sharpness)
        {
            if (map.TryGetValue(key, out double existing))
                map[key] = Math.Max(existing, sharpness);
            else
                map.Add(key, sharpness);
        }

        private bool BuildRingsFromEdges(TriLevel level, out SubdivisionStatus status, out string error)
        {
            status = SubdivisionStatus.Success;
            error = "";

            int nv = level.VertexCount;
            int nt = level.TriCount;
            int ne = level.EdgeCount;

            int[] nextV0 = new int[ne];
            int[] prevV0 = new int[ne];
            int[] nextV1 = new int[ne];
            int[] prevV1 = new int[ne];
            int[] outFaceV0 = new int[ne];
            int[] outFaceV1 = new int[ne];

            for (int e = 0; e < ne; ++e) {
                nextV0[e] = -1;
                prevV0[e] = -1;
                nextV1[e] = -1;
                prevV1[e] = -1;
                if (level.EdgeF0Dir[e] == 0) {
                    outFaceV0[e] = level.EdgeF0[e];
                    outFaceV1[e] = level.EdgeF1[e];
                } else {
                    outFaceV0[e] = level.EdgeF1[e];
                    outFaceV1[e] = level.EdgeF0[e];
                }
            }

            int[] vertFaceDeg = new int[nv];
            int[] triVerts = level.TriVerts;
            int[] triEdges = level.TriEdges;
            for (int f = 0; f < nt; ++f) {
                int o = f * 3;
                for (int k = 0; k < 3; ++k) {
                    int v = triVerts[o + k];
                    int outE = triEdges[o + k];
                    int prevE = triEdges[o + (k == 0 ? 2 : k - 1)];
                    vertFaceDeg[v]++;
                    if (level.EdgeV0[outE] == v)
                        nextV0[outE] = prevE;
                    else
                        nextV1[outE] = prevE;
                    if (level.EdgeV0[prevE] == v)
                        prevV0[prevE] = outE;
                    else
                        prevV1[prevE] = outE;
                }
            }

            int[] vertEdgeDeg = new int[nv];
            int[] firstEdge = new int[nv];
            int[] firstNbr = new int[nv];
            for (int v = 0; v < nv; ++v) {
                firstEdge[v] = -1;
                firstNbr[v] = int.MaxValue;
            }
            for (int e = 0; e < ne; ++e) {
                int a = level.EdgeV0[e];
                int b = level.EdgeV1[e];
                vertEdgeDeg[a]++;
                vertEdgeDeg[b]++;
                if (b < firstNbr[a]) {
                    firstNbr[a] = b;
                    firstEdge[a] = e;
                }
                if (a < firstNbr[b]) {
                    firstNbr[b] = a;
                    firstEdge[b] = e;
                }
            }

            int[] ringOffsets = new int[nv + 1];
            int totalEntries = 0;
            for (int v = 0; v < nv; ++v) {
                ringOffsets[v] = totalEntries;
                totalEntries += vertEdgeDeg[v];
            }
            ringOffsets[nv] = totalEntries;

            int[] ringEdges = new int[totalEntries];
            int[] ringNbrs = new int[totalEntries];
            bool[] vertIsBoundary = new bool[nv];

            for (int v = 0; v < nv; ++v) {
                if ((v & 1023) == 0 && Cancellation.IsCancellationRequested) {
                    status = SubdivisionStatus.Cancelled;
                    error = "Cancelled while building vertex rings.";
                    return false;
                }
                int edeg = vertEdgeDeg[v];
                int fdeg = vertFaceDeg[v];
                if (edeg == 0) {
                    if (fdeg != 0) {
                        status = SubdivisionStatus.NonManifoldEdge;
                        error = $"Vertex {v} has inconsistent adjacency.";
                        return false;
                    }
                    continue;
                }

                // Walk clockwise to find the unique boundary start edge on an open fan.
                int startE = firstEdge[v];
                int cur = startE;
                bool isBoundary = false;
                for (int step = 0; step < edeg; ++step) {
                    int prev = (level.EdgeV0[cur] == v) ? prevV0[cur] : prevV1[cur];
                    if (prev == -1) {
                        startE = cur;
                        isBoundary = true;
                        break;
                    }
                    if (prev == startE)
                        break;
                    cur = prev;
                }

                int write = ringOffsets[v];
                cur = startE;
                int visitedEdges = 0;
                int visitedFaces = 0;
                while (cur != -1 && visitedEdges < edeg) {
                    bool isV0 = (level.EdgeV0[cur] == v);
                    int outF = isV0 ? outFaceV0[cur] : outFaceV1[cur];
                    ringEdges[write + visitedEdges] = cur;
                    ringNbrs[write + visitedEdges] = isV0 ? level.EdgeV1[cur] : level.EdgeV0[cur];
                    visitedEdges++;
                    if (outF != -1)
                        visitedFaces++;
                    int next = isV0 ? nextV0[cur] : nextV1[cur];
                    if (next == startE)
                        break;
                    cur = next;
                }

                if (visitedEdges != edeg || visitedFaces != fdeg) {
                    status = SubdivisionStatus.NonManifoldEdge;
                    error = $"Vertex {v} is non-manifold (bowtie or disconnected fan).";
                    return false;
                }
                vertIsBoundary[v] = isBoundary;
            }

            level.VertRingOffsets = ringOffsets;
            level.VertRingEdges = ringEdges;
            level.VertRingNbrs = ringNbrs;
            level.VertIsBoundary = vertIsBoundary;
            return true;
        }

        private TriLevel? SubdivideOnce(TriLevel cur, bool buildChildRings, out SubdivisionStatus status, out string error)
        {
            status = SubdivisionStatus.Success;
            error = "";

            int nv = cur.VertexCount;
            int ne = cur.EdgeCount;
            int nt = cur.TriCount;

            int newNv = nv + ne;
            int newNt = nt * 4;
            int newNe = 2 * ne + 3 * nt;

            Vector3d[] newVerts = new Vector3d[newNv];
            Vector2d[]? newUVs = cur.UVs != null ? new Vector2d[newNv] : null;
            Vector3d[]? newColors = cur.Colors != null ? new Vector3d[newNv] : null;

            bool ok = SubdivisionHelpers.ForEachIndexCancellable(ne, UseParallel, Cancellation, e => {
                int v0 = cur.EdgeV0[e];
                int v1 = cur.EdgeV1[e];
                double s = cur.EdgeSharpness[e];
                bool sharp = cur.EdgeIsBoundary[e] || s >= 1.0;

                Vector3d pSharp = 0.5 * (cur.Verts[v0] + cur.Verts[v1]);
                if (sharp) {
                    newVerts[nv + e] = pSharp;
                } else {
                    int opp0 = GetTriOppositeVertex(cur, cur.EdgeF0[e], v0, v1);
                    int opp1 = GetTriOppositeVertex(cur, cur.EdgeF1[e], v0, v1);
                    Vector3d pSmooth = 0.375 * (cur.Verts[v0] + cur.Verts[v1]) + 0.125 * (cur.Verts[opp0] + cur.Verts[opp1]);
                    newVerts[nv + e] = s > 0.0 ? (1.0 - s) * pSmooth + s * pSharp : pSmooth;
                }

                if (newUVs != null && cur.UVs != null) {
                    Vector2d uvSharp = 0.5 * (cur.UVs[v0] + cur.UVs[v1]);
                    if (sharp) {
                        newUVs[nv + e] = uvSharp;
                    } else {
                        int opp0 = GetTriOppositeVertex(cur, cur.EdgeF0[e], v0, v1);
                        int opp1 = GetTriOppositeVertex(cur, cur.EdgeF1[e], v0, v1);
                        Vector2d uvSmooth = 0.375 * (cur.UVs[v0] + cur.UVs[v1]) + 0.125 * (cur.UVs[opp0] + cur.UVs[opp1]);
                        newUVs[nv + e] = s > 0.0 ? (1.0 - s) * uvSmooth + s * uvSharp : uvSmooth;
                    }
                }

                if (newColors != null && cur.Colors != null) {
                    Vector3d cSharp = 0.5 * (cur.Colors[v0] + cur.Colors[v1]);
                    if (sharp) {
                        newColors[nv + e] = cSharp;
                    } else {
                        int opp0 = GetTriOppositeVertex(cur, cur.EdgeF0[e], v0, v1);
                        int opp1 = GetTriOppositeVertex(cur, cur.EdgeF1[e], v0, v1);
                        Vector3d cSmooth = 0.375 * (cur.Colors[v0] + cur.Colors[v1]) + 0.125 * (cur.Colors[opp0] + cur.Colors[opp1]);
                        newColors[nv + e] = s > 0.0 ? (1.0 - s) * cSmooth + s * cSharp : cSmooth;
                    }
                }
            });
            if (!ok) {
                status = SubdivisionStatus.Cancelled;
                error = "Cancelled while computing edge points.";
                return null;
            }

            ok = SubdivisionHelpers.ForEachIndexCancellable(nv, UseParallel, Cancellation, v => {
                ComputeVertexPoint(cur, v, out Vector3d p, out Vector2d uv, out Vector3d col);
                newVerts[v] = p;
                if (newUVs != null)
                    newUVs[v] = uv;
                if (newColors != null)
                    newColors[v] = col;
            });
            if (!ok) {
                status = SubdivisionStatus.Cancelled;
                error = "Cancelled while computing vertex points.";
                return null;
            }

            int[] childTriVerts = new int[newNt * 3];
            int[] childTriEdges = new int[newNt * 3];
            int[]? childTriGroups = cur.TriGroups != null ? new int[newNt] : null;

            int[] childEv0 = new int[newNe];
            int[] childEv1 = new int[newNe];
            int[] childEf0 = new int[newNe];
            int[] childEf1 = new int[newNe];
            byte[] childEf0Dir = new byte[newNe];
            bool[] childEdgeBoundary = new bool[newNe];
            double[] childEdgeSharpness = new double[newNe];

            for (int e = 0; e < ne; ++e) {
                int ev = nv + e;
                bool isB = cur.EdgeIsBoundary[e];
                double nextS = SubdivisionHelpers.DecaySharpness(cur.EdgeSharpness[e]);
                int e0 = 2 * e;
                int e1 = e0 + 1;

                childEv0[e0] = cur.EdgeV0[e];
                childEv1[e0] = ev;
                childEf0[e0] = -1;
                childEf1[e0] = -1;
                childEdgeBoundary[e0] = isB;
                childEdgeSharpness[e0] = nextS;

                childEv0[e1] = cur.EdgeV1[e];
                childEv1[e1] = ev;
                childEf0[e1] = -1;
                childEf1[e1] = -1;
                childEdgeBoundary[e1] = isB;
                childEdgeSharpness[e1] = nextS;
            }

            // Emit 4 child triangles per parent triangle and wire child edge adjacency directly.
            for (int f = 0; f < nt; ++f) {
                if ((f & 1023) == 0 && Cancellation.IsCancellationRequested) {
                    status = SubdivisionStatus.Cancelled;
                    error = "Cancelled while building subdivided triangles.";
                    return null;
                }
                int po = f * 3;
                int v0 = cur.TriVerts[po];
                int v1 = cur.TriVerts[po + 1];
                int v2 = cur.TriVerts[po + 2];
                int e0 = cur.TriEdges[po];
                int e1 = cur.TriEdges[po + 1];
                int e2 = cur.TriEdges[po + 2];
                int m0 = nv + e0;
                int m1 = nv + e1;
                int m2 = nv + e2;

                int t0 = f * 4;
                int t1 = t0 + 1;
                int t2 = t0 + 2;
                int t3 = t0 + 3;

                if (childTriGroups != null && cur.TriGroups != null) {
                    int g = cur.TriGroups[f];
                    childTriGroups[t0] = g;
                    childTriGroups[t1] = g;
                    childTriGroups[t2] = g;
                    childTriGroups[t3] = g;
                }

                int se0v0 = (v0 == cur.EdgeV0[e0]) ? 2 * e0 : 2 * e0 + 1;
                int se0v1 = (v1 == cur.EdgeV0[e0]) ? 2 * e0 : 2 * e0 + 1;
                int se1v1 = (v1 == cur.EdgeV0[e1]) ? 2 * e1 : 2 * e1 + 1;
                int se1v2 = (v2 == cur.EdgeV0[e1]) ? 2 * e1 : 2 * e1 + 1;
                int se2v2 = (v2 == cur.EdgeV0[e2]) ? 2 * e2 : 2 * e2 + 1;
                int se2v0 = (v0 == cur.EdgeV0[e2]) ? 2 * e2 : 2 * e2 + 1;

                int ie0 = 2 * ne + po;
                int ie1 = ie0 + 1;
                int ie2 = ie0 + 2;

                int o0 = t0 * 3;
                childTriVerts[o0] = v0; childTriVerts[o0 + 1] = m0; childTriVerts[o0 + 2] = m2;
                childTriEdges[o0] = se0v0; childTriEdges[o0 + 1] = ie2; childTriEdges[o0 + 2] = se2v0;

                int o1 = t1 * 3;
                childTriVerts[o1] = m0; childTriVerts[o1 + 1] = v1; childTriVerts[o1 + 2] = m1;
                childTriEdges[o1] = se0v1; childTriEdges[o1 + 1] = se1v1; childTriEdges[o1 + 2] = ie0;

                int o2 = t2 * 3;
                childTriVerts[o2] = m2; childTriVerts[o2 + 1] = m1; childTriVerts[o2 + 2] = v2;
                childTriEdges[o2] = ie1; childTriEdges[o2 + 1] = se1v2; childTriEdges[o2 + 2] = se2v2;

                int o3 = t3 * 3;
                childTriVerts[o3] = m0; childTriVerts[o3 + 1] = m1; childTriVerts[o3 + 2] = m2;
                childTriEdges[o3] = ie0; childTriEdges[o3 + 1] = ie1; childTriEdges[o3 + 2] = ie2;

                // Split parent edges: v -> m has dir 0, m -> v has dir 1 (since v < nv <= m).
                AttachEdgeFace(childEf0, childEf1, childEf0Dir, se0v0, t0, 0);
                AttachEdgeFace(childEf0, childEf1, childEf0Dir, se0v1, t1, 1);
                AttachEdgeFace(childEf0, childEf1, childEf0Dir, se1v1, t1, 0);
                AttachEdgeFace(childEf0, childEf1, childEf0Dir, se1v2, t2, 1);
                AttachEdgeFace(childEf0, childEf1, childEf0Dir, se2v2, t2, 0);
                AttachEdgeFace(childEf0, childEf1, childEf0Dir, se2v0, t0, 1);

                // Interior child edges: t3 traverses m0->m1, m1->m2, m2->m0.
                SetInteriorEdge(childEv0, childEv1, childEf0, childEf1, childEf0Dir, ie0, m0, m1, t3, t1);
                SetInteriorEdge(childEv0, childEv1, childEf0, childEf1, childEf0Dir, ie1, m1, m2, t3, t2);
                SetInteriorEdge(childEv0, childEv1, childEf0, childEf1, childEf0Dir, ie2, m2, m0, t3, t0);
            }

            var child = new TriLevel {
                VertexCount = newNv,
                TriCount = newNt,
                EdgeCount = newNe,
                Verts = newVerts,
                UVs = newUVs,
                Colors = newColors,
                TriVerts = childTriVerts,
                TriEdges = childTriEdges,
                TriGroups = childTriGroups,
                EdgeV0 = childEv0,
                EdgeV1 = childEv1,
                EdgeF0 = childEf0,
                EdgeF1 = childEf1,
                EdgeF0Dir = childEf0Dir,
                EdgeIsBoundary = childEdgeBoundary,
                EdgeSharpness = childEdgeSharpness
            };

            if (buildChildRings && !BuildRingsFromEdges(child, out status, out error))
                return null;

            return child;
        }

        private static void AttachEdgeFace(int[] ef0, int[] ef1, byte[] ef0Dir, int eid, int face, byte dir)
        {
            if (ef0[eid] == -1) {
                ef0[eid] = face;
                ef0Dir[eid] = dir;
            } else {
                ef1[eid] = face;
            }
        }

        private static void SetInteriorEdge(int[] ev0, int[] ev1, int[] ef0, int[] ef1, byte[] ef0Dir, int eid, int a, int b, int f0, int f1)
        {
            if (a < b) {
                ev0[eid] = a;
                ev1[eid] = b;
                ef0Dir[eid] = 0;
            } else {
                ev0[eid] = b;
                ev1[eid] = a;
                ef0Dir[eid] = 1;
            }
            ef0[eid] = f0;
            ef1[eid] = f1;
        }

        private static int GetTriOppositeVertex(TriLevel level, int f, int a, int b)
        {
            int o = f * 3;
            int v0 = level.TriVerts[o];
            if (v0 != a && v0 != b) return v0;
            int v1 = level.TriVerts[o + 1];
            if (v1 != a && v1 != b) return v1;
            return level.TriVerts[o + 2];
        }

        private static double LoopBeta(int n)
        {
            if (n == 3)
                return 3.0 / 16.0;
            double c = 0.375 + 0.25 * CoreMath.Cos((2.0 * Math.PI) / n);
            return (0.625 - c * c) / n;
        }

        private void ComputeVertexPoint(TriLevel level, int v, out Vector3d outP, out Vector2d outUV, out Vector3d outCol)
        {
            int rStart = level.VertRingOffsets[v];
            int rEnd = level.VertRingOffsets[v + 1];
            int n = rEnd - rStart;
            outP = level.Verts[v];
            outUV = level.UVs != null ? level.UVs[v] : Vector2d.Zero;
            outCol = level.Colors != null ? level.Colors[v] : Vector3d.Zero;
            if (n == 0)
                return;

            bool isBoundary = level.VertIsBoundary[v];
            if (isBoundary) {
                if (BoundaryMode == SubdivisionBoundaryMode.PinAll)
                    return;
                if (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)
                    return;
            }

            ClassifySharpEdges(level, rStart, rEnd, out int sharpCount, out int sNbr0, out int sNbr1, out double sSum, out bool anyInfinite);
            if (sharpCount >= 3 && anyInfinite)
                return;

            double beta = n >= 2 ? LoopBeta(n) : 0.0;
            double selfW = 1.0 - n * beta;

            Vector3d pSmooth = selfW * outP;
            Vector2d uvSmooth = selfW * outUV;
            Vector3d cSmooth = selfW * outCol;
            if (!isBoundary) {
                for (int i = rStart; i < rEnd; ++i) {
                    int nbr = level.VertRingNbrs[i];
                    pSmooth += beta * level.Verts[nbr];
                    if (level.UVs != null)
                        uvSmooth += beta * level.UVs[nbr];
                    if (level.Colors != null)
                        cSmooth += beta * level.Colors[nbr];
                }
            }

            if (sharpCount <= 1) {
                outP = pSmooth;
                outUV = uvSmooth;
                outCol = cSmooth;
                return;
            }

            if (sharpCount == 2) {
                Vector3d pCrease = 0.125 * level.Verts[sNbr0] + 0.75 * outP + 0.125 * level.Verts[sNbr1];
                Vector2d uvCrease = level.UVs != null ? 0.125 * level.UVs[sNbr0] + 0.75 * outUV + 0.125 * level.UVs[sNbr1] : Vector2d.Zero;
                Vector3d cCrease = level.Colors != null ? 0.125 * level.Colors[sNbr0] + 0.75 * outCol + 0.125 * level.Colors[sNbr1] : Vector3d.Zero;
                double t = anyInfinite ? 1.0 : Math.Min(1.0, 0.5 * sSum);
                outP = t >= 1.0 ? pCrease : (1.0 - t) * pSmooth + t * pCrease;
                outUV = t >= 1.0 ? uvCrease : (1.0 - t) * uvSmooth + t * uvCrease;
                outCol = t >= 1.0 ? cCrease : (1.0 - t) * cSmooth + t * cCrease;
                return;
            }

            double cornerT = Math.Min(1.0, sSum / sharpCount);
            if (cornerT < 1.0) {
                outP = (1.0 - cornerT) * pSmooth + cornerT * outP;
                outUV = (1.0 - cornerT) * uvSmooth + cornerT * outUV;
                outCol = (1.0 - cornerT) * cSmooth + cornerT * outCol;
            }
        }

        private void ComputeLimitVertex(TriLevel level, int v, out Vector3d outP, out Vector2d outUV, out Vector3d outCol)
        {
            int rStart = level.VertRingOffsets[v];
            int rEnd = level.VertRingOffsets[v + 1];
            int n = rEnd - rStart;
            outP = level.Verts[v];
            outUV = level.UVs != null ? level.UVs[v] : Vector2d.Zero;
            outCol = level.Colors != null ? level.Colors[v] : Vector3d.Zero;
            if (n == 0)
                return;

            bool isBoundary = level.VertIsBoundary[v];
            if (isBoundary) {
                if (BoundaryMode == SubdivisionBoundaryMode.PinAll)
                    return;
                if (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)
                    return;
            }

            ClassifySharpEdges(level, rStart, rEnd, out int sharpCount, out int sNbr0, out int sNbr1, out double sSum, out bool anyInfinite);
            if (sharpCount >= 3 && anyInfinite)
                return;

            Vector3d pSmoothLim = outP;
            Vector2d uvSmoothLim = outUV;
            Vector3d cSmoothLim = outCol;
            if (!isBoundary && n >= 3) {
                // Exact left eigenvector of Loop's subdivision matrix: (3 V + 8 beta sum V_i) / (3 + 8 n beta).
                double wNbr = 8.0 * LoopBeta(n);
                double invDenom = 1.0 / (3.0 + n * wNbr);
                Vector3d sumP = Vector3d.Zero;
                Vector2d sumUV = Vector2d.Zero;
                Vector3d sumC = Vector3d.Zero;
                for (int i = rStart; i < rEnd; ++i) {
                    int nbr = level.VertRingNbrs[i];
                    sumP += level.Verts[nbr];
                    if (level.UVs != null)
                        sumUV += level.UVs[nbr];
                    if (level.Colors != null)
                        sumC += level.Colors[nbr];
                }
                pSmoothLim = (3.0 * outP + wNbr * sumP) * invDenom;
                if (level.UVs != null)
                    uvSmoothLim = (3.0 * outUV + wNbr * sumUV) * invDenom;
                if (level.Colors != null)
                    cSmoothLim = (3.0 * outCol + wNbr * sumC) * invDenom;
            }

            if (sharpCount <= 1) {
                outP = pSmoothLim;
                outUV = uvSmoothLim;
                outCol = cSmoothLim;
                return;
            }

            if (sharpCount == 2) {
                Vector3d pCreaseLim = (level.Verts[sNbr0] + 4.0 * outP + level.Verts[sNbr1]) / 6.0;
                Vector2d uvCreaseLim = level.UVs != null ? (level.UVs[sNbr0] + 4.0 * outUV + level.UVs[sNbr1]) / 6.0 : Vector2d.Zero;
                Vector3d cCreaseLim = level.Colors != null ? (level.Colors[sNbr0] + 4.0 * outCol + level.Colors[sNbr1]) / 6.0 : Vector3d.Zero;
                double t = anyInfinite ? 1.0 : Math.Min(1.0, 0.5 * sSum);
                outP = t >= 1.0 ? pCreaseLim : (1.0 - t) * pSmoothLim + t * pCreaseLim;
                outUV = t >= 1.0 ? uvCreaseLim : (1.0 - t) * uvSmoothLim + t * uvCreaseLim;
                outCol = t >= 1.0 ? cCreaseLim : (1.0 - t) * cSmoothLim + t * cCreaseLim;
                return;
            }

            double cornerT = Math.Min(1.0, sSum / sharpCount);
            if (cornerT < 1.0) {
                outP = (1.0 - cornerT) * pSmoothLim + cornerT * outP;
                outUV = (1.0 - cornerT) * uvSmoothLim + cornerT * outUV;
                outCol = (1.0 - cornerT) * cSmoothLim + cornerT * outCol;
            }
        }

        private static void ClassifySharpEdges(
            TriLevel level, int rStart, int rEnd,
            out int sharpCount, out int sNbr0, out int sNbr1, out double sSum, out bool anyInfinite)
        {
            sharpCount = 0;
            sNbr0 = -1;
            sNbr1 = -1;
            sSum = 0.0;
            anyInfinite = false;
            for (int i = rStart; i < rEnd; ++i) {
                int e = level.VertRingEdges[i];
                double s = level.EdgeSharpness[e];
                if (level.EdgeIsBoundary[e] || s > 0.0) {
                    if (sharpCount == 0)
                        sNbr0 = level.VertRingNbrs[i];
                    else if (sharpCount == 1)
                        sNbr1 = level.VertRingNbrs[i];
                    sharpCount++;
                    if (level.EdgeIsBoundary[e] || double.IsPositiveInfinity(s))
                        anyInfinite = true;
                    else
                        sSum += s;
                }
            }
        }

        private Vector3d ComputeLimitNormal(TriLevel level, int v)
        {
            int rStart = level.VertRingOffsets[v];
            int rEnd = level.VertRingOffsets[v + 1];
            int n = rEnd - rStart;
            if (n < 2)
                return Vector3d.Zero;

            bool isBoundary = level.VertIsBoundary[v];
            if (isBoundary) {
                if (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2) {
                    Vector3d pv = level.Verts[v];
                    Vector3d d0 = level.Verts[level.VertRingNbrs[rStart]] - pv;
                    Vector3d d1 = level.Verts[level.VertRingNbrs[rStart + 1]] - pv;
                    return SubdivisionHelpers.SafeNormalize(d0.Cross(d1));
                }
                return ComputeBoundaryLimitNormal(level, v, rStart, n);
            }

            ClassifySharpEdges(level, rStart, rEnd, out int sharpCount, out _, out _, out double sSum, out bool anyInfinite);
            Vector3d nSmooth = ComputeSmoothInteriorLimitNormal(level, v, rStart, n);
            if (sharpCount <= 1)
                return nSmooth;

            Vector3d nAvg = ComputeAverageCornerNormal(level, v, rStart, n);
            if (anyInfinite)
                return nAvg;
            double meanS = sSum / sharpCount;
            if (meanS >= 1.0)
                return nAvg;
            return SubdivisionHelpers.SafeNormalize((1.0 - meanS) * nSmooth + meanS * nAvg);
        }

        private static Vector3d ComputeSmoothInteriorLimitNormal(TriLevel level, int v, int rStart, int n)
        {
            if (n < 3)
                return ComputeAverageCornerNormal(level, v, rStart, n);

            // Subtract pv so weights summing to 0 do not cancel at large world offsets (e.g. UTM).
            Vector3d pv = level.Verts[v];
            double theta = (2.0 * Math.PI) / n;
            Vector3d t1 = Vector3d.Zero;
            Vector3d t2 = Vector3d.Zero;
            for (int i = 0; i < n; ++i) {
                Vector3d p = level.Verts[level.VertRingNbrs[rStart + i]] - pv;
                t1 += CoreMath.Cos(i * theta) * p;
                t2 += CoreMath.Sin(i * theta) * p;
            }
            Vector3d normal = SubdivisionHelpers.SafeNormalize(t1.Cross(t2));
            return normal == Vector3d.Zero ? ComputeAverageCornerNormal(level, v, rStart, n) : normal;
        }

        private static Vector3d ComputeBoundaryLimitNormal(TriLevel level, int v, int rStart, int n)
        {
            Vector3d pv = level.Verts[v];
            Vector3d w0 = level.Verts[level.VertRingNbrs[rStart]] - pv;
            Vector3d wk = level.Verts[level.VertRingNbrs[rStart + n - 1]] - pv;
            Vector3d tAlong = w0 - wk;
            int k = n - 1;

            Vector3d tIn;
            if (k == 1) {
                tIn = w0 + wk;
            } else if (k == 2) {
                tIn = level.Verts[level.VertRingNbrs[rStart + 1]] - pv;
            } else if (k == 3) {
                tIn = 2.0 * ((level.Verts[level.VertRingNbrs[rStart + 1]] - pv) + (level.Verts[level.VertRingNbrs[rStart + 2]] - pv)) - (w0 + wk);
            } else {
                // Biermann et al. (2000) exact across-boundary left eigenvector for k >= 4 incident triangles.
                double theta = Math.PI / k;
                double c = CoreMath.Cos(theta);
                double s = CoreMath.Sin(theta);
                double lambdaS = 0.375 + 0.25 * c;
                double r1 = -0.125 * s;
                double r2 = -0.375 * s / (1.0 - c);
                double m12 = 0.5 - lambdaS;
                double m21 = 0.75 - lambdaS;
                double det = 0.125 - m12 * m21;
                double beta = (0.125 * r2 - m21 * r1) / det;

                tIn = beta * (w0 + wk);
                for (int j = 1; j < k; ++j)
                    tIn += CoreMath.Sin(j * theta) * (level.Verts[level.VertRingNbrs[rStart + j]] - pv);
            }

            Vector3d normal = SubdivisionHelpers.SafeNormalize(tAlong.Cross(tIn));
            return normal == Vector3d.Zero ? ComputeAverageCornerNormal(level, v, rStart, n) : normal;
        }

        private static Vector3d ComputeAverageCornerNormal(TriLevel level, int v, int rStart, int n)
        {
            Vector3d pv = level.Verts[v];
            Vector3d sum = Vector3d.Zero;
            int faces = level.VertIsBoundary[v] ? n - 1 : n;
            for (int j = 0; j < faces; ++j) {
                int jNext = (j + 1 == n) ? 0 : j + 1;
                Vector3d d0 = level.Verts[level.VertRingNbrs[rStart + j]] - pv;
                Vector3d d1 = level.Verts[level.VertRingNbrs[rStart + jNext]] - pv;
                sum += d0.Cross(d1);
            }
            return SubdivisionHelpers.SafeNormalize(sum);
        }

        private static DMesh3 BuildOutputMesh(TriLevel level, Vector3d localOrigin, bool keepGroups, bool keepUVs, bool keepColors, Vector3d[]? limitNormals)
        {
            var mesh = new DMesh3(limitNormals != null, keepColors, keepUVs, keepGroups);
            int nv = level.VertexCount;
            bool shift = localOrigin != Vector3d.Zero;
            for (int v = 0; v < nv; ++v) {
                mesh.AppendVertex(shift ? level.Verts[v] + localOrigin : level.Verts[v]);
                if (keepUVs && level.UVs != null) {
                    Vector2d uv = level.UVs[v];
                    mesh.SetVertexUV(v, new Vector2f((float)uv.x, (float)uv.y));
                }
                if (keepColors && level.Colors != null) {
                    Vector3d c = level.Colors[v];
                    mesh.SetVertexColor(v, new Vector3f((float)c.x, (float)c.y, (float)c.z));
                }
                if (limitNormals != null) {
                    Vector3d n = limitNormals[v];
                    mesh.SetVertexNormal(v, new Vector3f((float)n.x, (float)n.y, (float)n.z));
                }
            }

            int nt = level.TriCount;
            for (int f = 0; f < nt; ++f) {
                int o = f * 3;
                int g = (keepGroups && level.TriGroups != null) ? level.TriGroups[f] : -1;
                mesh.AppendTriangle(level.TriVerts[o], level.TriVerts[o + 1], level.TriVerts[o + 2], g);
            }
            return mesh;
        }
    }
}
