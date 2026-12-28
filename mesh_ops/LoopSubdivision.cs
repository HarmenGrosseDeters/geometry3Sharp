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

        /// <summary> When true, projects final vertices onto the Loop limit surface. Exact except at vertices where a single crease ends, and only if every finite sharpness is at most <see cref="Levels"/>. </summary>
        public bool ProjectToLimitSurface = false;

        /// <summary> When true, interpolates UVs and vertex colors, propagates triangle groups, and computes analytic limit normals when present on <see cref="Input"/> (same exactness conditions as <see cref="ProjectToLimitSurface"/>). Pinned boundary, crease, and corner vertices receive a single area-weighted average corner normal. </summary>
        public bool PreserveAttributes = true;

        /// <summary> Maximum allowed triangle count before allocating each subdivision level. Must be positive. </summary>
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
        /// If both <see cref="SetCrease"/> and <see cref="SetCreaseEdge"/> target the same edge, the larger sharpness is used (<see cref="Math.Max(double, double)"/>).
        /// Configured creases persist on this instance across <see cref="Input"/> changes until cleared with <see cref="ClearCreases"/>.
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
        /// If both <see cref="SetCrease"/> and <see cref="SetCreaseEdge"/> target the same edge, the larger sharpness is used (<see cref="Math.Max(double, double)"/>).
        /// Configured creases persist on this instance across <see cref="Input"/> changes until cleared with <see cref="ClearCreases"/>.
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
            if (MaxOutputTriangles <= 0)
                return Fail(SubdivisionStatus.InvalidInput, "MaxOutputTriangles must be positive.");
            if (Input.VertexCount == 0 || Input.TriangleCount == 0)
                return Fail(SubdivisionStatus.InvalidInput, "Input mesh must contain at least one vertex and one triangle.");

            foreach (KeyValuePair<long, double> kv in vertexCreases) {
                if (!SubdivisionHelpers.IsValidSharpness(kv.Value))
                    return Fail(SubdivisionStatus.InvalidInput, "Crease sharpness must be non-negative and not NaN.");
                int a = (int)(kv.Key >> 32);
                int b = (int)(uint)kv.Key;
                if (a < 0 || b < 0 || a == b)
                    return Fail(SubdivisionStatus.InvalidInput, "Crease vertex indices must be non-negative and distinct.");
                if (a >= Input.MaxVertexID || b >= Input.MaxVertexID || !Input.IsVertex(a) || !Input.IsVertex(b) || Input.FindEdge(a, b) == DMesh3.InvalidID)
                    return Fail(SubdivisionStatus.InvalidInput, $"Crease vertex pair ({a}, {b}) does not form an edge in the input mesh.");
            }
            foreach (KeyValuePair<int, double> kv in edgeCreases) {
                if (!SubdivisionHelpers.IsValidSharpness(kv.Value))
                    return Fail(SubdivisionStatus.InvalidInput, "Crease sharpness must be non-negative and not NaN.");
                if (kv.Key < 0 || !Input.IsEdge(kv.Key))
                    return Fail(SubdivisionStatus.InvalidInput, $"Crease edge ID {kv.Key} does not exist in the input mesh.");
            }

            if (Input.TriangleCount > MaxOutputTriangles)
                return Fail(SubdivisionStatus.FaceLimitExceeded, $"Input triangle count {Input.TriangleCount} exceeds MaxOutputTriangles {MaxOutputTriangles}.");
            if (3L * Input.TriangleCount > int.MaxValue)
                return Fail(SubdivisionStatus.FaceLimitExceeded, "Input triangle index buffer exceeds 32-bit indexing capacity.");

            bool keepGroups = PreserveAttributes && Input.HasTriangleGroups;
            bool keepUVs = PreserveAttributes && Input.HasVertexUVs;
            bool keepColors = PreserveAttributes && Input.HasVertexColors;
            bool keepNormals = PreserveAttributes && Input.HasVertexNormals;

            TriLevel? level = BuildInitialLevel(
                Input, keepGroups, keepUVs, keepColors,
                out Vector3d localOrigin, out double scaleFromLocal, out bool[] referenced,
                out SubdivisionStatus buildStatus, out string buildError);
            if (level == null)
                return Fail(buildStatus, buildError);

            // Pre-check projected counts across all requested levels before allocating any subdivided level.
            {
                long projNv = level.VertexCount;
                long projNt = level.TriCount;
                long projNe = level.EdgeCount;
                for (int lvl = 0; lvl < Levels; ++lvl) {
                    long nextNt = 4L * projNt;
                    long nextNv = projNv + projNe;
                    long nextNe = 2L * projNe + 3L * projNt;
                    long nextCorners = 3L * nextNt;
                    long nextRingEntries = 2L * nextNe;
                    if (nextNt > MaxOutputTriangles)
                        return Fail(SubdivisionStatus.FaceLimitExceeded, $"Subdivision level {lvl + 1} would produce {nextNt} triangles, exceeding MaxOutputTriangles {MaxOutputTriangles}.");
                    if (nextNv > int.MaxValue || nextNt > int.MaxValue || nextNe > int.MaxValue || nextCorners > int.MaxValue || nextRingEntries > int.MaxValue)
                        return Fail(SubdivisionStatus.FaceLimitExceeded, $"Subdivision level {lvl + 1} exceeds 32-bit indexing capacity.");
                    projNv = nextNv;
                    projNt = nextNt;
                    projNe = nextNe;
                }
            }

            for (int lvl = 0; lvl < Levels; ++lvl) {
                if (Cancellation.IsCancellationRequested)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during subdivision.");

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

            DMesh3? output = BuildOutputMesh(level, localOrigin, scaleFromLocal, referenced, keepGroups, keepUVs, keepColors, limitNormals, out string outError);
            if (output == null)
                return Fail(SubdivisionStatus.InvalidInput, outError);

            Result = output;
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

        private TriLevel? BuildInitialLevel(
            DMesh3 input, bool keepGroups, bool keepUVs, bool keepColors,
            out Vector3d localOrigin, out double scaleFromLocal, out bool[] referenced,
            out SubdivisionStatus status, out string error)
        {
            localOrigin = Vector3d.Zero;
            scaleFromLocal = 1.0;
            referenced = Array.Empty<bool>();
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
                    if (!MathUtil.IsFinite(uv.x) || !MathUtil.IsFinite(uv.y)) {
                        status = SubdivisionStatus.InvalidInput;
                        error = $"Vertex {vid} has non-finite UV coordinates.";
                        return null;
                    }
                    uvs[writeV] = new Vector2d(uv.x, uv.y);
                }
                if (colors != null) {
                    Vector3f c = input.GetVertexColor(vid);
                    if (!MathUtil.IsFinite(c.x) || !MathUtil.IsFinite(c.y) || !MathUtil.IsFinite(c.z)) {
                        status = SubdivisionStatus.InvalidInput;
                        error = $"Vertex {vid} has non-finite color values.";
                        return null;
                    }
                    colors[writeV] = new Vector3d(c.x, c.y, c.z);
                }
                writeV++;
            }

            // Determine face-referenced vertices before computing local origin/scale so isolated vertices do not skew the frame.
            referenced = new bool[nv];
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                if (t.a >= 0 && t.a < maxVid && oldToNew[t.a] >= 0) referenced[oldToNew[t.a]] = true;
                if (t.b >= 0 && t.b < maxVid && oldToNew[t.b] >= 0) referenced[oldToNew[t.b]] = true;
                if (t.c >= 0 && t.c < maxVid && oldToNew[t.c] >= 0) referenced[oldToNew[t.c]] = true;
            }
            SubdivisionHelpers.ComputeLocalFrame(verts, referenced, out localOrigin, out double scaleToLocal, out scaleFromLocal);
            if (localOrigin != Vector3d.Zero || scaleToLocal != 1.0) {
                for (int i = 0; i < nv; ++i) {
                    if (!referenced[i])
                        continue;
                    Vector3d p = verts[i];
                    if (localOrigin != Vector3d.Zero)
                        p -= localOrigin;
                    if (scaleToLocal != 1.0)
                        p *= scaleToLocal;
                    verts[i] = p;
                }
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
            long totalEntriesLong = 0;
            for (int v = 0; v < nv; ++v) {
                if (totalEntriesLong > int.MaxValue) {
                    status = SubdivisionStatus.FaceLimitExceeded;
                    error = "Vertex ring table exceeds 32-bit indexing capacity.";
                    return false;
                }
                ringOffsets[v] = (int)totalEntriesLong;
                totalEntriesLong += vertEdgeDeg[v];
            }
            if (totalEntriesLong > int.MaxValue) {
                status = SubdivisionStatus.FaceLimitExceeded;
                error = "Vertex ring table exceeds 32-bit indexing capacity.";
                return false;
            }
            int totalEntries = (int)totalEntriesLong;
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
            if (isBoundary && (BoundaryMode == SubdivisionBoundaryMode.PinAll || (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)))
                return;

            SubdivisionHelpers.CreaseInfo info = SubdivisionHelpers.ClassifyCreases(
                level.VertRingEdges, level.VertRingNbrs, level.EdgeIsBoundary, level.EdgeSharpness, rStart, rEnd);
            if (info.HardCount >= 3)
                return;

            if (info.HardCount == 2) {
                EvalCrease(level, outP, outUV, outCol, info.HardNbr0, info.HardNbr1, 0.125, 0.75, out Vector3d cp, out Vector2d cuv, out Vector3d cc);
                if (info.FracCount == 0) {
                    outP = cp; outUV = cuv; outCol = cc;
                    return;
                }
                double tb = info.FracSum / info.FracCount;
                BlendVertex(cp, cuv, cc, outP, outUV, outCol, tb, out outP, out outUV, out outCol);
                return;
            }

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

            ApplySoftCreaseRules(level, info, outP, outUV, outCol, pSmooth, uvSmooth, cSmooth, 0.125, 0.75, out outP, out outUV, out outCol);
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
            if (isBoundary && (BoundaryMode == SubdivisionBoundaryMode.PinAll || (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)))
                return;

            SubdivisionHelpers.CreaseInfo info = SubdivisionHelpers.ClassifyCreases(
                level.VertRingEdges, level.VertRingNbrs, level.EdgeIsBoundary, level.EdgeSharpness, rStart, rEnd);
            if (info.HardCount >= 3)
                return;

            if (info.HardCount == 2) {
                EvalCrease(level, outP, outUV, outCol, info.HardNbr0, info.HardNbr1, 1.0 / 6.0, 4.0 / 6.0, out Vector3d cp, out Vector2d cuv, out Vector3d cc);
                if (info.FracCount == 0) {
                    outP = cp; outUV = cuv; outCol = cc;
                    return;
                }
                double tb = info.FracSum / info.FracCount;
                BlendVertex(cp, cuv, cc, outP, outUV, outCol, tb, out outP, out outUV, out outCol);
                return;
            }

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

            ApplySoftCreaseRules(level, info, outP, outUV, outCol, pSmoothLim, uvSmoothLim, cSmoothLim, 1.0 / 6.0, 4.0 / 6.0, out outP, out outUV, out outCol);
        }

        private static void ApplySoftCreaseRules(
            TriLevel level, SubdivisionHelpers.CreaseInfo info,
            Vector3d pv, Vector2d uvv, Vector3d cv,
            Vector3d pSmooth, Vector2d uvSmooth, Vector3d cSmooth,
            double wNbr, double wSelf,
            out Vector3d outP, out Vector2d outUV, out Vector3d outCol)
        {
            if (info.HardCount == 1) {
                if (info.FracCount == 0) {
                    outP = pSmooth; outUV = uvSmooth; outCol = cSmooth;
                    return;
                }
                if (info.FracCount == 1) {
                    EvalCrease(level, pv, uvv, cv, info.HardNbr0, info.FracNbr0, wNbr, wSelf, out Vector3d cp, out Vector2d cuv, out Vector3d cc);
                    BlendVertex(pSmooth, uvSmooth, cSmooth, cp, cuv, cc, info.FracSum, out outP, out outUV, out outCol);
                    return;
                }
                double t = info.FracSum / info.FracCount;
                BlendVertex(pSmooth, uvSmooth, cSmooth, pv, uvv, cv, t, out outP, out outUV, out outCol);
                return;
            }

            if (info.FracCount <= 1) {
                outP = pSmooth; outUV = uvSmooth; outCol = cSmooth;
                return;
            }
            if (info.FracCount == 2) {
                EvalCrease(level, pv, uvv, cv, info.FracNbr0, info.FracNbr1, wNbr, wSelf, out Vector3d cp, out Vector2d cuv, out Vector3d cc);
                double t = 0.5 * info.FracSum;
                BlendVertex(pSmooth, uvSmooth, cSmooth, cp, cuv, cc, t, out outP, out outUV, out outCol);
                return;
            }
            double cornerT = info.FracSum / info.FracCount;
            BlendVertex(pSmooth, uvSmooth, cSmooth, pv, uvv, cv, cornerT, out outP, out outUV, out outCol);
        }

        private static void EvalCrease(
            TriLevel level, Vector3d pv, Vector2d uvv, Vector3d cv,
            int n0, int n1, double wNbr, double wSelf,
            out Vector3d cp, out Vector2d cuv, out Vector3d cc)
        {
            cp = wNbr * level.Verts[n0] + wSelf * pv + wNbr * level.Verts[n1];
            cuv = level.UVs != null ? wNbr * level.UVs[n0] + wSelf * uvv + wNbr * level.UVs[n1] : Vector2d.Zero;
            cc = level.Colors != null ? wNbr * level.Colors[n0] + wSelf * cv + wNbr * level.Colors[n1] : Vector3d.Zero;
        }

        private static void BlendVertex(
            Vector3d p0, Vector2d uv0, Vector3d c0,
            Vector3d p1, Vector2d uv1, Vector3d c1,
            double t,
            out Vector3d outP, out Vector2d outUV, out Vector3d outCol)
        {
            double s = 1.0 - t;
            outP = s * p0 + t * p1;
            outUV = s * uv0 + t * uv1;
            outCol = s * c0 + t * c1;
        }

        private Vector3d ComputeLimitNormal(TriLevel level, int v)
        {
            int rStart = level.VertRingOffsets[v];
            int rEnd = level.VertRingOffsets[v + 1];
            int n = rEnd - rStart;
            if (n < 2)
                return Vector3d.Zero;

            bool isBoundary = level.VertIsBoundary[v];
            if (isBoundary && (BoundaryMode == SubdivisionBoundaryMode.PinAll || (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)))
                return ComputeAverageCornerNormal(level, v, rStart, n);

            SubdivisionHelpers.CreaseInfo info = SubdivisionHelpers.ClassifyCreases(
                level.VertRingEdges, level.VertRingNbrs, level.EdgeIsBoundary, level.EdgeSharpness, rStart, rEnd);
            if (info.HardCount >= 3)
                return ComputeAverageCornerNormal(level, v, rStart, n);

            if (info.HardCount == 2) {
                if (!isBoundary)
                    return ComputeAverageCornerNormal(level, v, rStart, n);
                Vector3d nBnd = ComputeBoundaryLimitNormal(level, v, rStart, n);
                if (info.FracCount == 0)
                    return nBnd;
                Vector3d nCorner = ComputeAverageCornerNormal(level, v, rStart, n);
                double tb = info.FracSum / info.FracCount;
                return SubdivisionHelpers.SafeNormalize((1.0 - tb) * nBnd + tb * nCorner);
            }

            Vector3d nSmooth = ComputeSmoothInteriorLimitNormal(level, v, rStart, n);
            if (info.HardCount + info.FracCount <= 1)
                return nSmooth;

            Vector3d nAvg = ComputeAverageCornerNormal(level, v, rStart, n);
            double t = info.FracSum / info.FracCount;
            return SubdivisionHelpers.SafeNormalize((1.0 - t) * nSmooth + t * nAvg);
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
            Vector3d normal = SubdivisionHelpers.SafeCrossNormalize(t1, t2);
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
                // Use cot(theta/2) = cos(theta/2) / sin(theta/2) to avoid 1 - cos(theta) cancellation for large k.
                double theta = Math.PI / k;
                double c = CoreMath.Cos(theta);
                double s = CoreMath.Sin(theta);
                double lambdaS = 0.375 + 0.25 * c;
                double r1 = -0.125 * s;
                double r2 = -0.375 * CoreMath.Cos(0.5 * theta) / CoreMath.Sin(0.5 * theta);
                double m12 = 0.5 - lambdaS;
                double m21 = 0.75 - lambdaS;
                double det = 0.125 - m12 * m21;
                double beta = (0.125 * r2 - m21 * r1) / det;

                tIn = beta * (w0 + wk);
                for (int j = 1; j < k; ++j)
                    tIn += CoreMath.Sin(j * theta) * (level.Verts[level.VertRingNbrs[rStart + j]] - pv);
            }

            Vector3d normal = SubdivisionHelpers.SafeCrossNormalize(tAlong, tIn);
            return normal == Vector3d.Zero ? ComputeAverageCornerNormal(level, v, rStart, n) : normal;
        }

        private static Vector3d ComputeAverageCornerNormal(TriLevel level, int v, int rStart, int n)
        {
            Vector3d pv = level.Verts[v];
            double maxDist = 0.0;
            for (int j = 0; j < n; ++j) {
                Vector3d d = level.Verts[level.VertRingNbrs[rStart + j]] - pv;
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > maxDist)
                    maxDist = m;
            }
            if (maxDist == 0.0 || !MathUtil.IsFinite(maxDist))
                return Vector3d.Zero;

            double invMax = 1.0 / maxDist;
            Vector3d sum = Vector3d.Zero;
            int faces = level.VertIsBoundary[v] ? n - 1 : n;
            for (int j = 0; j < faces; ++j) {
                int jNext = (j + 1 == n) ? 0 : j + 1;
                Vector3d d0 = (level.Verts[level.VertRingNbrs[rStart + j]] - pv) * invMax;
                Vector3d d1 = (level.Verts[level.VertRingNbrs[rStart + jNext]] - pv) * invMax;
                sum += d0.Cross(d1);
            }
            return SubdivisionHelpers.SafeNormalize(sum);
        }

        private static DMesh3? BuildOutputMesh(
            TriLevel level, Vector3d localOrigin, double scaleFromLocal, bool[] referenced,
            bool keepGroups, bool keepUVs, bool keepColors, Vector3d[]? limitNormals, out string error)
        {
            error = "";
            var mesh = new DMesh3(limitNormals != null, keepColors, keepUVs, keepGroups);
            int nv = level.VertexCount;
            bool shift = localOrigin != Vector3d.Zero;
            bool rescale = scaleFromLocal != 1.0;
            for (int v = 0; v < nv; ++v) {
                Vector3d p = level.Verts[v];
                if (v >= referenced.Length || referenced[v]) {
                    if (rescale)
                        p *= scaleFromLocal;
                    if (shift)
                        p += localOrigin;
                }
                if (!p.IsFinite) {
                    error = $"Output vertex {v} has non-finite coordinates.";
                    return null;
                }
                mesh.AppendVertex(p);
                if (keepUVs && level.UVs != null) {
                    Vector2d uv = level.UVs[v];
                    if (!MathUtil.IsFinite(uv.x) || !MathUtil.IsFinite(uv.y)) {
                        error = $"Output vertex {v} has non-finite UV coordinates.";
                        return null;
                    }
                    mesh.SetVertexUV(v, new Vector2f((float)uv.x, (float)uv.y));
                }
                if (keepColors && level.Colors != null) {
                    Vector3d c = level.Colors[v];
                    if (!MathUtil.IsFinite(c.x) || !MathUtil.IsFinite(c.y) || !MathUtil.IsFinite(c.z)) {
                        error = $"Output vertex {v} has non-finite color values.";
                        return null;
                    }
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
