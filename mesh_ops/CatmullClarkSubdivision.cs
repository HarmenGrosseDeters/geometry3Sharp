// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Implemented from:
//   E. Catmull, J. Clark, "Recursively generated B-spline surfaces on arbitrary topological meshes",
//     Computer-Aided Design 10(6):350-355, 1978.
//   M. Halstead, M. Kass, T. DeRose, "Efficient, fair interpolation using Catmull-Clark surfaces",
//     SIGGRAPH 1993, pp. 35-44.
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
    /// Deterministic, crease-aware Catmull-Clark subdivision on manifold <see cref="DPolyMesh"/> surfaces.
    /// Supports boundary modes, DeRose-Kass-Truong (1998) semi-sharp creases, exact Halstead (1993)
    /// limit-surface projection, and analytic limit normals.
    /// </summary>
    public sealed class CatmullClarkSubdivision
    {
        /// <summary> Input polygon mesh. Never modified by <see cref="Compute"/>. </summary>
        public DPolyMesh? Input;

        /// <summary> Number of subdivision levels to apply. Must be non-negative. </summary>
        public int Levels = 1;

        /// <summary> Rule applied to boundary edges and vertices. </summary>
        public SubdivisionBoundaryMode BoundaryMode = SubdivisionBoundaryMode.Smooth;

        /// <summary> When true, projects final vertices onto the Catmull-Clark limit surface. Exact except at vertices where a single crease ends, and only if every finite sharpness is at most <see cref="Levels"/>. </summary>
        public bool ProjectToLimitSurface = false;

        /// <summary> When true, computes analytic unit limit normals at every output vertex in <see cref="LimitNormals"/> (same exactness conditions as <see cref="ProjectToLimitSurface"/>). Pinned boundary, crease, and corner vertices receive a single area-weighted average corner normal. </summary>
        public bool ComputeLimitNormals = false;

        /// <summary> Maximum allowed face count before allocating each subdivision level. Must be positive. </summary>
        public int MaxOutputFaces = 2_000_000;

        /// <summary> Enables deterministic parallel execution above the internal work threshold. </summary>
        public bool UseParallel = true;

        /// <summary> Optional cancellation token checked between phases and inside large loops. </summary>
        public CancellationToken Cancellation = default;

        /// <summary> Outcome of the most recent <see cref="Compute"/> call. </summary>
        public SubdivisionStatus Status { get; private set; } = SubdivisionStatus.NotComputed;

        /// <summary> Diagnostic message describing failure when <see cref="Status"/> is not <see cref="SubdivisionStatus.Success"/>. </summary>
        public string Error { get; private set; } = "";

        /// <summary> Subdivided polygon mesh produced by the most recent successful <see cref="Compute"/> call. </summary>
        public DPolyMesh? Result { get; private set; }

        /// <summary>
        /// Analytic unit limit normals per output vertex when <see cref="ComputeLimitNormals"/> is true (zero vector if degenerate or isolated).
        /// Smooth interior and unpinned smooth boundary vertices use exact eigenbasis tangents; pinned boundary, crease, and corner vertices use the incident corner-normal average.
        /// </summary>
        public Vector3d[]? LimitNormals { get; private set; }

        private readonly Dictionary<long, double> creases = new Dictionary<long, double>(EdgeKeyComparer.Instance);

        /// <summary> Creates a new uninitialized Catmull-Clark subdivision operator. </summary>
        public CatmullClarkSubdivision() { }

        /// <summary> Creates a new Catmull-Clark subdivision operator for <paramref name="input"/>. </summary>
        public CatmullClarkSubdivision(DPolyMesh input)
        {
            Input = input;
        }

        /// <summary>
        /// Sets the semi-sharp crease sharpness on the undirected edge (<paramref name="v0"/>, <paramref name="v1"/>).
        /// A sharpness of <c>0</c> removes the crease; <see cref="double.PositiveInfinity"/> marks an infinitely sharp crease.
        /// Negative or NaN sharpness values cause <see cref="Compute"/> to return <see cref="SubdivisionStatus.InvalidInput"/>.
        /// Configured creases persist on this instance across <see cref="Input"/> changes until cleared with <see cref="ClearCreases"/>.
        /// </summary>
        public void SetCrease(int v0, int v1, double sharpness)
        {
            long key = SubdivisionHelpers.PackEdgeKey(v0, v1);
            if (sharpness == 0.0)
                creases.Remove(key);
            else
                creases[key] = sharpness;
        }

        /// <summary> Removes all configured crease sharpnesses. </summary>
        public void ClearCreases()
        {
            creases.Clear();
        }

        /// <summary>
        /// Runs Catmull-Clark subdivision according to the current settings.
        /// Safe to call repeatedly on the same instance; all output state is reset on entry.
        /// </summary>
        public bool Compute()
        {
            Status = SubdivisionStatus.NotComputed;
            Error = "";
            Result = null;
            LimitNormals = null;

            if (Cancellation.IsCancellationRequested)
                return Fail(SubdivisionStatus.Cancelled, "Cancelled before starting subdivision.");

            if (Input == null)
                return Fail(SubdivisionStatus.InvalidInput, "Input mesh is null.");
            if (Levels < 0)
                return Fail(SubdivisionStatus.InvalidInput, "Levels must be non-negative.");
            if (MaxOutputFaces <= 0)
                return Fail(SubdivisionStatus.InvalidInput, "MaxOutputFaces must be positive.");
            if (Input.VertexCount == 0 || Input.FaceCount == 0)
                return Fail(SubdivisionStatus.InvalidInput, "Input mesh must contain at least one vertex and one face.");

            foreach (KeyValuePair<long, double> kv in creases) {
                if (!SubdivisionHelpers.IsValidSharpness(kv.Value))
                    return Fail(SubdivisionStatus.InvalidInput, "Crease sharpness must be non-negative and not NaN.");
                int a = (int)(kv.Key >> 32);
                int b = (int)(uint)kv.Key;
                if (a < 0 || b < 0 || a == b)
                    return Fail(SubdivisionStatus.InvalidInput, "Crease vertex indices must be non-negative and distinct.");
            }

            if (Input.FaceCount > MaxOutputFaces)
                return Fail(SubdivisionStatus.FaceLimitExceeded, $"Input face count {Input.FaceCount} exceeds MaxOutputFaces {MaxOutputFaces}.");

            PolyLevel? level = BuildInitialLevel(Input, out Vector3d localOrigin, out double scaleFromLocal, out bool[] referenced, out SubdivisionStatus buildStatus, out string buildError);
            if (level == null)
                return Fail(buildStatus, buildError);

            // Pre-check projected counts across all requested levels before allocating any subdivided level.
            {
                long projNv = level.VertexCount;
                long projNf = level.FaceCount;
                long projNe = level.EdgeCount;
                long projCorners = level.FaceVerts.Length;
                for (int lvl = 0; lvl < Levels; ++lvl) {
                    long nextNf = projCorners;
                    long nextNv = projNv + projNe + projNf;
                    long nextNe = 2L * projNe + nextNf;
                    long nextCorners = 4L * nextNf;
                    long nextRingEntries = 2L * nextNe;
                    if (nextNf > MaxOutputFaces)
                        return Fail(SubdivisionStatus.FaceLimitExceeded, $"Subdivision level {lvl + 1} would produce {nextNf} faces, exceeding MaxOutputFaces {MaxOutputFaces}.");
                    if (nextNv > int.MaxValue || nextNv * 3L > int.MaxValue || nextNf + 1L > int.MaxValue || nextNe > int.MaxValue || nextCorners > int.MaxValue || nextRingEntries > int.MaxValue)
                        return Fail(SubdivisionStatus.FaceLimitExceeded, $"Subdivision level {lvl + 1} exceeds 32-bit indexing capacity.");
                    projNv = nextNv;
                    projNf = nextNf;
                    projNe = nextNe;
                    projCorners = nextCorners;
                }
            }

            for (int lvl = 0; lvl < Levels; ++lvl) {
                if (Cancellation.IsCancellationRequested)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during subdivision.");

                bool needRingsOnChild = (lvl + 1 < Levels) || ProjectToLimitSurface || ComputeLimitNormals;
                PolyLevel? next = SubdivideOnce(level, needRingsOnChild, out SubdivisionStatus stepStatus, out string stepError);
                if (next == null)
                    return Fail(stepStatus, stepError);
                level = next;
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(SubdivisionStatus.Cancelled, "Cancelled before limit evaluation.");

            // Precompute face centroids once when evaluating limit positions/normals on a level-0 n-gon mesh.
            if (!level.IsAllQuads && (ProjectToLimitSurface || ComputeLimitNormals)) {
                Vector3d[] centroids = new Vector3d[level.FaceCount];
                bool ok = SubdivisionHelpers.ForEachIndexCancellable(level.FaceCount, UseParallel, Cancellation, f => {
                    centroids[f] = ComputeFaceCentroid(level, f);
                });
                if (!ok)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled while computing face centroids.");
                level.FaceCentroids = centroids;
            }

            Vector3d[]? limitPositions = null;
            if (ProjectToLimitSurface) {
                limitPositions = new Vector3d[level.VertexCount];
                bool ok = SubdivisionHelpers.ForEachIndexCancellable(level.VertexCount, UseParallel, Cancellation, v => {
                    limitPositions[v] = ComputeLimitPosition(level, v);
                });
                if (!ok)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during limit surface projection.");
            }

            Vector3d[]? limitNormals = null;
            if (ComputeLimitNormals) {
                limitNormals = new Vector3d[level.VertexCount];
                bool ok = SubdivisionHelpers.ForEachIndexCancellable(level.VertexCount, UseParallel, Cancellation, v => {
                    limitNormals[v] = ComputeLimitNormal(level, v);
                });
                if (!ok)
                    return Fail(SubdivisionStatus.Cancelled, "Cancelled during limit normal computation.");
            }

            if (limitPositions != null)
                level.Verts = limitPositions;

            DPolyMesh? output = BuildOutputMesh(level, localOrigin, scaleFromLocal, referenced, out string outError);
            if (output == null)
                return Fail(SubdivisionStatus.InvalidInput, outError);

            Result = output;
            LimitNormals = limitNormals;
            Status = SubdivisionStatus.Success;
            return true;
        }

        private bool Fail(SubdivisionStatus status, string message)
        {
            Status = status;
            Error = message;
            Result = null;
            LimitNormals = null;
            return false;
        }

        private sealed class PolyLevel
        {
            public int VertexCount;
            public int FaceCount;
            public int EdgeCount;
            public bool IsAllQuads;
            public Vector3d[] Verts = Array.Empty<Vector3d>();
            public Vector3d[]? FaceCentroids;
            public int[] FaceOffsets = Array.Empty<int>();
            public int[] FaceVerts = Array.Empty<int>();
            public int[] FaceEdges = Array.Empty<int>();
            public int[] FaceGroups = Array.Empty<int>();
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
            public int[] VertRingFaces = Array.Empty<int>();
            public bool[] VertIsBoundary = Array.Empty<bool>();
        }

        private PolyLevel? BuildInitialLevel(
            DPolyMesh input, out Vector3d localOrigin, out double scaleFromLocal, out bool[] referenced,
            out SubdivisionStatus status, out string error)
        {
            localOrigin = Vector3d.Zero;
            scaleFromLocal = 1.0;
            referenced = Array.Empty<bool>();
            status = SubdivisionStatus.Success;
            error = "";

            int nv = input.VertexCount;
            int nf = input.FaceCount;
            IReadOnlyList<double> coords = input.VertexCoordinates;
            IReadOnlyList<int> inOffsets = input.FaceOffsets;
            IReadOnlyList<int> inIndices = input.FaceIndices;
            IReadOnlyList<int> inGroups = input.FaceGroups;

            if ((long)nv * 3L != coords.Count || inOffsets.Count != nf + 1 || inGroups.Count != nf || inOffsets[0] != 0 || inOffsets[nf] != inIndices.Count) {
                status = SubdivisionStatus.InvalidInput;
                error = "Input polygon mesh arrays are inconsistent.";
                return null;
            }

            Vector3d[] verts = new Vector3d[nv];
            for (int i = 0; i < nv; ++i) {
                double x = coords[3 * i];
                double y = coords[3 * i + 1];
                double z = coords[3 * i + 2];
                if (!MathUtil.IsFinite(x) || !MathUtil.IsFinite(y) || !MathUtil.IsFinite(z)) {
                    status = SubdivisionStatus.InvalidInput;
                    error = $"Vertex {i} has non-finite coordinates.";
                    return null;
                }
                verts[i] = new Vector3d(x, y, z);
            }

            int totalCorners = inIndices.Count;
            int[] faceOffsets = new int[nf + 1];
            int[] faceVerts = new int[totalCorners];
            int[] faceGroups = new int[nf];
            int[] stamp = new int[nv];
            referenced = new bool[nv];
            bool allQuads = true;

            for (int f = 0; f < nf; ++f) {
                int start = inOffsets[f];
                int end = inOffsets[f + 1];
                if (end < start) {
                    status = SubdivisionStatus.InvalidInput;
                    error = $"Face {f} has decreasing offsets.";
                    return null;
                }
                int m = end - start;
                if (m < 3) {
                    status = SubdivisionStatus.InvalidInput;
                    error = $"Face {f} has {m} vertices; at least 3 are required.";
                    return null;
                }
                if (m != 4)
                    allQuads = false;
                faceOffsets[f] = start;
                faceGroups[f] = inGroups[f];
                int tag = f + 1;
                for (int k = start; k < end; ++k) {
                    int v = inIndices[k];
                    if (v < 0 || v >= nv) {
                        status = SubdivisionStatus.InvalidInput;
                        error = $"Face {f} references out-of-range vertex index {v}.";
                        return null;
                    }
                    if (stamp[v] == tag) {
                        status = SubdivisionStatus.InvalidInput;
                        error = $"Face {f} repeats vertex index {v}.";
                        return null;
                    }
                    stamp[v] = tag;
                    referenced[v] = true;
                    faceVerts[k] = v;
                }
            }
            faceOffsets[nf] = totalCorners;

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

            // Assign canonical edge IDs in deterministic face/corner traversal order.
            int[] faceEdges = new int[totalCorners];
            var edgeMap = new Dictionary<long, int>(totalCorners / 2 + 1, EdgeKeyComparer.Instance);
            var ev0 = new List<int>(totalCorners / 2 + 1);
            var ev1 = new List<int>(totalCorners / 2 + 1);
            var ef0 = new List<int>(totalCorners / 2 + 1);
            var ef1 = new List<int>(totalCorners / 2 + 1);
            var ef0Dir = new List<byte>(totalCorners / 2 + 1);

            for (int f = 0; f < nf; ++f) {
                if ((f & 1023) == 0 && Cancellation.IsCancellationRequested) {
                    status = SubdivisionStatus.Cancelled;
                    error = "Cancelled while building input topology.";
                    return null;
                }
                int start = faceOffsets[f];
                int end = faceOffsets[f + 1];
                for (int k = start; k < end; ++k) {
                    int a = faceVerts[k];
                    int b = faceVerts[k + 1 < end ? k + 1 : start];
                    byte dir = a < b ? (byte)0 : (byte)1;
                    long key = SubdivisionHelpers.PackEdgeKey(a, b);
                    if (!edgeMap.TryGetValue(key, out int eid)) {
                        eid = ev0.Count;
                        edgeMap.Add(key, eid);
                        ev0.Add(a < b ? a : b);
                        ev1.Add(a < b ? b : a);
                        ef0.Add(f);
                        ef1.Add(-1);
                        ef0Dir.Add(dir);
                    } else {
                        if (ef1[eid] != -1) {
                            status = SubdivisionStatus.NonManifoldEdge;
                            error = $"Edge ({ev0[eid]}, {ev1[eid]}) is shared by more than two faces.";
                            return null;
                        }
                        if (ef0Dir[eid] == dir) {
                            status = SubdivisionStatus.NonManifoldEdge;
                            error = $"Edge ({ev0[eid]}, {ev1[eid]}) is traversed in the same direction by faces {ef0[eid]} and {f}.";
                            return null;
                        }
                        ef1[eid] = f;
                    }
                    faceEdges[k] = eid;
                }
            }

            foreach (KeyValuePair<long, double> kv in creases) {
                if (!edgeMap.ContainsKey(kv.Key)) {
                    int a = (int)(kv.Key >> 32);
                    int b = (int)(uint)kv.Key;
                    status = SubdivisionStatus.InvalidInput;
                    error = $"Crease vertex pair ({a}, {b}) does not form an edge in the input mesh.";
                    return null;
                }
            }

            int ne = ev0.Count;
            bool[] edgeIsBoundary = new bool[ne];
            double[] edgeSharpness = new double[ne];
            for (int e = 0; e < ne; ++e) {
                if (ef1[e] == -1) {
                    edgeIsBoundary[e] = true;
                    edgeSharpness[e] = double.PositiveInfinity;
                } else if (creases.Count > 0 && creases.TryGetValue(SubdivisionHelpers.PackEdgeKey(ev0[e], ev1[e]), out double s)) {
                    edgeSharpness[e] = s;
                }
            }

            var level = new PolyLevel {
                VertexCount = nv,
                FaceCount = nf,
                EdgeCount = ne,
                IsAllQuads = allQuads,
                Verts = verts,
                FaceOffsets = faceOffsets,
                FaceVerts = faceVerts,
                FaceEdges = faceEdges,
                FaceGroups = faceGroups,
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

        private bool BuildRingsFromEdges(PolyLevel level, out SubdivisionStatus status, out string error)
        {
            status = SubdivisionStatus.Success;
            error = "";

            int nv = level.VertexCount;
            int nf = level.FaceCount;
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
            int[] faceOffsets = level.FaceOffsets;
            int[] faceVerts = level.FaceVerts;
            int[] faceEdges = level.FaceEdges;

            for (int f = 0; f < nf; ++f) {
                int start = faceOffsets[f];
                int end = faceOffsets[f + 1];
                for (int k = start; k < end; ++k) {
                    int v = faceVerts[k];
                    int outE = faceEdges[k];
                    int prevE = faceEdges[k > start ? k - 1 : end - 1];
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
            int[] ringFaces = new int[totalEntries];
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

                // Walk counter-clockwise around v and verify every incident edge and face belongs to this fan.
                int write = ringOffsets[v];
                cur = startE;
                int visitedEdges = 0;
                int visitedFaces = 0;
                while (cur != -1 && visitedEdges < edeg) {
                    bool isV0 = (level.EdgeV0[cur] == v);
                    int outF = isV0 ? outFaceV0[cur] : outFaceV1[cur];
                    ringEdges[write + visitedEdges] = cur;
                    ringNbrs[write + visitedEdges] = isV0 ? level.EdgeV1[cur] : level.EdgeV0[cur];
                    ringFaces[write + visitedEdges] = outF;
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
            level.VertRingFaces = ringFaces;
            level.VertIsBoundary = vertIsBoundary;
            return true;
        }

        private PolyLevel? SubdivideOnce(PolyLevel cur, bool buildChildRings, out SubdivisionStatus status, out string error)
        {
            status = SubdivisionStatus.Success;
            error = "";

            int nv = cur.VertexCount;
            int ne = cur.EdgeCount;
            int nf = cur.FaceCount;
            int totalCorners = cur.FaceVerts.Length;

            int newNv = nv + ne + nf;
            int newNf = totalCorners;
            int newNe = 2 * ne + totalCorners;
            int newCorners = newNf * 4;

            Vector3d[] newVerts = new Vector3d[newNv];
            Vector3d[] facePoints = new Vector3d[nf];

            bool ok = SubdivisionHelpers.ForEachIndexCancellable(nf, UseParallel, Cancellation, f => {
                Vector3d fp = ComputeFaceCentroid(cur, f);
                facePoints[f] = fp;
                newVerts[nv + ne + f] = fp;
            });
            if (!ok) {
                status = SubdivisionStatus.Cancelled;
                error = "Cancelled while computing face points.";
                return null;
            }

            ok = SubdivisionHelpers.ForEachIndexCancellable(ne, UseParallel, Cancellation, e => {
                Vector3d va = cur.Verts[cur.EdgeV0[e]];
                Vector3d vb = cur.Verts[cur.EdgeV1[e]];
                Vector3d eSharp = 0.5 * (va + vb);
                double s = cur.EdgeSharpness[e];
                if (cur.EdgeIsBoundary[e] || s >= 1.0) {
                    newVerts[nv + e] = eSharp;
                } else {
                    Vector3d f0 = facePoints[cur.EdgeF0[e]];
                    Vector3d f1 = facePoints[cur.EdgeF1[e]];
                    Vector3d eSmooth = 0.25 * (va + vb + f0 + f1);
                    newVerts[nv + e] = s > 0.0 ? (1.0 - s) * eSmooth + s * eSharp : eSmooth;
                }
            });
            if (!ok) {
                status = SubdivisionStatus.Cancelled;
                error = "Cancelled while computing edge points.";
                return null;
            }

            ok = SubdivisionHelpers.ForEachIndexCancellable(nv, UseParallel, Cancellation, v => {
                newVerts[v] = ComputeVertexPoint(cur, facePoints, v);
            });
            if (!ok) {
                status = SubdivisionStatus.Cancelled;
                error = "Cancelled while computing vertex points.";
                return null;
            }

            int[] childFaceOffsets = new int[newNf + 1];
            int[] childFaceVerts = new int[newCorners];
            int[] childFaceEdges = new int[newCorners];
            int[] childFaceGroups = new int[newNf];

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
                // Parent EdgeV0/EdgeV1 are strictly less than nv <= ev.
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

            // Emit child quads and wire child edge adjacency directly with zero hashing.
            for (int f = 0; f < nf; ++f) {
                if ((f & 1023) == 0 && Cancellation.IsCancellationRequested) {
                    status = SubdivisionStatus.Cancelled;
                    error = "Cancelled while building subdivided faces.";
                    return null;
                }
                int start = cur.FaceOffsets[f];
                int end = cur.FaceOffsets[f + 1];
                int m = end - start;
                int fv = nv + ne + f;
                int group = cur.FaceGroups[f];

                for (int k = 0; k < m; ++k) {
                    int c = start + k;
                    int cPrev = start + (k == 0 ? m - 1 : k - 1);
                    int cNext = start + (k + 1 == m ? 0 : k + 1);
                    int vOrig = cur.FaceVerts[c];
                    int parentE = cur.FaceEdges[c];
                    int parentPrevE = cur.FaceEdges[cPrev];
                    int ev = nv + parentE;
                    int evPrev = nv + parentPrevE;

                    int qf = c;
                    int qo = qf * 4;
                    childFaceOffsets[qf] = qo;
                    childFaceGroups[qf] = group;
                    childFaceVerts[qo] = vOrig;
                    childFaceVerts[qo + 1] = ev;
                    childFaceVerts[qo + 2] = fv;
                    childFaceVerts[qo + 3] = evPrev;

                    // Split parent edge child traversed forward by quad qf: vOrig -> ev.
                    int splitOutE = (vOrig == cur.EdgeV0[parentE]) ? 2 * parentE : 2 * parentE + 1;
                    // Split parent edge child traversed forward by quad qf: evPrev -> vOrig.
                    int splitInE = (vOrig == cur.EdgeV0[parentPrevE]) ? 2 * parentPrevE : 2 * parentPrevE + 1;
                    int spokeOutE = 2 * ne + c;
                    int spokePrevE = 2 * ne + cPrev;

                    childFaceEdges[qo] = splitOutE;
                    childFaceEdges[qo + 1] = spokeOutE;
                    childFaceEdges[qo + 2] = spokePrevE;
                    childFaceEdges[qo + 3] = splitInE;

                    // Wire child edge orientation: splitOutE traverses vOrig -> ev (dir 0).
                    AttachEdgeFace(childEf0, childEf1, childEf0Dir, splitOutE, qf, 0);
                    // splitInE traverses evPrev -> vOrig (dir 1, since evPrev > vOrig).
                    AttachEdgeFace(childEf0, childEf1, childEf0Dir, splitInE, qf, 1);

                    // Spoke edge 2*ne+c connects ev (< fv) to fv.
                    childEv0[spokeOutE] = ev;
                    childEv1[spokeOutE] = fv;
                    childEf0[spokeOutE] = qf;
                    childEf0Dir[spokeOutE] = 0;

                    int qNext = cNext;
                    childEf1[spokeOutE] = qNext;
                }
            }
            childFaceOffsets[newNf] = newCorners;

            var child = new PolyLevel {
                VertexCount = newNv,
                FaceCount = newNf,
                EdgeCount = newNe,
                IsAllQuads = true,
                Verts = newVerts,
                FaceOffsets = childFaceOffsets,
                FaceVerts = childFaceVerts,
                FaceEdges = childFaceEdges,
                FaceGroups = childFaceGroups,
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

        private static Vector3d ComputeFaceCentroid(PolyLevel level, int f)
        {
            int start = level.FaceOffsets[f];
            int end = level.FaceOffsets[f + 1];
            Vector3d sum = Vector3d.Zero;
            for (int k = start; k < end; ++k)
                sum += level.Verts[level.FaceVerts[k]];
            return sum / (end - start);
        }

        private Vector3d ComputeVertexPoint(PolyLevel level, Vector3d[] facePoints, int v)
        {
            int rStart = level.VertRingOffsets[v];
            int rEnd = level.VertRingOffsets[v + 1];
            int n = rEnd - rStart;
            Vector3d pv = level.Verts[v];
            if (n == 0)
                return pv;

            bool isBoundary = level.VertIsBoundary[v];
            if (isBoundary && (BoundaryMode == SubdivisionBoundaryMode.PinAll || (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)))
                return pv;

            SubdivisionHelpers.CreaseInfo info = SubdivisionHelpers.ClassifyCreases(
                level.VertRingEdges, level.VertRingNbrs, level.EdgeIsBoundary, level.EdgeSharpness, rStart, rEnd);
            if (info.HardCount >= 3)
                return pv;

            if (info.HardCount == 2) {
                Vector3d vCrease = 0.125 * level.Verts[info.HardNbr0] + 0.75 * pv + 0.125 * level.Verts[info.HardNbr1];
                if (info.FracCount == 0)
                    return vCrease;
                double t = info.FracSum / info.FracCount;
                return (1.0 - t) * vCrease + t * pv;
            }

            Vector3d vSmooth = ComputeSmoothVertexPoint(level, facePoints, v, rStart, rEnd, n, isBoundary);
            if (info.HardCount == 1) {
                if (info.FracCount == 0)
                    return vSmooth;
                if (info.FracCount == 1) {
                    Vector3d vCrease = 0.125 * level.Verts[info.HardNbr0] + 0.75 * pv + 0.125 * level.Verts[info.FracNbr0];
                    return (1.0 - info.FracSum) * vSmooth + info.FracSum * vCrease;
                }
                double t = info.FracSum / info.FracCount;
                return (1.0 - t) * vSmooth + t * pv;
            }

            if (info.FracCount <= 1)
                return vSmooth;
            if (info.FracCount == 2) {
                Vector3d vCrease = 0.125 * level.Verts[info.FracNbr0] + 0.75 * pv + 0.125 * level.Verts[info.FracNbr1];
                double t = 0.5 * info.FracSum;
                return (1.0 - t) * vSmooth + t * vCrease;
            }
            double cornerT = info.FracSum / info.FracCount;
            return (1.0 - cornerT) * vSmooth + cornerT * pv;
        }

        private static Vector3d ComputeSmoothVertexPoint(PolyLevel level, Vector3d[] facePoints, int v, int rStart, int rEnd, int n, bool isBoundary)
        {
            Vector3d pv = level.Verts[v];
            if (isBoundary) {
                return 0.125 * level.Verts[level.VertRingNbrs[rStart]] + 0.75 * pv + 0.125 * level.Verts[level.VertRingNbrs[rEnd - 1]];
            }
            Vector3d sumQ = Vector3d.Zero;
            Vector3d sumR = Vector3d.Zero;
            for (int i = rStart; i < rEnd; ++i) {
                int f = level.VertRingFaces[i];
                sumQ += facePoints[f];
                sumR += 0.5 * (pv + level.Verts[level.VertRingNbrs[i]]);
            }
            double invN = 1.0 / n;
            Vector3d q = sumQ * invN;
            Vector3d r = sumR * invN;
            return (q + 2.0 * r + (n - 3) * pv) * invN;
        }

        private Vector3d ComputeLimitPosition(PolyLevel level, int v)
        {
            int rStart = level.VertRingOffsets[v];
            int rEnd = level.VertRingOffsets[v + 1];
            int n = rEnd - rStart;
            Vector3d pv = level.Verts[v];
            if (n == 0)
                return pv;

            bool isBoundary = level.VertIsBoundary[v];
            if (isBoundary && (BoundaryMode == SubdivisionBoundaryMode.PinAll || (BoundaryMode == SubdivisionBoundaryMode.PinCorners && n == 2)))
                return pv;

            SubdivisionHelpers.CreaseInfo info = SubdivisionHelpers.ClassifyCreases(
                level.VertRingEdges, level.VertRingNbrs, level.EdgeIsBoundary, level.EdgeSharpness, rStart, rEnd);
            if (info.HardCount >= 3)
                return pv;

            if (info.HardCount == 2) {
                Vector3d vCreaseLim = (level.Verts[info.HardNbr0] + 4.0 * pv + level.Verts[info.HardNbr1]) / 6.0;
                if (info.FracCount == 0)
                    return vCreaseLim;
                double t = info.FracSum / info.FracCount;
                return (1.0 - t) * vCreaseLim + t * pv;
            }

            Vector3d vSmoothLim = isBoundary ? pv : ComputeSmoothInteriorLimitPosition(level, v, rStart, rEnd, n);
            if (info.HardCount == 1) {
                if (info.FracCount == 0)
                    return vSmoothLim;
                if (info.FracCount == 1) {
                    Vector3d vCreaseLim = (level.Verts[info.HardNbr0] + 4.0 * pv + level.Verts[info.FracNbr0]) / 6.0;
                    return (1.0 - info.FracSum) * vSmoothLim + info.FracSum * vCreaseLim;
                }
                double t = info.FracSum / info.FracCount;
                return (1.0 - t) * vSmoothLim + t * pv;
            }

            if (info.FracCount <= 1)
                return vSmoothLim;
            if (info.FracCount == 2) {
                Vector3d vCreaseLim = (level.Verts[info.FracNbr0] + 4.0 * pv + level.Verts[info.FracNbr1]) / 6.0;
                double t = 0.5 * info.FracSum;
                return (1.0 - t) * vSmoothLim + t * vCreaseLim;
            }
            double cornerT = info.FracSum / info.FracCount;
            return (1.0 - cornerT) * vSmoothLim + cornerT * pv;
        }

        private static Vector3d ComputeSmoothInteriorLimitPosition(PolyLevel level, int v, int rStart, int rEnd, int n)
        {
            Vector3d pv = level.Verts[v];
            Vector3d sumE = Vector3d.Zero;
            double denom = (double)n * (n + 5);

            if (level.IsAllQuads) {
                Vector3d sumF = Vector3d.Zero;
                for (int i = rStart; i < rEnd; ++i) {
                    sumE += level.Verts[level.VertRingNbrs[i]];
                    int f = level.VertRingFaces[i];
                    sumF += level.Verts[GetQuadOppositeVertex(level, f, v)];
                }
                return ((double)n * n * pv + 4.0 * sumE + sumF) / denom;
            }

            // General n-gon limit: equivalent to one symbolic Catmull-Clark step followed by the quad formula.
            Vector3d sumFCentroid = Vector3d.Zero;
            for (int i = rStart; i < rEnd; ++i) {
                sumE += level.Verts[level.VertRingNbrs[i]];
                int f = level.VertRingFaces[i];
                sumFCentroid += GetFaceCentroidCached(level, f);
            }
            return ((double)n * (n - 1) * pv + 2.0 * sumE + 4.0 * sumFCentroid) / denom;
        }

        private Vector3d ComputeLimitNormal(PolyLevel level, int v)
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

        private static Vector3d ComputeSmoothInteriorLimitNormal(PolyLevel level, int v, int rStart, int n)
        {
            if (n < 3)
                return ComputeAverageCornerNormal(level, v, rStart, n);

            // Halstead, Kass, DeRose (1993) subdominant Fourier eigenbasis tangents.
            // Subtract pv so weights summing to 0 do not cancel at large world offsets (e.g. UTM).
            Vector3d pv = level.Verts[v];
            double theta = (2.0 * Math.PI) / n;
            double c = CoreMath.Cos(theta);
            double ae = 1.0 + c + Math.Sqrt((1.0 + c) * (9.0 + c));
            double faceScale = level.IsAllQuads ? 1.0 : (ae + 4.0);

            Vector3d t1 = Vector3d.Zero;
            Vector3d t2 = Vector3d.Zero;

            for (int j = 0; j < n; ++j) {
                int jNext = (j + 1 == n) ? 0 : j + 1;
                double cj = CoreMath.Cos(j * theta);
                double sj = CoreMath.Sin(j * theta);
                double cNext = CoreMath.Cos(jNext * theta);
                double sNext = CoreMath.Sin(jNext * theta);

                Vector3d ej = level.Verts[level.VertRingNbrs[rStart + j]] - pv;
                int f = level.VertRingFaces[rStart + j];
                Vector3d fj = (level.IsAllQuads ? level.Verts[GetQuadOppositeVertex(level, f, v)] : GetFaceCentroidCached(level, f)) - pv;

                double we1 = ae * cj;
                double we2 = ae * sj;
                double wf1 = faceScale * (cj + cNext);
                double wf2 = faceScale * (sj + sNext);

                t1 += we1 * ej + wf1 * fj;
                t2 += we2 * ej + wf2 * fj;
            }

            Vector3d normal = SubdivisionHelpers.SafeCrossNormalize(t1, t2);
            return normal == Vector3d.Zero ? ComputeAverageCornerNormal(level, v, rStart, n) : normal;
        }

        private static Vector3d ComputeBoundaryLimitNormal(PolyLevel level, int v, int rStart, int n)
        {
            Vector3d pv = level.Verts[v];
            Vector3d w0 = level.Verts[level.VertRingNbrs[rStart]] - pv;
            Vector3d wk = level.Verts[level.VertRingNbrs[rStart + n - 1]] - pv;
            Vector3d tAlong = w0 - wk;
            int k = n - 1; // number of incident faces

            Vector3d tIn;
            if (k == 1) {
                tIn = w0 + wk;
            } else {
                // Evaluate relative to pv on the quad ring (directly if all quads, else via one symbolic step for n-gons).
                Vector3d e0, ek, vCur;
                Vector3d[] eInt = new Vector3d[k - 1];
                Vector3d[] fOpp = new Vector3d[k];

                if (level.IsAllQuads) {
                    vCur = Vector3d.Zero;
                    e0 = w0;
                    ek = wk;
                    for (int j = 0; j < k; ++j)
                        fOpp[j] = level.Verts[GetQuadOppositeVertex(level, level.VertRingFaces[rStart + j], v)] - pv;
                    for (int j = 1; j < k; ++j)
                        eInt[j - 1] = level.Verts[level.VertRingNbrs[rStart + j]] - pv;
                } else {
                    vCur = 0.125 * (w0 + wk);
                    e0 = 0.5 * w0;
                    ek = 0.5 * wk;
                    for (int j = 0; j < k; ++j)
                        fOpp[j] = GetFaceCentroidCached(level, level.VertRingFaces[rStart + j]) - pv;
                    for (int j = 1; j < k; ++j) {
                        Vector3d wj = level.Verts[level.VertRingNbrs[rStart + j]] - pv;
                        eInt[j - 1] = 0.25 * (wj + fOpp[j - 1] + fOpp[j]);
                    }
                    tAlong = e0 - ek;
                }

                if (k == 2) {
                    tIn = 4.0 * eInt[0] + fOpp[0] + fOpp[1] - 4.0 * vCur - (e0 + ek);
                } else {
                    double theta = Math.PI / k;
                    double c = CoreMath.Cos(theta);
                    double ch = CoreMath.Cos(0.5 * theta);
                    double sh = CoreMath.Sin(0.5 * theta);
                    double lambdaS = (5.0 + c + Math.Sqrt((1.0 + c) * (9.0 + c))) / 16.0;
                    double uE = 8.0 * lambdaS - 2.0;

                    // Exact 2x2 left-eigenvector system for coefficients of vCur and (e0 + ek).
                    double r1 = -lambdaS * ch * sh;
                    double r2 = -(6.0 * lambdaS - 1.0) * ch / (2.0 * sh);
                    double m12 = 0.5 - lambdaS;
                    double m21 = 0.75 - lambdaS;
                    double det = 0.125 - m12 * m21;
                    double alpha = (r1 - m12 * r2) / det;
                    double beta = (0.125 * r2 - m21 * r1) / det;

                    tIn = alpha * vCur + beta * (e0 + ek);
                    for (int j = 1; j < k; ++j)
                        tIn += (uE * CoreMath.Sin(j * theta)) * eInt[j - 1];
                    for (int j = 0; j < k; ++j)
                        tIn += (0.5 * (CoreMath.Sin(j * theta) + CoreMath.Sin((j + 1) * theta))) * fOpp[j];
                }
            }

            Vector3d normal = SubdivisionHelpers.SafeCrossNormalize(tAlong, tIn);
            return normal == Vector3d.Zero ? ComputeAverageCornerNormal(level, v, rStart, n) : normal;
        }

        private static Vector3d ComputeAverageCornerNormal(PolyLevel level, int v, int rStart, int n)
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

        private static Vector3d GetFaceCentroidCached(PolyLevel level, int f)
        {
            return level.FaceCentroids != null ? level.FaceCentroids[f] : ComputeFaceCentroid(level, f);
        }

        private static int GetQuadOppositeVertex(PolyLevel level, int f, int v)
        {
            int start = level.FaceOffsets[f];
            if (level.FaceVerts[start] == v) return level.FaceVerts[start + 2];
            if (level.FaceVerts[start + 1] == v) return level.FaceVerts[start + 3];
            if (level.FaceVerts[start + 2] == v) return level.FaceVerts[start];
            return level.FaceVerts[start + 1];
        }

        private static DPolyMesh? BuildOutputMesh(PolyLevel level, Vector3d localOrigin, double scaleFromLocal, bool[] referenced, out string error)
        {
            error = "";
            int nv = level.VertexCount;
            int nf = level.FaceCount;
            var mesh = new DPolyMesh(nv, nf, level.FaceVerts.Length);

            double[] xyz = new double[nv * 3];
            bool shift = localOrigin != Vector3d.Zero;
            bool rescale = scaleFromLocal != 1.0;
            for (int i = 0; i < nv; ++i) {
                Vector3d p = level.Verts[i];
                if (i >= referenced.Length || referenced[i]) {
                    if (rescale)
                        p *= scaleFromLocal;
                    if (shift)
                        p += localOrigin;
                }
                if (!p.IsFinite) {
                    error = $"Output vertex {i} has non-finite coordinates.";
                    return null;
                }
                xyz[3 * i] = p.x;
                xyz[3 * i + 1] = p.y;
                xyz[3 * i + 2] = p.z;
            }
            mesh.AppendVertices(xyz);

            int[] counts = new int[nf];
            for (int f = 0; f < nf; ++f)
                counts[f] = level.FaceOffsets[f + 1] - level.FaceOffsets[f];
            mesh.AppendFaces(counts, level.FaceVerts, level.FaceGroups);
            return mesh;
        }
    }
}
