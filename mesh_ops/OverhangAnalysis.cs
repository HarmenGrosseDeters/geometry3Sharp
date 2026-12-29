#nullable enable
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    /// <summary>Outcome status of <see cref="OverhangAnalysis.Compute"/>.</summary>
    public enum OverhangAnalysisStatus
    {
        /// <summary><see cref="OverhangAnalysis.Compute"/> has not been called yet.</summary>
        NotComputed = 0,
        /// <summary>Analysis completed cleanly.</summary>
        Success = 1,
        /// <summary>Input mesh, build direction, angle limit, or build-plate parameter is invalid or non-finite.</summary>
        InvalidInput = 2,
        /// <summary>Execution was cancelled via <see cref="OverhangAnalysis.Cancel"/>.</summary>
        Cancelled = 3
    }

    /// <summary>Edge-connected component of overhang triangles reported by <see cref="OverhangAnalysis"/>.</summary>
    public sealed class OverhangIsland
    {
        /// <summary>Triangle IDs in this island, sorted ascending.</summary>
        public int[] TriangleIds { get; }

        /// <summary>Total surface area of triangles in this island (may overflow to <see cref="double.PositiveInfinity"/> above ~1e154).</summary>
        public double Area { get; }

        /// <summary>World-space axis-aligned bounding box of this island's triangles.</summary>
        public AxisAlignedBox3d Bounds { get; }

        /// <summary>Minimum vertex height (<c>p · buildDir</c>) among triangles in this island.</summary>
        public double MinHeight { get; }

        /// <summary>Maximum alignment <c>dot(n_t, -buildDir)</c> observed in this island (<c>1.0</c> = flat downward).</summary>
        public double MaxDownwardDot { get; }

        internal OverhangIsland(int[] triangleIds, double area, AxisAlignedBox3d bounds, double minHeight, double maxDownwardDot)
        {
            TriangleIds = triangleIds;
            Area = area;
            Bounds = bounds;
            MinHeight = minHeight;
            MaxDownwardDot = maxDownwardDot;
        }
    }

    /// <summary>
    /// Connected vertex or flat plateau strictly above the build plate whose entire edge-adjacent neighbourhood
    /// contains no strictly lower vertex and that is unsupported (requires support in layer-by-layer manufacturing).
    /// Upward-facing floors resting on solid material and vertical walls of closed solids strictly parallel to
    /// <see cref="OverhangAnalysis.BuildDirection"/> are excluded; open borders are reported; outward orientation is required.
    /// </summary>
    public sealed class UnsupportedMinimum
    {
        /// <summary>Vertex IDs belonging to this local-minimum vertex or flat plateau, sorted ascending.</summary>
        public int[] VertexIds { get; }

        /// <summary>Height (<c>p · buildDir</c>) of the local minimum.</summary>
        public double Height { get; }

        /// <summary>Average world-space position of the vertices in this minimum.</summary>
        public Vector3d Position { get; }

        /// <summary>Sum of areas of triangles whose vertices all belong to this flat plateau (<c>0</c> for isolated tips).</summary>
        public double PlateauArea { get; }

        internal UnsupportedMinimum(int[] vertexIds, double height, Vector3d position, double plateauArea)
        {
            VertexIds = vertexIds;
            Height = height;
            Position = position;
            PlateauArea = plateauArea;
        }
    }

    /// <summary>
    /// Deterministic, scale-invariant overhang and unsupported local-minimum analyzer for additive manufacturing.
    /// Flags triangles whose outward normal satisfies <c>dot(n_t, -buildDir) &gt; cos(90° - MaxOverhangDegrees)</c>
    /// (using correctly rounded <c>CoreMath.Cos</c>, zero platform libm calls), optionally excluding triangles
    /// resting flat on the build plate, groups overhang triangles into edge-connected islands, and identifies
    /// unsupported local-minimum vertices and flat plateaus strictly above <c>BuildPlateHeight + BuildPlateTolerance</c>.
    /// Requires outward-oriented meshes (an inside-out solid loses its tips); upward-facing floors and vertical walls
    /// of closed solids are not reported as unsupported minima, while open borders are.
    /// </summary>
    public sealed class OverhangAnalysis
    {
        /// <summary>Input mesh to analyze (not modified).</summary>
        public DMesh3? Mesh;

        /// <summary>Build (upward) direction (default <see cref="Vector3d.AxisZ"/>; normalized automatically).</summary>
        public Vector3d BuildDirection = Vector3d.AxisZ;

        /// <summary>
        /// Maximum printable overhang angle measured from vertical, in <c>[0, 90]</c> degrees (default <c>45</c>).
        /// Faces steeper than this angle (i.e. <c>dot(n_t, -buildDir) &gt; cos(90° - MaxOverhangDegrees)</c>) are flagged.
        /// </summary>
        public double MaxOverhangDegrees = 45.0;

        /// <summary>
        /// Build-plate height (<c>p · buildDir</c>). When <see cref="double.NaN"/> (default), uses the minimum height
        /// among all vertices referenced by triangles.
        /// </summary>
        public double BuildPlateHeight = double.NaN;

        /// <summary>
        /// Tolerance around <see cref="BuildPlateHeight"/>. When negative (default), uses an automatic
        /// scale-relative value of <c>1e-5</c> times the mesh height span along <see cref="BuildDirection"/>.
        /// </summary>
        public double BuildPlateTolerance = -1.0;

        /// <summary>When true (default), triangles whose vertices all lie within <see cref="UsedBuildPlateTolerance"/> of <see cref="UsedBuildPlateHeight"/> are excluded from overhangs.</summary>
        public bool ExcludeBuildPlate = true;

        /// <summary>Optional cooperative cancellation source.</summary>
        public ProgressCancel? Cancel;

        /// <summary>Outcome status of the last <see cref="Compute"/> call.</summary>
        public OverhangAnalysisStatus Status { get; private set; } = OverhangAnalysisStatus.NotComputed;

        /// <summary>Human-readable diagnostic message on failure, or empty string on success.</summary>
        public string Error { get; private set; } = "";

        /// <summary>Build-plate height actually used by the last <see cref="Compute"/> call.</summary>
        public double UsedBuildPlateHeight { get; private set; }

        /// <summary>Build-plate tolerance actually used by the last <see cref="Compute"/> call.</summary>
        public double UsedBuildPlateTolerance { get; private set; }

        /// <summary>Threshold <c>cos(90° - MaxOverhangDegrees)</c> used by the last <see cref="Compute"/> call.</summary>
        public double CosineThreshold { get; private set; }

        /// <summary>IDs of all flagged overhang triangles, sorted ascending.</summary>
        public List<int> OverhangTriangleIds { get; private set; } = new List<int>();

        /// <summary>Total surface area of flagged overhang triangles.</summary>
        public double OverhangArea { get; private set; }

        /// <summary>Total surface area of all non-degenerate triangles in the mesh.</summary>
        public double TotalSurfaceArea { get; private set; }

        /// <summary>
        /// Ratio <c>OverhangArea / TotalSurfaceArea</c> in <c>[0, 1]</c>, computed in the normalized frame so it remains
        /// finite and exact even when world-space areas underflow or overflow.
        /// </summary>
        public double OverhangFraction { get; private set; }

        /// <summary>Edge-connected overhang islands sorted by descending area, tie-broken by lowest triangle ID.</summary>
        public List<OverhangIsland> OverhangIslands { get; private set; } = new List<OverhangIsland>();

        /// <summary>Unsupported local-minimum vertices and flat plateaus strictly above the build plate, sorted deterministically.</summary>
        public List<UnsupportedMinimum> UnsupportedMinima { get; private set; } = new List<UnsupportedMinimum>();

        /// <summary>Sorted union of all vertex IDs belonging to <see cref="UnsupportedMinima"/>.</summary>
        public List<int> UnsupportedMinimumVertexIds { get; private set; } = new List<int>();

        /// <summary>Create an analyzer with default settings.</summary>
        public OverhangAnalysis() { }

        /// <summary>Create an analyzer targeting <paramref name="mesh"/>.</summary>
        public OverhangAnalysis(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        /// <summary>Analyze overhangs and unsupported local minima on <see cref="Mesh"/> and return <see cref="Status"/>.</summary>
        public OverhangAnalysisStatus Compute()
        {
            Status = OverhangAnalysisStatus.NotComputed;
            Error = "";
            UsedBuildPlateHeight = 0.0;
            UsedBuildPlateTolerance = 0.0;
            CosineThreshold = 0.0;
            OverhangTriangleIds = new List<int>();
            OverhangArea = 0.0;
            TotalSurfaceArea = 0.0;
            OverhangFraction = 0.0;
            OverhangIslands = new List<OverhangIsland>();
            UnsupportedMinima = new List<UnsupportedMinimum>();
            UnsupportedMinimumVertexIds = new List<int>();

            if (Mesh == null)
                return Fail(OverhangAnalysisStatus.InvalidInput, "Mesh must not be null.");
            if (!BuildDirection.IsFinite || !MeshSlicer.TrySafeNormalize(BuildDirection, out Vector3d buildDir))
                return Fail(OverhangAnalysisStatus.InvalidInput, "BuildDirection must be finite and non-zero.");
            if (!MathUtil.IsFinite(MaxOverhangDegrees) || MaxOverhangDegrees < 0.0 || MaxOverhangDegrees > 90.0)
                return Fail(OverhangAnalysisStatus.InvalidInput, "MaxOverhangDegrees must be finite and in [0, 90].");
            if (double.IsInfinity(BuildPlateHeight))
                return Fail(OverhangAnalysisStatus.InvalidInput, "BuildPlateHeight must be finite or NaN (auto).");
            if (!MathUtil.IsFinite(BuildPlateTolerance))
                return Fail(OverhangAnalysisStatus.InvalidInput, "BuildPlateTolerance must be finite.");

            if (Cancel != null && Cancel.Cancelled())
                return Fail(OverhangAnalysisStatus.Cancelled, "Cancelled before analysis.");

            bool isAxisXPos = BuildDirection.y == 0.0 && BuildDirection.z == 0.0 && BuildDirection.x > 0.0;
            bool isAxisXNeg = BuildDirection.y == 0.0 && BuildDirection.z == 0.0 && BuildDirection.x < 0.0;
            bool isAxisYPos = BuildDirection.x == 0.0 && BuildDirection.z == 0.0 && BuildDirection.y > 0.0;
            bool isAxisYNeg = BuildDirection.x == 0.0 && BuildDirection.z == 0.0 && BuildDirection.y < 0.0;
            bool isAxisZPos = BuildDirection.x == 0.0 && BuildDirection.y == 0.0 && BuildDirection.z > 0.0;
            bool isAxisZNeg = BuildDirection.x == 0.0 && BuildDirection.y == 0.0 && BuildDirection.z < 0.0;
            bool isExactAxis = isAxisXPos || isAxisXNeg || isAxisYPos || isAxisYNeg || isAxisZPos || isAxisZNeg;

            double cosThreshold;
            if (MaxOverhangDegrees == 0.0)
                cosThreshold = 0.0;
            else if (MaxOverhangDegrees == 90.0)
                cosThreshold = 1.0;
            else
                cosThreshold = CoreMath.Cos((90.0 - MaxOverhangDegrees) * MathUtil.Deg2Rad);
            CosineThreshold = cosThreshold;

            int maxVid = Mesh.MaxVertexID;
            bool[] finiteV = new bool[maxVid];
            double maxAbs = 0.0;
            bool hasTris = false;

            foreach (int tid in Mesh.TriangleIndices()) {
                hasTris = true;
                Index3i tv = Mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int vid = tv[k];
                    if (finiteV[vid])
                        continue;
                    Vector3d p = Mesh.GetVertex(vid);
                    if (!p.IsFinite)
                        return Fail(OverhangAnalysisStatus.InvalidInput, "Mesh contains a non-finite vertex at ID " + vid + ".");
                    finiteV[vid] = true;
                    double m = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                    if (m > maxAbs)
                        maxAbs = m;
                }
            }

            if (!hasTris) {
                UsedBuildPlateHeight = double.IsNaN(BuildPlateHeight) ? 0.0 : BuildPlateHeight;
                UsedBuildPlateTolerance = BuildPlateTolerance >= 0.0 ? BuildPlateTolerance : 0.0;
                Status = OverhangAnalysisStatus.Success;
                return Status;
            }

            int exp = maxAbs == 0.0 ? 0 : MathUtil.FloorLog2(maxAbs);
            Vector3d[] scaledPts = new Vector3d[maxVid];
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!finiteV[vid])
                    continue;
                Vector3d p = Mesh.GetVertex(vid);
                scaledPts[vid] = new Vector3d(
                    MeshSlicer.ScaleByPow2(p.x, -exp),
                    MeshSlicer.ScaleByPow2(p.y, -exp),
                    MeshSlicer.ScaleByPow2(p.z, -exp));
            }

            // Compute triangle normals/areas first and mark usedV strictly from non-degenerate triangles.
            int maxTid = Mesh.MaxTriangleID;
            bool[] nonDegTri = new bool[maxTid];
            bool[] usedV = new bool[maxVid];
            double[] triAreaS = new double[maxTid];
            double[] triDownDot = new double[maxTid];
            Vector3d downDir = -buildDir;
            double totalAreaS = 0.0;
            bool hasNonDeg = false;

            int checkCounter = 0;
            foreach (int tid in Mesh.TriangleIndices()) {
                if ((++checkCounter & 4095) == 0 && Cancel != null && Cancel.Cancelled())
                    return Fail(OverhangAnalysisStatus.Cancelled, "Cancelled during overhang triangle classification.");

                Index3i tv = Mesh.GetTriangle(tid);
                Vector3d a = scaledPts[tv.a];
                Vector3d b = scaledPts[tv.b];
                Vector3d c = scaledPts[tv.c];
                Vector3d cross = (b - a).Cross(c - a);
                if (!MeshSlicer.TrySafeNormalize(cross, out Vector3d n))
                    continue;

                nonDegTri[tid] = true;
                hasNonDeg = true;
                usedV[tv.a] = true;
                usedV[tv.b] = true;
                usedV[tv.c] = true;

                double areaS = 0.5 * cross.Length;
                triAreaS[tid] = areaS;
                totalAreaS += areaS;
                triDownDot[tid] = MathUtil.Clamp(n.Dot(downDir), -1.0, 1.0);
            }

            if (!hasNonDeg) {
                UsedBuildPlateHeight = double.IsNaN(BuildPlateHeight) ? 0.0 : BuildPlateHeight;
                UsedBuildPlateTolerance = BuildPlateTolerance >= 0.0 ? BuildPlateTolerance : 0.0;
                Status = OverhangAnalysisStatus.Success;
                return Status;
            }

            Vector3d minS = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d maxS = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!usedV[vid])
                    continue;
                Vector3d ps = scaledPts[vid];
                if (ps.x < minS.x) minS.x = ps.x;
                if (ps.y < minS.y) minS.y = ps.y;
                if (ps.z < minS.z) minS.z = ps.z;
                if (ps.x > maxS.x) maxS.x = ps.x;
                if (ps.y > maxS.y) maxS.y = ps.y;
                if (ps.z > maxS.z) maxS.z = ps.z;
            }

            // Center for arbitrary tilted build directions so height differences keep full mantissa precision at UTM.
            Vector3d centerS = isExactAxis
                ? Vector3d.Zero
                : new Vector3d(0.5 * minS.x + 0.5 * maxS.x, 0.5 * minS.y + 0.5 * maxS.y, 0.5 * minS.z + 0.5 * maxS.z);
            double originH = isExactAxis ? 0.0 : centerS.Dot(buildDir);

            double[] heightS = new double[maxVid];
            double hMinRel = double.PositiveInfinity;
            double hMaxRel = double.NegativeInfinity;
            double maxRelCoord = 0.0;

            for (int vid = 0; vid < maxVid; ++vid) {
                if (!usedV[vid])
                    continue;
                Vector3d ps = scaledPts[vid];
                double hr;
                if (isAxisZPos) hr = ps.z;
                else if (isAxisZNeg) hr = -ps.z;
                else if (isAxisXPos) hr = ps.x;
                else if (isAxisXNeg) hr = -ps.x;
                else if (isAxisYPos) hr = ps.y;
                else if (isAxisYNeg) hr = -ps.y;
                else hr = (ps - centerS).Dot(buildDir);

                heightS[vid] = hr;
                if (hr < hMinRel) hMinRel = hr;
                if (hr > hMaxRel) hMaxRel = hr;
                double ah = Math.Abs(hr);
                if (ah > maxRelCoord) maxRelCoord = ah;
            }

            double plateHRel = double.IsNaN(BuildPlateHeight)
                ? hMinRel
                : (originH == 0.0
                    ? MeshSlicer.ScaleByPow2(BuildPlateHeight, -exp)
                    : MeshSlicer.ScaleByPow2(BuildPlateHeight, -exp) - originH);
            double heightSpan = Math.Max(0.0, hMaxRel - hMinRel);
            double plateTolRel = BuildPlateTolerance >= 0.0
                ? MeshSlicer.ScaleByPow2(BuildPlateTolerance, -exp)
                : 1e-5 * heightSpan;

            UsedBuildPlateHeight = MeshSlicer.ScaleByPow2(originH == 0.0 ? plateHRel : plateHRel + originH, exp);
            UsedBuildPlateTolerance = MeshSlicer.ScaleByPow2(plateTolRel, exp);

            bool[] isOverhang = new bool[maxTid];
            var overhangIds = new List<int>();
            double overhangAreaS = 0.0;

            if (MaxOverhangDegrees < 90.0) {
                checkCounter = 0;
                foreach (int tid in Mesh.TriangleIndices()) {
                    if (!nonDegTri[tid])
                        continue;
                    if ((++checkCounter & 4095) == 0 && Cancel != null && Cancel.Cancelled())
                        return Fail(OverhangAnalysisStatus.Cancelled, "Cancelled during overhang triangle classification.");

                    if (triDownDot[tid] <= cosThreshold)
                        continue;

                    if (ExcludeBuildPlate) {
                        Index3i tv = Mesh.GetTriangle(tid);
                        bool onPlate =
                            Math.Abs(heightS[tv.a] - plateHRel) <= plateTolRel &&
                            Math.Abs(heightS[tv.b] - plateHRel) <= plateTolRel &&
                            Math.Abs(heightS[tv.c] - plateHRel) <= plateTolRel;
                        if (onPlate)
                            continue;
                    }

                    isOverhang[tid] = true;
                    overhangIds.Add(tid);
                    overhangAreaS += triAreaS[tid];
                }
            }

            overhangIds.Sort();

            // Group overhang triangles into edge-connected islands deterministically.
            bool[] triVisited = new bool[maxTid];
            var islandsWithAreaS = new List<(OverhangIsland island, double areaS)>();
            var queue = new Queue<int>();
            var comp = new List<int>();

            for (int i = 0; i < overhangIds.Count; ++i) {
                if ((i & 1023) == 0 && Cancel != null && Cancel.Cancelled())
                    return Fail(OverhangAnalysisStatus.Cancelled, "Cancelled during overhang island extraction.");

                int seed = overhangIds[i];
                if (triVisited[seed])
                    continue;
                comp.Clear();
                queue.Enqueue(seed);
                triVisited[seed] = true;

                double islandAreaS = 0.0;
                double minHRel = double.PositiveInfinity;
                double maxDot = double.NegativeInfinity;
                AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;

                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    islandAreaS += triAreaS[cur];
                    if (triDownDot[cur] > maxDot)
                        maxDot = triDownDot[cur];

                    Index3i tv = Mesh.GetTriangle(cur);
                    for (int k = 0; k < 3; ++k) {
                        int vid = tv[k];
                        if (heightS[vid] < minHRel)
                            minHRel = heightS[vid];
                        bounds.Contain(Mesh.GetVertex(vid));
                    }

                    Index3i nbrs = Mesh.GetTriNeighbourTris(cur);
                    for (int k = 0; k < 3; ++k) {
                        int nb = nbrs[k];
                        if (nb != DMesh3.InvalidID && isOverhang[nb] && !triVisited[nb]) {
                            triVisited[nb] = true;
                            queue.Enqueue(nb);
                        }
                    }
                }

                comp.Sort();
                double worldIslandArea = MeshSlicer.ScaleAreaByPow2(islandAreaS, exp);
                double worldMinH = MeshSlicer.ScaleByPow2(originH == 0.0 ? minHRel : minHRel + originH, exp);
                islandsWithAreaS.Add((new OverhangIsland(comp.ToArray(), worldIslandArea, bounds, worldMinH, maxDot), islandAreaS));
            }

            islandsWithAreaS.Sort((x, y) => {
                int c = y.areaS.CompareTo(x.areaS);
                return c != 0 ? c : x.island.TriangleIds[0].CompareTo(y.island.TriangleIds[0]);
            });

            var islands = new List<OverhangIsland>(islandsWithAreaS.Count);
            for (int i = 0; i < islandsWithAreaS.Count; ++i)
                islands.Add(islandsWithAreaS[i].island);

            // Detect unsupported local-minimum vertices and flat plateaus using symmetric undirected DSU components.
            // On exact coordinate axes, use flatTolRel = 0 so thin plates far from the origin never merge top and bottom.
            // The scaled coordinates are below 2 in size; their rounding, not the centred height, limits flatness.
            double flatTolRel = isExactAxis ? 0.0 : (16.0 * MathUtil.Epsilon * 2.0);
            int[] parent = new int[maxVid];
            for (int i = 0; i < maxVid; ++i)
                parent[i] = i;

            int Find(int x)
            {
                while (parent[x] != x) {
                    parent[x] = parent[parent[x]];
                    x = parent[x];
                }
                return x;
            }

            void Union(int a, int b)
            {
                int ra = Find(a);
                int rb = Find(b);
                if (ra == rb)
                    return;
                if (ra < rb) parent[rb] = ra;
                else parent[ra] = rb;
            }

            // Pass 1: union undirected edges of non-degenerate triangles whose endpoints lie within flatTolRel.
            checkCounter = 0;
            foreach (int tid in Mesh.TriangleIndices()) {
                if (!nonDegTri[tid])
                    continue;
                if ((++checkCounter & 4095) == 0 && Cancel != null && Cancel.Cancelled())
                    return Fail(OverhangAnalysisStatus.Cancelled, "Cancelled during local-minimum detection.");

                Index3i tv = Mesh.GetTriangle(tid);
                int a = tv.a, b = tv.b, c = tv.c;
                if (Math.Abs(heightS[a] - heightS[b]) <= flatTolRel) Union(a, b);
                if (Math.Abs(heightS[b] - heightS[c]) <= flatTolRel) Union(b, c);
                if (Math.Abs(heightS[c] - heightS[a]) <= flatTolRel) Union(c, a);
            }

            // Pass 2: compute support and minimum vertex height per connected flat component (order-independent).
            bool[] compSupported = new bool[maxVid];
            double[] compMinH = new double[maxVid];
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!usedV[vid])
                    continue;
                compMinH[vid] = double.PositiveInfinity;
            }
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!usedV[vid])
                    continue;
                int r = Find(vid);
                double h = heightS[vid];
                if (h < compMinH[r])
                    compMinH[r] = h;
                if (h <= plateHRel + plateTolRel)
                    compSupported[r] = true;
            }

            double plateLimit = plateHRel + plateTolRel;
            foreach (int tid in Mesh.TriangleIndices()) {
                if (!nonDegTri[tid])
                    continue;
                Index3i tv = Mesh.GetTriangle(tid);
                CheckSupportEdge(tv.a, tv.b);
                CheckSupportEdge(tv.b, tv.c);
                CheckSupportEdge(tv.c, tv.a);
            }

            void CheckSupportEdge(int u, int v)
            {
                int ru = Find(u);
                int rv = Find(v);
                if (ru == rv)
                    return;
                double hu = heightS[u];
                double hv = heightS[v];
                if (hv <= plateLimit || hv < hu - flatTolRel)
                    compSupported[ru] = true;
                if (hu <= plateLimit || hu < hv - flatTolRel)
                    compSupported[rv] = true;
            }

            var rootToMinIdx = new Dictionary<int, int>();
            var plateauLists = new List<List<int>>();
            int[] vComponent = new int[maxVid];
            for (int i = 0; i < maxVid; ++i)
                vComponent[i] = -1;

            var minVids = new List<int>();
            for (int vid = 0; vid < maxVid; ++vid) {
                if (!usedV[vid])
                    continue;
                int r = Find(vid);
                if (compSupported[r])
                    continue;
                if (!rootToMinIdx.TryGetValue(r, out int idx)) {
                    idx = plateauLists.Count;
                    rootToMinIdx[r] = idx;
                    plateauLists.Add(new List<int>());
                }
                plateauLists[idx].Add(vid);
                vComponent[vid] = idx;
            }

            var minima = new List<UnsupportedMinimum>(plateauLists.Count);
            if (plateauLists.Count > 0) {
                const double DownwardTolerance = 1e-12;
                const double TieTolerance = 1e-12;
                const double ThinFaceRatio = 1e-3;
                const double ThinCosTolerance = 1e-12;
                double[] plateauAreaS = new double[plateauLists.Count];
                int[] plateauTriCount = new int[plateauLists.Count];
                bool[] plateauHasDownInterior = new bool[plateauLists.Count];
                bool[] plateauHasBoundaryEdge = new bool[plateauLists.Count];
                var incidentTris = new List<int>[plateauLists.Count];
                foreach (int tid in Mesh.TriangleIndices()) {
                    if (!nonDegTri[tid])
                        continue;
                    Index3i tv = Mesh.GetTriangle(tid);
                    int c0 = vComponent[tv.a];
                    int c1 = vComponent[tv.b];
                    int c2 = vComponent[tv.c];
                    if (c0 >= 0 && c1 == c0 && c2 == c0) {
                        plateauAreaS[c0] += triAreaS[tid];
                        plateauTriCount[c0]++;
                        if (triDownDot[tid] > DownwardTolerance)
                            plateauHasDownInterior[c0] = true;
                        if (!plateauHasBoundaryEdge[c0]) {
                            Index3i te = Mesh.GetTriEdges(tid);
                            if (Mesh.IsBoundaryEdge(te.a) || Mesh.IsBoundaryEdge(te.b) || Mesh.IsBoundaryEdge(te.c))
                                plateauHasBoundaryEdge[c0] = true;
                        }
                    }
                    if (c0 >= 0) (incidentTris[c0] ?? (incidentTris[c0] = new List<int>())).Add(tid);
                    if (c1 >= 0 && c1 != c0) (incidentTris[c1] ?? (incidentTris[c1] = new List<int>())).Add(tid);
                    if (c2 >= 0 && c2 != c0 && c2 != c1) (incidentTris[c2] ?? (incidentTris[c2] = new List<int>())).Add(tid);
                }

                // Rule for isolated vertices and ridge chains (plateauTriCount == 0):
                // Since every incident edge has elevation e · buildDir >= 0, the ray straight down (downDir = -buildDir)
                // first meets the local 1-ring along the edge(s) with smallest elevation. On each such edge:
                //   - If the edge is a boundary edge (open surface, side unknown), report as unsupported.
                //   - Otherwise pick the incident face whose inward tangent perpendicular to the edge is closest to
                //     downDir (maximizing inFaceN · perpDN):
                //       - triDownDot < -DownwardTolerance: solid lies directly below (not a minimum).
                //       - triDownDot > +DownwardTolerance: air lies directly below (unsupported minimum).
                //       - Exact tie (or within 1e-3 when an incident face on the edge is thin:
                //         inFace.Length < 1e-3 * max(ev.Length, toOther.Length)): any down-facing face wins.
                //       - Wall strictly parallel to buildDir (|triDownDot| <= DownwardTolerance on all deciding faces):
                //         intentionally NOT reported as an unsupported minimum (it does not overhang).
                bool HasAirBelowVertexOrRidge(int compIdx)
                {
                    List<int>? tris = incidentTris[compIdx];
                    if (tris == null || tris.Count == 0)
                        return false;

                    double minElev = double.PositiveInfinity;
                    foreach (int tid in tris) {
                        Index3i tv = Mesh.GetTriangle(tid);
                        for (int k = 0; k < 3; ++k) {
                            int u = tv[k];
                            if (vComponent[u] != compIdx)
                                continue;
                            for (int m = 1; m <= 2; ++m) {
                                int w = tv[(k + m) % 3];
                                Vector3d ev = scaledPts[w] - scaledPts[u];
                                if (!MeshSlicer.TrySafeNormalize(ev, out Vector3d eDir))
                                    continue;
                                double elev = vComponent[w] == compIdx ? 0.0 : eDir.Dot(buildDir);
                                if (elev < minElev)
                                    minElev = elev;
                            }
                        }
                    }
                    if (!MathUtil.IsFinite(minElev))
                        return false;

                    var edgeFaces = new Dictionary<(int, int), List<(double Cos, bool Down, bool Thin)>>();

                    foreach (int tid in tris) {
                        Index3i tv = Mesh.GetTriangle(tid);
                        bool facesDown = triDownDot[tid] > DownwardTolerance;
                        for (int k = 0; k < 3; ++k) {
                            int u = tv[k];
                            if (vComponent[u] != compIdx)
                                continue;
                            for (int m = 1; m <= 2; ++m) {
                                int w = tv[(k + m) % 3];
                                if (vComponent[w] == compIdx && w < u)
                                    continue;
                                int other = tv[(k + 3 - m) % 3];
                                Vector3d ev = scaledPts[w] - scaledPts[u];
                                if (!MeshSlicer.TrySafeNormalize(ev, out Vector3d eDir))
                                    continue;
                                double elev = vComponent[w] == compIdx ? 0.0 : eDir.Dot(buildDir);
                                if (elev > minElev + TieTolerance)
                                    continue;

                                int eid = Mesh.FindEdge(u, w);
                                if (eid != DMesh3.InvalidID && Mesh.IsBoundaryEdge(eid))
                                    return true;

                                Vector3d perpD = downDir - downDir.Dot(eDir) * eDir;
                                Vector3d toOther = scaledPts[other] - scaledPts[u];
                                Vector3d inFace = toOther - toOther.Dot(eDir) * eDir;
                                if (!MeshSlicer.TrySafeNormalize(perpD, out Vector3d perpDN) ||
                                    !MeshSlicer.TrySafeNormalize(inFace, out Vector3d inFaceN))
                                    continue;

                                double cosAng = inFaceN.Dot(perpDN);
                                bool isThin = inFace.Length < ThinFaceRatio * Math.Max(ev.Length, toOther.Length);
                                var key = u < w ? (u, w) : (w, u);
                                if (!edgeFaces.TryGetValue(key, out var list)) {
                                    list = new List<(double, bool, bool)>(2);
                                    edgeFaces[key] = list;
                                }
                                list.Add((cosAng, facesDown, isThin));
                            }
                        }
                    }

                    foreach (var kv in edgeFaces) {
                        var list = kv.Value;
                        double bestCos = double.NegativeInfinity;
                        bool anyThin = false;
                        for (int j = 0; j < list.Count; ++j) {
                            if (list[j].Cos > bestCos)
                                bestCos = list[j].Cos;
                            if (list[j].Thin)
                                anyThin = true;
                        }
                        double tol = anyThin ? ThinCosTolerance : TieTolerance;
                        for (int j = 0; j < list.Count; ++j) {
                            if (list[j].Cos >= bestCos - tol && list[j].Down)
                                return true;
                        }
                    }
                    return false;
                }

                for (int i = 0; i < plateauLists.Count; ++i) {
                    // A plateau with interior triangles faces the solid side opposite its interior normals;
                    // a floor whose interior triangles face +buildDir rests on solid material (#4638),
                    // unless an interior triangle borders an open edge (side unknown).
                    bool hasDownwardFace = plateauTriCount[i] > 0
                        ? (plateauHasDownInterior[i] || plateauHasBoundaryEdge[i])
                        : HasAirBelowVertexOrRidge(i);
                    if (!hasDownwardFace)
                        continue;

                    List<int> plateau = plateauLists[i];
                    plateau.Sort();
                    minVids.AddRange(plateau);
                    int r = Find(plateau[0]);
                    Vector3d sumPosS = Vector3d.Zero;
                    for (int k = 0; k < plateau.Count; ++k)
                        sumPosS += scaledPts[plateau[k]];
                    Vector3d avgPosS = sumPosS / plateau.Count;
                    Vector3d avgPos = new Vector3d(
                        MeshSlicer.ScaleByPow2(avgPosS.x, exp),
                        MeshSlicer.ScaleByPow2(avgPosS.y, exp),
                        MeshSlicer.ScaleByPow2(avgPosS.z, exp));
                    double worldH = MeshSlicer.ScaleByPow2(originH == 0.0 ? compMinH[r] : compMinH[r] + originH, exp);
                    minima.Add(new UnsupportedMinimum(
                        plateau.ToArray(),
                        worldH,
                        avgPos,
                        MeshSlicer.ScaleAreaByPow2(plateauAreaS[i], exp)));
                }

                minima.Sort((a, b) => {
                    int c = a.Height.CompareTo(b.Height);
                    return c != 0 ? c : a.VertexIds[0].CompareTo(b.VertexIds[0]);
                });
                minVids.Sort();
            }

            OverhangTriangleIds = overhangIds;
            OverhangArea = MeshSlicer.ScaleAreaByPow2(overhangAreaS, exp);
            TotalSurfaceArea = MeshSlicer.ScaleAreaByPow2(totalAreaS, exp);
            OverhangFraction = totalAreaS > 0.0 ? overhangAreaS / totalAreaS : 0.0;
            OverhangIslands = islands;
            UnsupportedMinima = minima;
            UnsupportedMinimumVertexIds = minVids;
            Status = OverhangAnalysisStatus.Success;
            Error = "";
            return Status;
        }

        private OverhangAnalysisStatus Fail(OverhangAnalysisStatus status, string message)
        {
            Status = status;
            Error = message;
            return status;
        }
    }
}
