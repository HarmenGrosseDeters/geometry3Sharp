using System;
using System.Collections.Generic;
using g3;

namespace LigniteDesktop
{
    /// <summary>
    /// Conforming multi-layer tetrahedral mesh built from a <see cref="GeologyModel"/> by exact
    /// diagonal prism subdivision (Dompierre et al. 1999). Adjacent layers share exact vertices
    /// and interface triangles (zero gaps when <c>minThicknessM == 0</c>, zero T-junctions, zero
    /// alpha-wrap volume drift, and zero boundary deviation on the input layer surfaces).
    /// </summary>
    public sealed class LayeredTetResult
    {
        public TetMesh3 Mesh { get; init; }
        /// <summary> Index into <see cref="GeologyModel.Layers"/> for each tetrahedron in <see cref="Mesh"/>. </summary>
        public int[] TetLayerIndex { get; init; }
        /// <summary> Material class (<see cref="GeoLayer.Cls"/>) for each tetrahedron in <see cref="Mesh"/>. </summary>
        public int[] TetMaterialClass { get; init; }
        /// <summary> Exact signed-volume sum (m³) per layer (Neumaier compensated sum using each tet's first vertex as local origin). </summary>
        public double[] LayerVolumeM3 { get; init; }
        public double TotalVolumeM3 { get; init; }
        /// <summary> Count of zero-volume / pinched candidate tetrahedra skipped. </summary>
        public int DegenerateSkipped { get; init; }
        public int LayerCount { get; init; }

        /// <summary>
        /// Extracts a standalone closed, positively-oriented, compacted <see cref="TetMesh3"/>
        /// containing only tetrahedra of <paramref name="layerIndex"/> (with outward boundary facets).
        /// Disconnected pinch-out islands that touch only at a single vertex or edge are separated
        /// into disjoint vertex sets so the extracted boundary stays a closed 2-manifold.
        /// </summary>
        public TetMesh3 ExtractLayer(int layerIndex)
        {
            if (layerIndex < 0 || layerIndex >= LayerCount)
                throw new ArgumentOutOfRangeException(nameof(layerIndex));

            var sub = new TetMesh3();
            var vmap = new Dictionary<int, int>();
            int MapV(int oldV)
            {
                if (!vmap.TryGetValue(oldV, out int nv)) {
                    nv = sub.Vertices.Count;
                    sub.Vertices.Add(Mesh.Vertices[oldV]);
                    vmap[oldV] = nv;
                }
                return nv;
            }

            for (int c = 0; c < Mesh.Tets.Count; ++c) {
                if (TetLayerIndex[c] != layerIndex) continue;
                var t = Mesh.Tets[c];
                sub.Tets.Add(new Index4i(MapV(t.a), MapV(t.b), MapV(t.c), MapV(t.d)));
            }
            LayeredTetMesher.SplitPinchedComponents(sub);
            sub.BoundaryTriangles.AddRange(LayeredTetMesher.ExtractBoundaryTriangles(sub.Tets));
            return sub;
        }
    }

    /// <summary>
    /// Exact 2.5D layered prism-to-tetrahedron mesher for <see cref="GeologyModel"/> columns
    /// (addresses thin-slab alpha-wrap volume drift and boundary deviation, issue #2964).
    /// Every vertical quad edge uses the canonical column-index diagonal rule
    /// (<c>(min_bot, max_top)</c>, Dompierre et al. 1999) so neighboring prisms and layers are
    /// strictly conforming, including across pinch-outs where layer thickness drops to zero.
    /// </summary>
    public static class LayeredTetMesher
    {
        /// <summary> Default maximum emitted tetrahedron count before failing loudly (Class 14 budget cap). </summary>
        public const long MaxTets = 20_000_000L;

        /// <summary>
        /// Builds one conforming multi-layer <see cref="TetMesh3"/> covering all layers of <paramref name="model"/>.
        /// Layers must share one common grid (<c>Nx</c>, <c>Ny</c>, <c>X0</c>, <c>Y0</c>, <c>Cell</c>).
        /// When <paramref name="minThicknessM"/> &gt; 0, columns with thickness &lt;= <paramref name="minThicknessM"/>
        /// are pinched out before overlap detection (which can intentionally leave voids between adjacent layers;
        /// pass <c>0.0</c> for strict zero-gap conformance).
        /// When <paramref name="terrainTopZ"/> is supplied, layer tops and bases are clamped node-wise to
        /// <c>min(z, terrainTopZ(x, y))</c> (piecewise-linear truncation on the layer grid triangles).
        /// Throws <see cref="InvalidOperationException"/> if surviving layers overlap vertically at any node.
        /// For a single-layer build, disconnected pinch-out islands touching only at a vertex or edge are
        /// separated so the resulting boundary remains a closed 2-manifold.
        /// </summary>
        public static LayeredTetResult Build(
            GeologyModel model,
            double minThicknessM = 0.0,
            Func<double, double, double> terrainTopZ = null,
            long maxTets = MaxTets)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (model.Layers == null || model.Layers.Count == 0)
                throw new ArgumentException("Geology model must contain at least one layer.", nameof(model));
            if (!double.IsFinite(minThicknessM) || minThicknessM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(minThicknessM));
            if (maxTets < 1)
                throw new ArgumentOutOfRangeException(nameof(maxTets));

            var refTop = model.Layers[0]?.Top ?? throw new ArgumentException("Layer 0 has null Top grid.", nameof(model));
            int nx = refTop.Nx, ny = refTop.Ny;
            if (nx < 2 || ny < 2)
                throw new ArgumentException($"Grid must be at least 2x2 (got {nx}x{ny}).", nameof(model));
            if (!double.IsFinite(refTop.Cell) || !(refTop.Cell > 0.0) || !double.IsFinite(refTop.X0) || !double.IsFinite(refTop.Y0))
                throw new ArgumentException("Grid origin and cell size must be finite with positive cell size.", nameof(model));
            if (!double.IsFinite(refTop.X0 + (nx - 1) * refTop.Cell) || !double.IsFinite(refTop.Y0 + (ny - 1) * refTop.Cell))
                throw new ArgumentException("Grid extent overflows finite floating-point coordinates.", nameof(model));

            int layerCount = model.Layers.Count;
            int nCols = checked(nx * ny);
            for (int k = 0; k < layerCount; ++k) {
                var l = model.Layers[k] ?? throw new ArgumentException($"Layer {k} is null.", nameof(model));
                CheckGridMatches(l.Top, refTop, $"Layer[{k}].Top");
                if (l.Base != null) CheckGridMatches(l.Base, refTop, $"Layer[{k}].Base");
            }

            // Upfront budget guard against excessive allocation on unpinched grids (exact check also runs during emission).
            long worstCasePerLayer = (long)(nx - 1) * (ny - 1) * 6L;
            if (worstCasePerLayer > maxTets || layerCount > maxTets / Math.Max(1L, worstCasePerLayer))
                throw new ArgumentOutOfRangeException(nameof(model),
                    $"Grid ({nx}x{ny}, {layerCount} layers, up to {worstCasePerLayer * (double)layerCount:F0} tets) exceeds maxTets ({maxTets}).");

            double[] terr = null;
            if (terrainTopZ != null) {
                terr = new double[nCols];
                for (int j = 0; j < ny; ++j) {
                    double y = refTop.Y0 + j * refTop.Cell;
                    for (int i = 0; i < nx; ++i) {
                        double z = terrainTopZ(refTop.X0 + i * refTop.Cell, y);
                        if (!double.IsFinite(z))
                            throw new ArgumentException($"terrainTopZ returned non-finite elevation {z} at ({i},{j}).", nameof(terrainTopZ));
                        terr[j * nx + i] = z;
                    }
                }
            }

            // Compute clamped top/base elevations per layer per column and verify no inter-layer vertical overlap.
            var zTopAll = new double[layerCount][];
            var zBotAll = new double[layerCount][];
            List<(double bot, double top, int layer)>[] colIntervals = null;
            if (layerCount >= 2) {
                colIntervals = new List<(double, double, int)>[nCols];
                for (int q = 0; q < nCols; ++q) colIntervals[q] = new List<(double, double, int)>(layerCount);
            }

            for (int k = 0; k < layerCount; ++k) {
                var l = model.Layers[k];
                var ztArr = new double[nCols];
                var zbArr = new double[nCols];
                zTopAll[k] = ztArr;
                zBotAll[k] = zbArr;
                for (int q = 0; q < nCols; ++q) {
                    double zt = l.Top.Z[q];
                    double zb = l.Base != null ? l.Base.Z[q] : zt - GeologyModel.FloorBelowM;
                    if (!double.IsFinite(zt) || !double.IsFinite(zb))
                        throw new InvalidOperationException($"Non-finite elevation in layer {k} ('{l.Name}') at node {q}.");
                    if (terr != null) {
                        zt = Math.Min(zt, terr[q]);
                        zb = Math.Min(zb, terr[q]);
                    }
                    if (zb > zt || (zt - zb) <= minThicknessM) zb = zt; // pinch-out / below threshold
                    ztArr[q] = zt;
                    zbArr[q] = zb;
                    if (colIntervals != null && zt > zb) colIntervals[q].Add((zb, zt, k));
                }
            }

            if (colIntervals != null) {
                for (int q = 0; q < nCols; ++q) {
                    var list = colIntervals[q];
                    if (list.Count < 2) continue;
                    list.Sort((a, b) => {
                        int cmp = a.bot.CompareTo(b.bot);
                        if (cmp != 0) return cmp;
                        cmp = a.top.CompareTo(b.top);
                        return cmp != 0 ? cmp : a.layer.CompareTo(b.layer);
                    });
                    for (int m = 1; m < list.Count; ++m) {
                        if (list[m].bot < list[m - 1].top) {
                            throw new InvalidOperationException(
                                $"Layers {list[m - 1].layer} and {list[m].layer} overlap vertically at node {q} " +
                                $"([{list[m - 1].bot}, {list[m - 1].top}] vs [{list[m].bot}, {list[m].top}]).");
                        }
                    }
                }
            }

            // Shared vertex deduplication keyed by (columnIndex, IEEE754 double bits of z) so touching layers
            // and pinched nodes share exact vertex IDs.
            var mesh = new TetMesh3();
            var vCache = new Dictionary<(int q, long zBits), int>();
            int GetOrAddVertex(int q, double z)
            {
                long bits = BitConverter.DoubleToInt64Bits(z == 0.0 ? 0.0 : z); // normalize -0.0 to +0.0
                var key = (q, bits);
                if (!vCache.TryGetValue(key, out int vid)) {
                    int i = q % nx, j = q / nx;
                    vid = mesh.Vertices.Count;
                    mesh.Vertices.Add(new Vector3d(refTop.X0 + i * refTop.Cell, refTop.Y0 + j * refTop.Cell, z));
                    vCache[key] = vid;
                }
                return vid;
            }

            var tetLayers = new List<int>();
            var tetClasses = new List<int>();
            int degenerateSkipped = 0;

            void EmitTet(int a, int b, int c, int d, int layerIdx, int cls)
            {
                if (a == b || a == c || a == d || b == c || b == d || c == d) {
                    degenerateSkipped++;
                    return;
                }
                Vector3d va = mesh.Vertices[a], vb = mesh.Vertices[b], vc = mesh.Vertices[c], vd = mesh.Vertices[d];
                int ori = ExactPredicates.Orient3d(va, vb, vc, vd);
                if (ori == 0) {
                    degenerateSkipped++;
                    return;
                }
                if (mesh.Tets.Count >= maxTets)
                    throw new InvalidOperationException($"Emitted tetrahedron count exceeds maxTets ({maxTets}).");
                if (ori < 0) (a, b) = (b, a);
                mesh.Tets.Add(new Index4i(a, b, c, d));
                tetLayers.Add(layerIdx);
                tetClasses.Add(cls);
            }

            void EmitPrism(int q0, int q1, int q2, int layerIdx, int cls, double[] ztArr, double[] zbArr)
            {
                // Canonical ascending column order so every shared vertical quad gets diagonal (min_bot, max_top).
                if (q0 > q1) (q0, q1) = (q1, q0);
                if (q1 > q2) (q1, q2) = (q2, q1);
                if (q0 > q1) (q0, q1) = (q1, q0);

                double zb0 = zbArr[q0], zt0 = ztArr[q0];
                double zb1 = zbArr[q1], zt1 = ztArr[q1];
                double zb2 = zbArr[q2], zt2 = ztArr[q2];
                if (zt0 <= zb0 && zt1 <= zb1 && zt2 <= zb2) {
                    degenerateSkipped += 3;
                    return;
                }

                int b0 = GetOrAddVertex(q0, zb0), t0 = zt0 > zb0 ? GetOrAddVertex(q0, zt0) : b0;
                int b1 = GetOrAddVertex(q1, zb1), t1 = zt1 > zb1 ? GetOrAddVertex(q1, zt1) : b1;
                int b2 = GetOrAddVertex(q2, zb2), t2 = zt2 > zb2 ? GetOrAddVertex(q2, zt2) : b2;

                // Dompierre et al. (1999) conforming 3-tet prism decomposition for q0 < q1 < q2:
                EmitTet(b0, b1, b2, t2, layerIdx, cls);
                EmitTet(b0, b1, t1, t2, layerIdx, cls);
                EmitTet(b0, t0, t1, t2, layerIdx, cls);
            }

            // Emit strictly matching GeoGrid.ToMesh() / GeologyModel.BuildLayerSolid diagonals: (q00,q10,q11) and (q00,q11,q01).
            for (int k = 0; k < layerCount; ++k) {
                int cls = model.Layers[k].Cls;
                var ztArr = zTopAll[k];
                var zbArr = zBotAll[k];
                for (int j = 0; j + 1 < ny; ++j) {
                    for (int i = 0; i + 1 < nx; ++i) {
                        int q00 = j * nx + i, q10 = q00 + 1, q01 = q00 + nx, q11 = q01 + 1;
                        EmitPrism(q00, q10, q11, k, cls, ztArr, zbArr);
                        EmitPrism(q00, q11, q01, k, cls, ztArr, zbArr);
                    }
                }
            }

            if (layerCount == 1)
                SplitPinchedComponents(mesh);

            mesh.BoundaryTriangles.AddRange(ExtractBoundaryTriangles(mesh.Tets));

            // Neumaier compensated volume sum per layer using each tet's first vertex as local origin.
            var layerVols = new double[layerCount];
            var layerComp = new double[layerCount];
            for (int c = 0; c < mesh.Tets.Count; ++c) {
                var t = mesh.Tets[c];
                int k = tetLayers[c];
                Vector3d a = mesh.Vertices[t.a];
                double v = (mesh.Vertices[t.b] - a).Cross(mesh.Vertices[t.c] - a).Dot(mesh.Vertices[t.d] - a) / 6.0;
                double s = layerVols[k] + v;
                layerComp[k] += Math.Abs(layerVols[k]) >= Math.Abs(v) ? (layerVols[k] - s) + v : (v - s) + layerVols[k];
                layerVols[k] = s;
            }
            double totalVol = 0.0;
            for (int k = 0; k < layerCount; ++k) {
                layerVols[k] += layerComp[k];
                totalVol += layerVols[k];
            }

            return new LayeredTetResult {
                Mesh = mesh,
                TetLayerIndex = tetLayers.ToArray(),
                TetMaterialClass = tetClasses.ToArray(),
                LayerVolumeM3 = layerVols,
                TotalVolumeM3 = totalVol,
                DegenerateSkipped = degenerateSkipped,
                LayerCount = layerCount
            };
        }

        /// <summary> Convenience helper meshing a single <see cref="GeoLayer"/> with zero alpha-wrap drift. </summary>
        public static LayeredTetResult BuildSingleLayer(GeoLayer layer, double minThicknessM = 0.0, Func<double, double, double> terrainTopZ = null, long maxTets = MaxTets)
        {
            if (layer == null) throw new ArgumentNullException(nameof(layer));
            var model = new GeologyModel();
            model.Layers.Add(layer);
            return Build(model, minThicknessM, terrainTopZ, maxTets);
        }

        /// <summary>
        /// Splits vertices shared across distinct face-connected tetrahedron components so disconnected
        /// pinch-out islands touching only at a single vertex or edge become separate closed 2-manifold components.
        /// </summary>
        internal static void SplitPinchedComponents(TetMesh3 mesh)
        {
            int nt = mesh.Tets.Count;
            if (nt <= 1) return;

            var parent = new int[nt];
            for (int i = 0; i < nt; ++i) parent[i] = i;
            int Find(int x)
            {
                while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; }
                return x;
            }
            void Union(int a, int b)
            {
                a = Find(a); b = Find(b);
                if (a != b) { if (a < b) parent[b] = a; else parent[a] = b; }
            }

            var faceOwner = new Dictionary<(int, int, int), int>(nt * 2);
            for (int c = 0; c < nt; ++c) {
                var t = mesh.Tets[c];
                for (int i = 0; i < 4; ++i) {
                    int a = t[Delaunay3.FacetIndices[i, 0]];
                    int b = t[Delaunay3.FacetIndices[i, 1]];
                    int d = t[Delaunay3.FacetIndices[i, 2]];
                    var key = Canonical(a, b, d);
                    var rev = Canonical(a, d, b);
                    if (faceOwner.TryGetValue(rev, out int other))
                        Union(c, other);
                    else
                        faceOwner[key] = c;
                }
            }

            // Duplicate any vertex referenced by more than one face-connected tet component.
            var seen = new Dictionary<(int comp, int vid), int>(mesh.Vertices.Count);
            var origVerts = new List<Vector3d>(mesh.Vertices);
            var firstComp = new int[origVerts.Count];
            Array.Fill(firstComp, -1);

            for (int c = 0; c < nt; ++c) {
                int comp = Find(c);
                var t = mesh.Tets[c];
                for (int i = 0; i < 4; ++i) {
                    int v = t[i];
                    if (firstComp[v] == -1) {
                        firstComp[v] = comp;
                        seen[(comp, v)] = v;
                    } else if (firstComp[v] != comp) {
                        var ck = (comp, v);
                        if (!seen.TryGetValue(ck, out int nv)) {
                            nv = mesh.Vertices.Count;
                            mesh.Vertices.Add(origVerts[v]);
                            seen[ck] = nv;
                        }
                        t[i] = nv;
                    }
                }
                mesh.Tets[c] = t;
            }
        }

        /// <summary>
        /// Extracts every unpaired oriented facet from <paramref name="tets"/> using
        /// <see cref="Delaunay3.FacetIndices"/> (matching <see cref="TetMeshQuality.NotValidReason"/>).
        /// Throws <see cref="InvalidOperationException"/> if any oriented facet appears twice with the same orientation.
        /// </summary>
        internal static List<Index3i> ExtractBoundaryTriangles(IReadOnlyList<Index4i> tets)
        {
            var faces = new Dictionary<(int, int, int), Index3i>(tets.Count * 2);
            for (int c = 0; c < tets.Count; ++c) {
                Index4i t = tets[c];
                for (int i = 0; i < 4; ++i) {
                    int a = t[Delaunay3.FacetIndices[i, 0]];
                    int b = t[Delaunay3.FacetIndices[i, 1]];
                    int d = t[Delaunay3.FacetIndices[i, 2]];
                    var key = Canonical(a, b, d);
                    if (faces.ContainsKey(key))
                        throw new InvalidOperationException($"Conforming facet error: oriented facet {key} occurs twice (tet {c}).");
                    faces[key] = new Index3i(a, b, d);
                }
            }
            var boundary = new List<Index3i>();
            foreach (var kv in faces) {
                var rev = Canonical(kv.Key.Item1, kv.Key.Item3, kv.Key.Item2);
                if (!faces.ContainsKey(rev))
                    boundary.Add(kv.Value);
            }
            return boundary;
        }

        static (int, int, int) Canonical(int a, int b, int c)
        {
            if (a <= b && a <= c) return (a, b, c);
            if (b <= a && b <= c) return (b, c, a);
            return (c, a, b);
        }

        static void CheckGridMatches(GeoGrid g, GeoGrid refG, string name)
        {
            if (g == null) throw new ArgumentException($"{name} is null.");
            if (g.Nx != refG.Nx || g.Ny != refG.Ny || g.X0 != refG.X0 || g.Y0 != refG.Y0 || g.Cell != refG.Cell)
                throw new ArgumentException($"{name} grid ({g.Nx}x{g.Ny} @ ({g.X0},{g.Y0}) cell={g.Cell}) does not match reference grid ({refG.Nx}x{refG.Ny} @ ({refG.X0},{refG.Y0}) cell={refG.Cell}).");
            if (g.Z == null || g.Z.Length != g.Nx * g.Ny)
                throw new ArgumentException($"{name} Z array length mismatch.");
        }
    }
}
