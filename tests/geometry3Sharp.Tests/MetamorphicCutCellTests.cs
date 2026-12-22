using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using H = geometry3Sharp.Tests.MetamorphicGapHelpers;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Nightly fuzzing of <see cref="PolyhedralCutCellMesher"/> (#2139) on procedural seeded scenes, plan on #2235 (#2153 item 6), with fast PR-tier smoke cases.
    /// <para>
    /// A scene is 1 to 3 closed convex solids (box, cylinder, sphere, star prism, rotated, overlapping; every 4th seed in the frame scaled by 1000 and shifted to UTM),
    /// partitioned once by an exact <see cref="ExactMeshPartition"/> (rule per seed: lowest index wins or exact occupancy mask). The partition is then cut in up to
    /// three ways by one mesher each, from the same partition:
    /// </para>
    /// <list type="bullet">
    /// <item>(C1) honest status: Success, or a documented refusal (PartitionFailed, TopologyError, BudgetExceeded) with an error text, in at most 20 s;</item>
    /// <item>(C2) on Success the complex is conformal, both by the mesher's own metrics and by an independent raw audit of <see cref="PolyhedralMesh3.Faces"/> and
    /// <see cref="PolyhedralMesh3.Cells"/>: closed cells of positive exact volume, consistent <c>OwnerCell</c>/<c>NeighborCell</c>/<c>FaceReversed</c> incidence,
    /// direct forward/reverse loop traversal matching <c>GetOrientedOuterLoop</c>/<c>GetOrientedHoleLoops</c>, every directed cell edge paired 1-to-1 with its opposite,
    /// no dangling edge, no hanging node, exactly planar faces, finite vertices, nothing dropped. There is no exemption: a pinch or a touching cavity that is in the exact
    /// partition is valid output and gives a conformal complex; one that rounding made is a failure of the partition, reported as a refusal;</item>
    /// <item>(C3) volume conservation, two ways: (a) per material the exact rational sum of <c>cell.ExactVol6</c> equals the exact 6V of the rounded complex
    /// <c>Partition.ExtractMaterial(m)</c> on <c>2^ScaleExponent</c> (zero tolerance, no coordinate truncation), each <c>cell.Volume</c> equals <c>ExactVol6</c> bit for bit,
    /// and the material double equals <c>ExactReferenceVolume</c> bit for bit; (b) it lies in the exact enclosure <c>ExactMaterialVolumes</c> of the unrounded arrangement
    /// within the rounding cap of the partition (derived in <c>CellVolumeTolerance</c>);</item>
    /// <item>(C4) the modes agree: the cells of every mode partition the same exact regions, so the exact sums, and the doubles, of every material are equal bit for bit between the
    /// modes (a plane that moves a cut, a dropped face or a wrong sign changes them);</item>
    /// <item>(C5) reuse and determinism: <c>Compute()</c> twice on one instance and serial-vs-parallel (forced parallel handover via
    /// <c>gParallel.SmallLoopBudgetTicksOnThisThread = 1</c> vs <c>gParallel.SerialOnThisThread = true</c> with <c>ExactMeshPartition.ArrangementSingleShard = true</c>
    /// in both forward <c>0</c> and reverse <c>-1</c> <c>SerialOrderOnThisThread</c>) produce bit-for-bit identical <see cref="PolyhedralMesh3"/> (<c>ScaleExponent</c>,
    /// exact/double vertices, faces, <c>ExactPlane</c>, <c>PlaneNormal</c>, cells, <c>ExactVol6</c>, <c>FaceReversed</c>, volumes, areas, centroids) and
    /// identical deterministic <see cref="PolyhedralMeshMetrics"/>;</item>
    /// <item>(C6) <see cref="Similarity.All"/> invariance: exact <c>2^k</c> frames (<c>identity</c>, <c>scale 2^-10</c>, <c>scale 2^10</c>) are bit-for-bit identical in
    /// <see cref="PolyhedralMesh3"/> and scaled <see cref="PolyhedralMeshMetrics"/>; non-exact frames (<c>utm</c>, <c>1e-3</c>, <c>1e3</c>, <c>rotated</c>,
    /// <c>rotated, scale 1e-3, utm</c>) pass C2/C3/C7 and conserve every material's scaled volume within the combined <c>MaxRoundingBound</c> envelope;</item>
    /// <item>(C7) no cell crosses a cutting plane of its mode (volumes alone can not tell a missing cut).</item>
    /// </list>
    /// </summary>
    public class MetamorphicCutCellTests
    {
        readonly ITestOutputHelper output;
        public MetamorphicCutCellTests(ITestOutputHelper output) { this.output = output; }

        // ------------------------------------------------------------------ scenes

        static DMesh3 ConvexShape(Random rng)
        {
            switch (rng.Next(4)) {
                case 0:
                    return QuadBooleanScenarioShapes.Box(new Vector3d(-0.5 - 0.4 * rng.NextDouble(), -0.5 - 0.4 * rng.NextDouble(), -0.4 - 0.3 * rng.NextDouble()),
                        new Vector3d(0.5 + 0.4 * rng.NextDouble(), 0.5 + 0.4 * rng.NextDouble(), 0.4 + 0.3 * rng.NextDouble()), 2);
                case 1:
                    return QuadBooleanScenarioShapes.Cylinder(new Vector3d(0, 0, -0.5), new Vector3d(0, 0, 0.5), 0.4 + 0.3 * rng.NextDouble(), 10 + rng.Next(5), 2);
                case 2:
                    return QuadBooleanScenarioShapes.Sphere(Vector3d.Zero, 0.5 + 0.3 * rng.NextDouble(), 4);
                default:
                    return H.StarPrism(5 + rng.Next(3), 0.8, 0.4, 0.6);
            }
        }

        static DMesh3[] MakeScene(int seed, double scale, bool utm)
        {
            var rng = new Random(unchecked(seed * 7727 + 13));
            int n = 1 + rng.Next(3);
            var meshes = new DMesh3[n];
            for (int i = 0; i < n; ++i) {
                DMesh3 shape = ConvexShape(rng);
                Vector3d axis = new Vector3d(rng.NextDouble() + 0.1, rng.NextDouble() + 0.1, rng.NextDouble() + 0.1);
                shape = H.Rotated(shape, axis, rng.NextDouble() * 60.0, Vector3d.Zero);
                Vector3d shift = new Vector3d(0.7 * (rng.NextDouble() - 0.5), 0.7 * (rng.NextDouble() - 0.5), 0.5 * (rng.NextDouble() - 0.5)) + new Vector3d(0.35 * i, 0, 0);
                var m = H.Shifted(shape, shift);
                if (scale != 1.0 || utm) {
                    var r = new DMesh3(m);
                    Vector3d off = utm ? new Vector3d(632117.25, 5712043.5, 113.75) : Vector3d.Zero;
                    foreach (int v in r.VertexIndices()) r.SetVertex(v, scale * r.GetVertex(v) + off);
                    m = r;
                }
                meshes[i] = m;
            }
            return meshes;
        }

        static AxisAlignedBox3d SceneBounds(DMesh3[] meshes)
        {
            AxisAlignedBox3d bb = AxisAlignedBox3d.Empty;
            foreach (DMesh3 m in meshes)
                bb.Contain(H.TriBounds(m));
            return bb;
        }

        /// <summary>The cut of mode k (0 uniform grid, 1 direct B-rep, 2 custom planes, 3 adaptive octree) of a scene, with planes mapped by <paramref name="sim"/> when given.</summary>
        static PolyhedralCutCellMesher MakeMesher(ExactMeshPartition part, int mode, int seed, AxisAlignedBox3d refBox, AxisAlignedBox3d activeBox, Similarity sim = null)
        {
            var rng = new Random(unchecked(seed * 1217 + mode * 31 + 5));
            var mesher = new PolyhedralCutCellMesher(part);
            switch (mode) {
                case 0:
                    mesher.CutMode = PolyhedralCutMode.UniformGrid;
                    mesher.GridResolution = new Index3i(2 + rng.Next(4), 2 + rng.Next(4), 2 + rng.Next(3));
                    break;
                case 1:
                    mesher.CutMode = PolyhedralCutMode.DirectBRep;
                    break;
                case 2: {
                    mesher.CutMode = PolyhedralCutMode.CustomPlanes;
                    var planes = new List<RationalPlane>();
                    int np = 3 + rng.Next(6);
                    bool axisAlignedSim = sim != null && sim.Rotation.EpsilonEqual(Matrix3d.Identity, 0);
                    for (int i = 0; i < np; ++i) {
                        int axis = rng.Next(3);
                        // a dyadic position inside the box (a multiple of 1/64 of its extent, so on the grid of the planes of the other modes now and then)
                        double t = (1 + rng.Next(63)) / 64.0;
                        double refCoord = refBox.Min[axis] + t * (refBox.Max[axis] - refBox.Min[axis]);
                        double coord;
                        if (sim == null)
                            coord = refCoord;
                        else if (sim.IsExact)
                            coord = sim.Scale * refCoord;
                        else if (axisAlignedSim)
                            coord = sim.Apply(new Vector3d(refCoord, refCoord, refCoord))[axis];
                        else {
                            // Rotated frames place planes at the same fractions of the transformed box (a different geometric cut),
                            // so C4-style cell correspondence is not expected — only conformality and per-material volume conservation.
                            coord = activeBox.Min[axis] + t * (activeBox.Max[axis] - activeBox.Min[axis]);
                        }
                        planes.Add(RationalPlane.FromDouble(axis, coord));
                    }
                    mesher.CustomPlanes = planes;
                    break;
                }
                default:
                    mesher.CutMode = PolyhedralCutMode.AdaptiveOctree;
                    mesher.OctreeMinDepth = 1;
                    mesher.OctreeMaxDepth = 2 + rng.Next(2);
                    break;
            }
            return mesher;
        }

        static ExactMeshPartition Partition(DMesh3[] meshes, int seed, out double seconds, bool stress = false, bool singleShard = false)
        {
            var sw = Stopwatch.StartNew();
            PartitionMaterialRule rule = (unchecked((uint)seed) % 2u == 0u) ? PartitionMaterialRule.LowestIndexWins : PartitionMaterialRule.ExactOccupancyMask;
            bool absorb = true;
            if (stress) MetamorphicNewOpsTests.MakePartitionScene(seed, out _, out rule, out absorb);
            var p = new ExactMeshPartition(meshes.Select(m => new DMesh3(m)).ToArray()) {
                Rule = rule,
                AbsorbThinCells = absorb,
                SafeRounding = true,
                StrictRounding = true,
                ArrangementSingleShard = singleShard
            };
            p.Compute();
            seconds = sw.Elapsed.TotalSeconds;
            return p;
        }

        // ------------------------------------------------------------------ the checks

        /// <summary>
        /// The exact volume of a closed mesh of double coordinates, as the correctly rounded double of the exact rational (no summation error: BigInteger arithmetic on the
        /// coordinates as integers times one common power of two, signed tetrahedra against the first vertex). The cells of every mode are cut from the rounded complex of the
        /// partition, so the exact sum of their volumes is this same rational, and both doubles are its correct rounding: they must be equal bit for bit (C3 a).
        /// </summary>
        static double ExactReferenceVolume(DMesh3 mat)
        {
            var verts = mat.VertexIndices().ToList();
            var coords = new Dictionary<int, double[]>();
            int e0 = int.MaxValue;
            foreach (int v in verts) {
                Vector3d p = mat.GetVertex(v);
                coords[v] = new[] { p.x, p.y, p.z };
                foreach (double c in coords[v]) { if (c == 0.0) continue; DecomposeDouble(c, out _, out int e); if (e < e0) e0 = e; }
            }
            if (e0 == int.MaxValue) return 0.0;
            var big = new Dictionary<int, BigInteger[]>();
            foreach (int v in verts)
                big[v] = coords[v].Select(c => { if (c == 0.0) return BigInteger.Zero; DecomposeDouble(c, out BigInteger m, out int e); return m * BigInteger.Pow(2, e - e0); }).ToArray();
            BigInteger[] o = big[verts[0]];
            BigInteger sum = BigInteger.Zero;
            foreach (int t in mat.TriangleIndices()) {
                Index3i tri = mat.GetTriangle(t);
                BigInteger[] a = Sub(big[tri.a], o), b = Sub(big[tri.b], o), d = Sub(big[tri.c], o);
                sum += a[0] * (b[1] * d[2] - b[2] * d[1]) - a[1] * (b[0] * d[2] - b[2] * d[0]) + a[2] * (b[0] * d[1] - b[1] * d[0]);
            }
            return sum.IsZero ? 0.0 : ExactPoint3.ToDouble(sum, new BigInteger(6), 3 * e0);
        }

        static BigInteger[] Sub(BigInteger[] p, BigInteger[] q) => new[] { p[0] - q[0], p[1] - q[1], p[2] - q[2] };

        /// <summary>d = mantissa * 2^exponent exactly (signed integer mantissa)</summary>
        static void DecomposeDouble(double d, out BigInteger mantissa, out int exponent)
        {
            long bits = BitConverter.DoubleToInt64Bits(d);
            int exp = (int)((bits >> 52) & 0x7FF);
            long frac = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0) exp++; else frac |= 1L << 52;
            mantissa = (bits < 0 ? -1 : 1) * new BigInteger(frac);
            exponent = exp - 1075;
        }

        static bool TryExactGridCoord(double v, int scaleExp, out BigInteger coord)
        {
            if (v == 0.0) {
                coord = BigInteger.Zero;
                return true;
            }
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (e < scaleExp) {
                coord = BigInteger.Zero;
                return false;
            }
            coord = m << (e - scaleExp);
            return true;
        }

        static bool TryComputeExactDMeshVol6(DMesh3 mesh, int scaleExp, out ExactRational vol6)
        {
            BigInteger sum = BigInteger.Zero;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                Vector3d va = mesh.GetVertex(tri.a), vb = mesh.GetVertex(tri.b), vc = mesh.GetVertex(tri.c);
                if (!TryExactGridCoord(va.x, scaleExp, out BigInteger ax)
                    || !TryExactGridCoord(va.y, scaleExp, out BigInteger ay)
                    || !TryExactGridCoord(va.z, scaleExp, out BigInteger az)
                    || !TryExactGridCoord(vb.x, scaleExp, out BigInteger bx)
                    || !TryExactGridCoord(vb.y, scaleExp, out BigInteger by)
                    || !TryExactGridCoord(vb.z, scaleExp, out BigInteger bz)
                    || !TryExactGridCoord(vc.x, scaleExp, out BigInteger cx)
                    || !TryExactGridCoord(vc.y, scaleExp, out BigInteger cy)
                    || !TryExactGridCoord(vc.z, scaleExp, out BigInteger cz)) {
                    vol6 = ExactRational.Zero;
                    return false;
                }
                sum += ExactPoint3.Det3(ax, ay, az, bx, by, bz, cx, cy, cz);
            }
            vol6 = ExactRational.FromInteger(sum);
            return true;
        }

        static void AddLoopDirectedEdges(int[] loop, bool reversed, int vertexCount, Dictionary<long, int> edgeCounts, out bool hasBadEdge)
        {
            hasBadEdge = false;
            int n = loop.Length;
            for (int i = 0; i < n; ++i) {
                int u = reversed ? loop[n - 1 - i] : loop[i];
                int v = reversed ? loop[n - 1 - ((i + 1) % n)] : loop[(i + 1) % n];
                if (u < 0 || u >= vertexCount || v < 0 || v >= vertexCount || u == v) {
                    hasBadEdge = true;
                    return;
                }
                long key = (((long)u) << 32) | (uint)v;
                edgeCounts[key] = edgeCounts.TryGetValue(key, out int cnt) ? cnt + 1 : 1;
            }
        }

        /// <summary>
        /// Independent raw audit of <see cref="PolyhedralMesh3"/> half-faces, <c>cell.FaceReversed</c>, directed cell boundary edges,
        /// <c>GetOrientedOuterLoop</c>/<c>GetOrientedHoleLoops</c>, and per-cell <c>ExactVol6</c> vs <c>Volume</c> (C2 / C3a).
        /// </summary>
        static string CheckRawPolyhedralTopology(PolyhedralMesh3 mesh, ExactMeshPartition part, string label)
        {
            if (part.ExactMaterialVolumes.Count > 0 && (mesh.CellCount == 0 || mesh.FaceCount == 0 || mesh.VertexCount == 0))
                return $"{label}: empty PolyhedralMesh3 for non-empty partition (C2)";

            var cellFaceMap = new Dictionary<int, bool>[mesh.CellCount];
            for (int c = 0; c < mesh.CellCount; ++c) {
                PolyhedralCell cell = mesh.Cells[c];
                if (cell.CellId != c)
                    return $"{label}: Cell[{c}] CellId={cell.CellId} mismatch (C2)";
                if (cell.FaceIds.Length < 4 || cell.FaceIds.Length != cell.FaceReversed.Length)
                    return $"{label}: Cell[{c}] invalid FaceIds/FaceReversed length ({cell.FaceIds.Length}/{cell.FaceReversed.Length}) (C2)";
                var map = new Dictionary<int, bool>(cell.FaceIds.Length);
                for (int k = 0; k < cell.FaceIds.Length; ++k) {
                    int fi = cell.FaceIds[k];
                    if (fi < 0 || fi >= mesh.FaceCount)
                        return $"{label}: Cell[{c}] FaceIds[{k}]={fi} out of range (C2)";
                    if (map.ContainsKey(fi))
                        return $"{label}: Cell[{c}] duplicate FaceId {fi} (C2)";
                    map[fi] = cell.FaceReversed[k];
                }
                cellFaceMap[c] = map;
            }

            for (int fi = 0; fi < mesh.FaceCount; ++fi) {
                PolyhedralFace f = mesh.Faces[fi];
                if (f.FaceId != fi)
                    return $"{label}: Face[{fi}] FaceId={f.FaceId} mismatch (C2)";
                if (f.OuterLoop == null || f.OuterLoop.Length < 3)
                    return $"{label}: Face[{fi}] outer loop < 3 vertices (C2)";
                if (f.OwnerCell < 0 || f.OwnerCell >= mesh.CellCount)
                    return $"{label}: Face[{fi}] OwnerCell {f.OwnerCell} out of range (C2)";
                if (!cellFaceMap[f.OwnerCell].TryGetValue(fi, out bool ownerRev) || ownerRev)
                    return $"{label}: Face[{fi}] missing or reversed in OwnerCell {f.OwnerCell} (C2)";
                if (f.IsInternal) {
                    if (f.NeighborCell <= f.OwnerCell || f.NeighborCell >= mesh.CellCount)
                        return $"{label}: Face[{fi}] invalid NeighborCell {f.NeighborCell} (owner {f.OwnerCell}) (C2)";
                    if (!cellFaceMap[f.NeighborCell].TryGetValue(fi, out bool neighRev) || !neighRev)
                        return $"{label}: Face[{fi}] missing or unreversed in NeighborCell {f.NeighborCell} (C2)";
                }
            }

            var exactByMat = new Dictionary<int, List<ExactRational>>();
            for (int ci = 0; ci < mesh.CellCount; ++ci) {
                PolyhedralCell cell = mesh.Cells[ci];
                if (!(MathUtil.IsFinite(cell.Volume) && cell.Volume > 0.0
                    && MathUtil.IsFinite(cell.SurfaceArea) && cell.SurfaceArea > 0.0
                    && cell.Centroid.IsFinite && cell.ExactVol6.Sign > 0))
                    return $"{label}: Cell[{ci}] invalid volume/area/centroid (vol={cell.Volume:E3}, area={cell.SurfaceArea:E3}) (C2)";
                double exactCellVol = ExactPoint3.ToDouble(cell.ExactVol6.Num, cell.ExactVol6.Den * 6, 3 * mesh.ScaleExponent);
                if (BitConverter.DoubleToInt64Bits(cell.Volume) != BitConverter.DoubleToInt64Bits(exactCellVol))
                    return $"{label}: Cell[{ci}] Volume {cell.Volume:R} != ExactVol6 {exactCellVol:R} (C3a)";
                if (!exactByMat.TryGetValue(cell.MaterialId, out var list))
                    exactByMat[cell.MaterialId] = list = new List<ExactRational>();
                list.Add(cell.ExactVol6);

                var edgeCounts = new Dictionary<long, int>();
                for (int k = 0; k < cell.FaceIds.Length; ++k) {
                    int fi = cell.FaceIds[k];
                    bool rev = cell.FaceReversed[k];
                    PolyhedralFace f = mesh.Faces[fi];
                    if ((!rev && f.OwnerCell != ci) || (rev && f.NeighborCell != ci))
                        return $"{label}: Cell[{ci}] Face[{fi}] FaceReversed={rev} disagrees with (Owner={f.OwnerCell}, Neighbor={f.NeighborCell}) (C2)";

                    PolyhedralHalfFace hf = mesh.GetHalfFace(fi, ci);
                    int expectedTwin = rev ? f.OwnerCell : f.NeighborCell;
                    if (hf.FaceId != fi || hf.CellId != ci || hf.TwinCellId != expectedTwin || hf.IsReversed != rev)
                        return $"{label}: Cell[{ci}] Face[{fi}] GetHalfFace inconsistent (C2)";

                    int[] apiOuter = mesh.GetOrientedOuterLoop(fi, ci);
                    if (apiOuter.Length != f.OuterLoop.Length)
                        return $"{label}: Cell[{ci}] Face[{fi}] GetOrientedOuterLoop length mismatch (C2)";
                    for (int i = 0; i < apiOuter.Length; ++i) {
                        int expectedV = rev ? f.OuterLoop[f.OuterLoop.Length - 1 - i] : f.OuterLoop[i];
                        if (apiOuter[i] != expectedV)
                            return $"{label}: Cell[{ci}] Face[{fi}] GetOrientedOuterLoop disagrees with FaceReversed={rev} (C2)";
                    }

                    AddLoopDirectedEdges(f.OuterLoop, rev, mesh.VertexCount, edgeCounts, out bool outerBad);
                    if (outerBad)
                        return $"{label}: Cell[{ci}] Face[{fi}] degenerate or out-of-range outer edge (C2)";

                    int[][] apiHoles = mesh.GetOrientedHoleLoops(fi, ci);
                    if (apiHoles.Length != f.HoleLoops.Length)
                        return $"{label}: Cell[{ci}] Face[{fi}] GetOrientedHoleLoops count mismatch (C2)";
                    for (int h = 0; h < f.HoleLoops.Length; ++h) {
                        int[] hl = f.HoleLoops[h];
                        if (hl.Length < 3)
                            return $"{label}: Cell[{ci}] Face[{fi}] hole {h} < 3 vertices (C2)";
                        int[] apiHl = apiHoles[h];
                        if (apiHl.Length != hl.Length)
                            return $"{label}: Cell[{ci}] Face[{fi}] GetOrientedHoleLoops[{h}] length mismatch (C2)";
                        for (int i = 0; i < hl.Length; ++i) {
                            int expectedV = rev ? hl[hl.Length - 1 - i] : hl[i];
                            if (apiHl[i] != expectedV)
                                return $"{label}: Cell[{ci}] Face[{fi}] GetOrientedHoleLoops[{h}] disagrees with FaceReversed={rev} (C2)";
                        }
                        AddLoopDirectedEdges(hl, rev, mesh.VertexCount, edgeCounts, out bool holeBad);
                        if (holeBad)
                            return $"{label}: Cell[{ci}] Face[{fi}] degenerate or out-of-range hole edge (C2)";
                    }
                }
                foreach (var kv in edgeCounts) {
                    int u = (int)(kv.Key >> 32), v = (int)(kv.Key & 0xFFFFFFFF);
                    if (kv.Value != 1)
                        return $"{label}: Cell[{ci}] non-manifold directed edge ({u}->{v}) count={kv.Value} (C2)";
                    long opp = (((long)v) << 32) | (uint)u;
                    if (!edgeCounts.TryGetValue(opp, out int oppCnt) || oppCnt != 1)
                        return $"{label}: Cell[{ci}] unmatched directed edge ({u}->{v}) oppCount={oppCnt} (C2)";
                }
            }

            if (exactByMat.Count != part.ExactMaterialVolumes.Count)
                return $"{label}: raw cell material count {exactByMat.Count} != partition {part.ExactMaterialVolumes.Count} (C3a)";
            foreach (var kv in part.ExactMaterialVolumes) {
                if (!exactByMat.TryGetValue(kv.Key, out var terms))
                    return $"{label}: missing material {kv.Key} in raw cells (C3a)";
                ExactRational sum6 = ExactRational.Sum(terms);
                DMesh3 matSurf = part.ExtractMaterial(kv.Key);
                if (!TryComputeExactDMeshVol6(matSurf, mesh.ScaleExponent, out ExactRational partSurf6))
                    return $"{label}: material {kv.Key} partition vertex exponent < ScaleExponent {mesh.ScaleExponent} (C3a)";
                if (!sum6.Equals(partSurf6))
                    return $"{label}: material {kv.Key} exact cell 6V {sum6.ToDouble(3 * mesh.ScaleExponent):R} != partition surface 6V {partSurf6.ToDouble(3 * mesh.ScaleExponent):R} (C3a)";
            }

            return "";
        }

        /// <summary>Bit-for-bit equality of two <see cref="PolyhedralMesh3"/> results under an exact similarity transform (or Identity).</summary>
        static string CheckPolyhedralBitIdentical(PolyhedralMesh3 reference, PolyhedralMesh3 actual, Similarity s, string label)
        {
            if (s == null || !s.IsExact)
                throw new ArgumentException($"CheckPolyhedralBitIdentical requires an exact 2^k similarity (got '{s?.Name ?? "null"}').", nameof(s));
            int scaleShift = (int)Math.Round(Math.Log(s.Scale, 2.0));
            if (reference.VertexCount != actual.VertexCount)
                return $"{label}: VertexCount {actual.VertexCount} != {reference.VertexCount}";
            if (reference.VertexCount > 0 && actual.ScaleExponent != reference.ScaleExponent + scaleShift)
                return $"{label}: ScaleExponent {actual.ScaleExponent} != {reference.ScaleExponent + scaleShift}";
            if (reference.FaceCount != actual.FaceCount)
                return $"{label}: FaceCount {actual.FaceCount} != {reference.FaceCount}";
            if (reference.CellCount != actual.CellCount)
                return $"{label}: CellCount {actual.CellCount} != {reference.CellCount}";

            for (int v = 0; v < reference.VertexCount; ++v) {
                if (!reference.ExactVertices[v].Equals(actual.ExactVertices[v]))
                    return $"{label}: ExactVertices[{v}] differ";
                Vector3d back = s.Inverse(actual.Vertices[v]);
                if (BitConverter.DoubleToInt64Bits(reference.Vertices[v].x) != BitConverter.DoubleToInt64Bits(back.x)
                    || BitConverter.DoubleToInt64Bits(reference.Vertices[v].y) != BitConverter.DoubleToInt64Bits(back.y)
                    || BitConverter.DoubleToInt64Bits(reference.Vertices[v].z) != BitConverter.DoubleToInt64Bits(back.z))
                    return $"{label}: Vertices[{v}] bits differ ({reference.Vertices[v]} vs {back})";
            }

            for (int f = 0; f < reference.FaceCount; ++f) {
                PolyhedralFace rf = reference.Faces[f], af = actual.Faces[f];
                if (rf.OwnerCell != af.OwnerCell || rf.NeighborCell != af.NeighborCell)
                    return $"{label}: Face[{f}] cells ({af.OwnerCell},{af.NeighborCell}) != ({rf.OwnerCell},{rf.NeighborCell})";
                if (!rf.ExactPlane.Equals(af.ExactPlane))
                    return $"{label}: Face[{f}] ExactPlane differs";
                if (BitConverter.DoubleToInt64Bits(rf.PlaneNormal.x) != BitConverter.DoubleToInt64Bits(af.PlaneNormal.x)
                    || BitConverter.DoubleToInt64Bits(rf.PlaneNormal.y) != BitConverter.DoubleToInt64Bits(af.PlaneNormal.y)
                    || BitConverter.DoubleToInt64Bits(rf.PlaneNormal.z) != BitConverter.DoubleToInt64Bits(af.PlaneNormal.z))
                    return $"{label}: Face[{f}] PlaneNormal bits differ";
                if (!rf.OuterLoop.SequenceEqual(af.OuterLoop))
                    return $"{label}: Face[{f}] OuterLoop differs";
                if (rf.HoleLoops.Length != af.HoleLoops.Length)
                    return $"{label}: Face[{f}] HoleLoops count differs";
                for (int h = 0; h < rf.HoleLoops.Length; ++h)
                    if (!rf.HoleLoops[h].SequenceEqual(af.HoleLoops[h]))
                        return $"{label}: Face[{f}] HoleLoops[{h}] differs";
            }

            double areaScale = s.Scale * s.Scale;
            double volScale = areaScale * s.Scale;
            for (int c = 0; c < reference.CellCount; ++c) {
                PolyhedralCell rc = reference.Cells[c], ac = actual.Cells[c];
                if (rc.MaterialId != ac.MaterialId || rc.ShellCount != ac.ShellCount
                    || rc.IsConvex != ac.IsConvex || rc.IsStarShaped != ac.IsStarShaped || rc.IsPureHex != ac.IsPureHex)
                    return $"{label}: Cell[{c}] metadata differs";
                if (!rc.ExactVol6.Equals(ac.ExactVol6))
                    return $"{label}: Cell[{c}] ExactVol6 differs";
                if (!rc.FaceIds.SequenceEqual(ac.FaceIds) || !rc.FaceReversed.SequenceEqual(ac.FaceReversed))
                    return $"{label}: Cell[{c}] face incidence differs";
                if (BitConverter.DoubleToInt64Bits(rc.Volume) != BitConverter.DoubleToInt64Bits(ac.Volume / volScale))
                    return $"{label}: Cell[{c}] Volume bits differ";
                if (BitConverter.DoubleToInt64Bits(rc.SurfaceArea) != BitConverter.DoubleToInt64Bits(ac.SurfaceArea / areaScale))
                    return $"{label}: Cell[{c}] SurfaceArea bits differ";
                Vector3d cBack = s.Inverse(ac.Centroid);
                if (BitConverter.DoubleToInt64Bits(rc.Centroid.x) != BitConverter.DoubleToInt64Bits(cBack.x)
                    || BitConverter.DoubleToInt64Bits(rc.Centroid.y) != BitConverter.DoubleToInt64Bits(cBack.y)
                    || BitConverter.DoubleToInt64Bits(rc.Centroid.z) != BitConverter.DoubleToInt64Bits(cBack.z))
                    return $"{label}: Cell[{c}] Centroid bits differ";
            }
            return "";
        }

        /// <summary>Deterministic <see cref="PolyhedralMeshMetrics"/> equality (all counts, counters, and scaled summaries except WallMs).</summary>
        static string CheckMetricsBitIdentical(PolyhedralMeshMetrics reference, PolyhedralMeshMetrics actual, Similarity s, string label)
        {
            if (s == null || !s.IsExact)
                throw new ArgumentException($"CheckMetricsBitIdentical requires an exact 2^k similarity (got '{s?.Name ?? "null"}').", nameof(s));
            if (reference.CellCount != actual.CellCount || reference.PureHexCellCount != actual.PureHexCellCount
                || reference.CutCellCount != actual.CutCellCount || reference.FaceCount != actual.FaceCount
                || reference.InternalFaceCount != actual.InternalFaceCount
                || reference.MaterialInterfaceFaceCount != actual.MaterialInterfaceFaceCount
                || reference.BoundaryFaceCount != actual.BoundaryFaceCount || reference.VertexCount != actual.VertexCount
                || reference.ClosedCellCount != actual.ClosedCellCount
                || reference.PositiveVolumeCellCount != actual.PositiveVolumeCellCount
                || reference.ZeroOrNegativeVolumeCellCount != actual.ZeroOrNegativeVolumeCellCount
                || reference.DanglingEdgeCount != actual.DanglingEdgeCount
                || reference.MatchedInternalFaceCount != actual.MatchedInternalFaceCount
                || reference.UnmatchedInternalFaceCount != actual.UnmatchedInternalFaceCount
                || reference.HangingNodeCount != actual.HangingNodeCount
                || reference.CollinearFaceVertexCount != actual.CollinearFaceVertexCount
                || reference.ExactNonPlanarFaceCount != actual.ExactNonPlanarFaceCount
                || reference.ConvexCellCount != actual.ConvexCellCount
                || reference.StarShapedCellCount != actual.StarShapedCellCount
                || reference.InvalidFaceLoopCount != actual.InvalidFaceLoopCount
                || reference.NonManifoldCellEdgeCount != actual.NonManifoldCellEdgeCount
                || reference.CollidingDoubleVertexCount != actual.CollidingDoubleVertexCount
                || reference.DroppedUnclosedLoopCount != actual.DroppedUnclosedLoopCount
                || reference.DroppedZeroAreaLoopCount != actual.DroppedZeroAreaLoopCount
                || reference.DroppedUnassignedHoleCount != actual.DroppedUnassignedHoleCount
                || reference.SliceFaceVisitCount != actual.SliceFaceVisitCount
                || reference.ConvexCheckEdgeVisitCount != actual.ConvexCheckEdgeVisitCount
                || reference.AllMaterialsWithinExactInterval != actual.AllMaterialsWithinExactInterval)
                return $"{label}: Metrics counts/counters differ (sliceVisits {actual.SliceFaceVisitCount} vs {reference.SliceFaceVisitCount}, convexEdgeVisits {actual.ConvexCheckEdgeVisitCount} vs {reference.ConvexCheckEdgeVisitCount})";

            double volScale = s.Scale * s.Scale * s.Scale;
            if (BitConverter.DoubleToInt64Bits(reference.TotalVolume) != BitConverter.DoubleToInt64Bits(actual.TotalVolume / volScale)
                || BitConverter.DoubleToInt64Bits(reference.MinCellVolume) != BitConverter.DoubleToInt64Bits(actual.MinCellVolume / volScale)
                || BitConverter.DoubleToInt64Bits(reference.MedianCellVolume) != BitConverter.DoubleToInt64Bits(actual.MedianCellVolume / volScale)
                || BitConverter.DoubleToInt64Bits(reference.MaxCellVolume) != BitConverter.DoubleToInt64Bits(actual.MaxCellVolume / volScale)
                || BitConverter.DoubleToInt64Bits(reference.MinCutCellVolumeRatio) != BitConverter.DoubleToInt64Bits(actual.MinCutCellVolumeRatio)
                || BitConverter.DoubleToInt64Bits(reference.MinGridCellVolumeRatio) != BitConverter.DoubleToInt64Bits(actual.MinGridCellVolumeRatio)
                || BitConverter.DoubleToInt64Bits(reference.TotalVolumeError) != BitConverter.DoubleToInt64Bits(actual.TotalVolumeError / volScale)
                || BitConverter.DoubleToInt64Bits(reference.MaxRelativeVolumeError) != BitConverter.DoubleToInt64Bits(actual.MaxRelativeVolumeError)
                || BitConverter.DoubleToInt64Bits(reference.MaxFacePlanarityError) != BitConverter.DoubleToInt64Bits(actual.MaxFacePlanarityError / s.Scale))
                return $"{label}: Metrics double summaries differ";
            if (reference.MaterialVolumes.Count != actual.MaterialVolumes.Count || reference.CellsPerMaterial.Count != actual.CellsPerMaterial.Count)
                return $"{label}: Metrics per-material dictionary sizes differ";
            foreach (var kv in reference.MaterialVolumes)
                if (!actual.MaterialVolumes.TryGetValue(kv.Key, out double av)
                    || BitConverter.DoubleToInt64Bits(kv.Value) != BitConverter.DoubleToInt64Bits(av / volScale))
                    return $"{label}: Metrics MaterialVolumes[{kv.Key}] bits differ";
            foreach (var kv in reference.CellsPerMaterial)
                if (!actual.CellsPerMaterial.TryGetValue(kv.Key, out int ac) || ac != kv.Value)
                    return $"{label}: Metrics CellsPerMaterial[{kv.Key}] differ";
            return "";
        }

        /// <summary>
        /// The tolerance of C3, derived. ExactMaterialVolumes encloses the volume of the UNROUNDED exact arrangement; the cells are cut from the rounded complex (vertices at
        /// double coordinates, each within MaxRoundingBound of its exact position, so every point of a boundary triangle moves by at most that), and a boundary that moves by at most
        /// e everywhere changes the volume by at most e times the area it sweeps: e * (A_before + A_after) = at most 2 e A of the material's boundary A (the areas differ by a few
        /// e / edge, absorbed by the factor 2 against 1 + 1). Plus one correct rounding of the exact sum to double (2^-52 relative). With no rounding (e = 0: dyadic scenes) the
        /// tolerance is that last rounding only.
        /// </summary>
        static double CellVolumeTolerance(ExactMeshPartition part, int material, double volume)
        {
            DMesh3 mat = part.ExtractMaterial(material);
            double area = mat == null || mat.TriangleCount == 0 ? 0.0 : Invariance.Area(mat);
            return 2.0 * part.MaxRoundingBound * area + Math.Abs(volume) * Math.Pow(2.0, -52);
        }

        static string CheckConformalAndConserved(PolyhedralCutCellMesher mesher, ExactMeshPartition part, string label)
        {
            PolyhedralMeshMetrics m = mesher.Metrics;
            if (mesher.Result == null || m == null) return $"{label}: Success without a result (C2)";
            if (!m.IsFullyConformal) return $"{label}: not fully conformal (conf={m.InterfaceConformityFraction}, unmatched={m.UnmatchedInternalFaceCount}, dangling={m.DanglingEdgeCount}, closed={m.ClosedCellCount}/{m.CellCount}, posVol={m.PositiveVolumeCellCount}/{m.CellCount}, hanging={m.HangingNodeCount}, nonPlanar={m.ExactNonPlanarFaceCount}) (C2)";
            if (m.InterfaceConformityFraction != 1.0 || m.UnmatchedInternalFaceCount != 0 || m.DanglingEdgeCount != 0 || m.HangingNodeCount != 0 || m.ExactNonPlanarFaceCount != 0)
                return $"{label}: conformity counters (C2)";
            if (m.CellCount != m.ClosedCellCount || m.CellCount != m.PositiveVolumeCellCount || m.ZeroOrNegativeVolumeCellCount != 0)
                return $"{label}: cells not all closed with positive volume (C2)";
            if (m.InvalidFaceLoopCount != 0 || m.NonManifoldCellEdgeCount != 0 || m.DroppedUnclosedLoopCount != 0 || m.DroppedZeroAreaLoopCount != 0 || m.DroppedUnassignedHoleCount != 0)
                return $"{label}: dropped or invalid loops (C2)";
            foreach (Vector3d v in mesher.Result.Vertices)
                if (!v.IsFinite) return $"{label}: non-finite vertex (C2)";

            // Independent raw audit of Faces, Cells, FaceReversed, directed edges, and ExactVol6
            string rawErr = CheckRawPolyhedralTopology(mesher.Result, part, label);
            if (rawErr != "") return rawErr;

            // C3: (a) the exact volume of the rounded complex the cells are cut from, bit for bit (ExactReferenceVolume), (b) the exact enclosure of the unrounded arrangement within the rounding cap (CellVolumeTolerance; loose)
            foreach (var kv in part.ExactMaterialVolumes) {
                if (!m.MaterialVolumes.TryGetValue(kv.Key, out double v)) return $"{label}: material {kv.Key} has no cell (C3)";
                double tol = CellVolumeTolerance(part, kv.Key, v);
                DMesh3 matMesh = part.ExtractMaterial(kv.Key);
                double refVol = ExactReferenceVolume(matMesh);
                if (v != refVol)
                    return $"{label}: material {kv.Key} cell volume {v:R} differs from the exact volume of the rounded complex {refVol:R} (C3)";
                if (!(v >= kv.Value.Lo - tol && v <= kv.Value.Hi + tol))
                    return $"{label}: material {kv.Key} volume {v:R} outside the exact enclosure [{kv.Value.Lo:R}, {kv.Value.Hi:R}] by more than the rounding bound {tol:R} (C3)";
            }
            if (m.MaterialVolumes.Count != part.ExactMaterialVolumes.Count) return $"{label}: {m.MaterialVolumes.Count} materials against {part.ExactMaterialVolumes.Count} in the partition (C3)";
            return "";
        }

        /// <summary>
        /// C7: no cell crosses a cutting plane. Volumes do not tell a missing cut (any cut of a region has the same volume), so the planes of the mode are checked on the cells
        /// themselves: along the axis of a plane every vertex of a cell lies on one side of it (or on it). Custom planes are dyadic, so the vertices on them are exact doubles and the
        /// test has no tolerance; the planes of the grid and of the octree (the centre planes of depth 1) are rational, their double position and the vertices on them differ by
        /// rounding, so a crossing deeper than 1e-9 of the box diagonal counts.
        /// </summary>
        static string CheckNoCellCrossesAPlane(PolyhedralCutCellMesher mesher, int mode, AxisAlignedBox3d box, string label)
        {
            var planes = new List<(int axis, double pos, double tol, bool surfaceCellsOnly)>();
            double tolRational = 1e-9 * box.DiagonalLength;
            if (mode == 2) {
                foreach (RationalPlane rp in mesher.CustomPlanes) {
                    double pos = rp.ToDouble();
                    if (pos > box.Min[rp.Axis] && pos < box.Max[rp.Axis]) planes.Add((rp.Axis, pos, 0.0, false));
                }
            } else if (mode == 0) {
                Index3i n = mesher.GridResolution;
                for (int axis = 0; axis < 3; ++axis)
                    for (int k = 1; k < n[axis]; ++k)
                        planes.Add((axis, box.Min[axis] + k * (box.Max[axis] - box.Min[axis]) / n[axis], tolRational, false));
            } else if (mode == 3) {
                // the centre planes (OctreeMinDepth = 1 refines every cell once) cut every cell; the refinement goes on at the cells that touch the boundary or an interface of the
                // materials, down to OctreeMaxDepth, so these cells must not cross any plane of the dyadic grid of that depth (a refinement level that is skipped leaves them across)
                for (int axis = 0; axis < 3; ++axis) {
                    planes.Add((axis, 0.5 * (box.Min[axis] + box.Max[axis]), tolRational, false));
                    int div = 1 << mesher.OctreeMaxDepth;
                    for (int k = 1; k < div; ++k)
                        planes.Add((axis, box.Min[axis] + k * (box.Max[axis] - box.Min[axis]) / div, tolRational, true));
                }
            }
            if (planes.Count == 0) return "";
            PolyhedralMesh3 mesh = mesher.Result;
            foreach (PolyhedralCell cell in mesh.Cells) {
                double[] lo = { double.MaxValue, double.MaxValue, double.MaxValue }, hi = { double.MinValue, double.MinValue, double.MinValue };
                foreach (int fid in cell.FaceIds)
                    foreach (int vid in mesh.Faces[fid].OuterLoop) {
                        Vector3d v = mesh.Vertices[vid];
                        for (int a = 0; a < 3; ++a) { if (v[a] < lo[a]) lo[a] = v[a]; if (v[a] > hi[a]) hi[a] = v[a]; }
                    }
                bool onSurface = cell.FaceIds.Any(fid => mesh.Faces[fid].IsBoundary || mesh.IsMaterialInterface(fid));
                foreach (var pl in planes)
                    if ((!pl.surfaceCellsOnly || onSurface) && lo[pl.axis] < pl.pos - pl.tol && hi[pl.axis] > pl.pos + pl.tol)
                        return $"{label}: cell {cell.CellId} spans [{lo[pl.axis]:R}, {hi[pl.axis]:R}] along axis {pl.axis} across the plane {pl.pos:R} (C7)";
            }
            return "";
        }

        /// <summary>
        /// Checks one <see cref="Similarity"/> frame against a reference cut-cell result for a given set of modes.
        /// Exact <c>2^k</c> frames verify full bit-for-bit equality of <see cref="PolyhedralMesh3"/> and <see cref="PolyhedralMeshMetrics"/>;
        /// non-exact frames verify C2/C3/C7 and per-material scaled volume conservation within the combined <c>MaxRoundingBound</c> envelope.
        /// </summary>
        static string CheckSimilarityFrame(
            DMesh3[] refScene, ExactMeshPartition refPart, AxisAlignedBox3d refBox,
            IReadOnlyList<(int mode, PolyhedralMesh3 mesh, PolyhedralMeshMetrics metrics)> refRuns,
            int seed, bool stress, Similarity sim, string label, bool requireSuccess)
        {
            string frameLabel = $"{label} [{sim.Name}]";
            DMesh3[] tScene = refScene.Select(m => Invariance.Transformed(m, sim)).ToArray();
            ExactMeshPartition tPart = Partition(tScene, seed, out double ps, stress);
            if (ps > H.SingleOpLimitSeconds) return $"{frameLabel}: partition took {ps:F1} s (C6)";
            if (tPart.Status != PartitionStatus.Success || !tPart.RoundingClean) {
                if (sim.IsExact || requireSuccess)
                    return $"{frameLabel}: partition failed ({tPart.Status} {tPart.Error}) where success was required (C6)";
                bool honest = (tPart.Status == PartitionStatus.RoundingNotClean || tPart.Status == PartitionStatus.BudgetExceeded) && !string.IsNullOrEmpty(tPart.Error);
                return honest ? "" : $"{frameLabel}: dishonest partition status {tPart.Status} (clean={tPart.RoundingClean}) \"{tPart.Error}\" (C6)";
            }

            AxisAlignedBox3d tBox = SceneBounds(tScene);
            double maxAbs = Math.Max(
                Math.Max(Math.Abs(refBox.Min.x), Math.Abs(refBox.Max.x)),
                Math.Max(Math.Max(Math.Abs(refBox.Min.y), Math.Abs(refBox.Max.y)), Math.Max(Math.Abs(refBox.Min.z), Math.Abs(refBox.Max.z))));
            double refSize = Math.Max(1.0, Math.Max(refBox.DiagonalLength, maxAbs));
            double relTol = Math.Max(1e-10, 64.0 * sim.Resolution(refSize));
            double volScale = sim.Scale * sim.Scale * sim.Scale;
            double refMaxDisp = refPart.SafeRounding ? refPart.MaxRoundingBound : 0.0;
            double tMaxDisp = tPart.SafeRounding ? tPart.MaxRoundingBound / sim.Scale : 0.0;
            double combinedMaxDisp = 2.0 * (refMaxDisp + tMaxDisp);

            foreach (var run in refRuns) {
                string ml = $"{frameLabel} mode {run.mode}";
                PolyhedralCutCellMesher tMesher = MakeMesher(tPart, run.mode, seed, refBox, tBox, sim);
                var sw = Stopwatch.StartNew();
                bool ok = tMesher.Compute();
                if (sw.Elapsed.TotalSeconds > H.SingleOpLimitSeconds) return $"{ml}: took {sw.Elapsed.TotalSeconds:F1} s (C6)";
                if (!ok) {
                    if (sim.IsExact || requireSuccess)
                        return $"{ml}: Compute() failed ({tMesher.Status} {tMesher.Error}) where success was required (C6)";
                    bool doc = (tMesher.Status == PolyhedralMesherStatus.TopologyError
                        || tMesher.Status == PolyhedralMesherStatus.BudgetExceeded
                        || tMesher.Status == PolyhedralMesherStatus.PartitionFailed)
                        && !string.IsNullOrEmpty(tMesher.Error);
                    if (!doc) return $"{ml}: dishonest failure ({tMesher.Status} {tMesher.Error}) (C6)";
                    continue;
                }
                if (tMesher.Status != PolyhedralMesherStatus.Success)
                    return $"{ml}: Compute() true with status {tMesher.Status} (C6)";

                string r = CheckConformalAndConserved(tMesher, tPart, ml);
                if (r != "") return r;
                r = CheckNoCellCrossesAPlane(tMesher, run.mode, tBox, ml);
                if (r != "") return r;

                if (sim.IsExact) {
                    string bitDiff = CheckPolyhedralBitIdentical(run.mesh, tMesher.Result, sim, ml);
                    if (bitDiff != "") return bitDiff + " (C6)";
                    string metDiff = CheckMetricsBitIdentical(run.metrics, tMesher.Metrics, sim, ml);
                    if (metDiff != "") return metDiff + " (C6)";
                } else {
                    var refVols = run.metrics.MaterialVolumes;
                    var gotVols = tMesher.Metrics.MaterialVolumes;
                    double refTotal = refVols.Values.Sum();
                    double gotTotal = gotVols.Values.Sum() / volScale;
                    double totalBoundaryArea = 0.0;
                    var allMats = new HashSet<int>(refVols.Keys);
                    allMats.UnionWith(gotVols.Keys);
                    foreach (int mat in allMats) {
                        bool hasRef = refVols.TryGetValue(mat, out double rv);
                        bool hasGot = gotVols.TryGetValue(mat, out double gvRaw);
                        double gv = gvRaw / volScale;
                        double matArea;
                        if (hasRef) {
                            DMesh3 refSurf = refPart.ExtractMaterial(mat);
                            matArea = refSurf == null || refSurf.TriangleCount == 0 ? 0.0 : Invariance.Area(refSurf);
                            totalBoundaryArea += matArea;
                        } else {
                            DMesh3 gotSurf = tPart.ExtractMaterial(mat);
                            matArea = gotSurf == null || gotSurf.TriangleCount == 0 ? 0.0 : Invariance.Area(gotSurf) / (sim.Scale * sim.Scale);
                        }
                        double matAllowed = matArea * combinedMaxDisp + relTol * Math.Max(1e-300, Math.Max(Math.Abs(rv), Math.Abs(refTotal)));
                        if (hasRef != hasGot && !(Math.Max(rv, gv) <= matAllowed))
                            return $"{ml}: material {mat} presence differs (ref={rv:R}, got={gv:R} > allowed={matAllowed:E3}) (C6)";
                        double matErr = Math.Abs(gv - rv);
                        if (!(matErr <= matAllowed))
                            return $"{ml}: material {mat} scaled volume {gv:R} vs ref {rv:R} (absErr={matErr:E3} > allowed={matAllowed:E3}) (C6)";
                    }
                    double totalAllowed = totalBoundaryArea * combinedMaxDisp + relTol * Math.Max(1e-300, Math.Abs(refTotal));
                    double totalErr = Math.Abs(gotTotal - refTotal);
                    if (!(totalErr <= totalAllowed))
                        return $"{ml}: scaled total volume {gotTotal:R} vs ref {refTotal:R} (absErr={totalErr:E3} > allowed={totalAllowed:E3}) (C6)";
                }
            }
            return "";
        }

        /// <summary>Checks one scene; "" if all hold. <paramref name="refused"/> counts documented refusals, <paramref name="meshed"/> successful modes.</summary>
        internal static string CheckScene(int seed, bool farAndScaled, bool withFrame, out int meshed, out int refused, bool checkSerialParallel = false, bool checkAllSimilarities = false)
        {
            meshed = 0; refused = 0;
            // every 5th seed is a stress scene of the partition fuzz (near-coplanar tet tip, sandwich, grazing tet, acute wedge; ulp-scale features), cut by modes 0 and 1 only
            bool stress = (unchecked((uint)seed) % 5u == 4u) && !farAndScaled;
            DMesh3[] scene = stress ? MetamorphicNewOpsTests.MakePartitionScene(seed, out _, out _, out _) : MakeScene(seed, farAndScaled ? 1000.0 : 1.0, farAndScaled);
            string label = $"cut-cell seed {seed}{(farAndScaled ? " (scaled 1000, UTM)" : "")}{(stress ? " (partition stress scene)" : "")}";
            ExactMeshPartition part;
            double ps;
            if (checkSerialParallel) {
                // Force small parallel loops to hand over to worker threads so C5b never compares serial with serial on small scenes.
                long prevBudget = gParallel.SmallLoopBudgetTicksOnThisThread;
                try {
                    gParallel.SmallLoopBudgetTicksOnThisThread = 1;
                    part = Partition(scene, seed, out ps, stress);
                } finally {
                    gParallel.SmallLoopBudgetTicksOnThisThread = prevBudget;
                }
            } else {
                part = Partition(scene, seed, out ps, stress);
            }
            if (ps > H.SingleOpLimitSeconds) return $"{label}: partition took {ps:F1} s";
            if (part.Status != PartitionStatus.Success || !part.RoundingClean) {
                // the partition of the scene is not clean (honest refusal of the partition): not a scene for the mesher
                refused++;
                bool honest = (part.Status == PartitionStatus.RoundingNotClean || part.Status == PartitionStatus.BudgetExceeded) && !string.IsNullOrEmpty(part.Error);
                return honest || part.Status == PartitionStatus.Success ? "" : $"{label}: partition status {part.Status}, error \"{part.Error}\"";
            }
            AxisAlignedBox3d box = SceneBounds(scene);
            var runs = new List<(int mode, PolyhedralMesh3 mesh, PolyhedralMeshMetrics metrics, Dictionary<int, double> vol)>();
            uint uSeed = unchecked((uint)seed);
            // Rotate starting mode by uSeed % 4 so runs[0] (used by C5a reuse, C5b serial=parallel, and Nightly C6) covers all 4 modes equally.
            for (int mi = 0; mi < 4; ++mi) {
                int mode = (int)((uSeed + (uint)mi) % 4u);
                if (mode != (int)(uSeed % 4u) && mode != 1 && mode != (int)((uSeed + 1u) % 4u)) continue;   // 3 of the 4 modes per seed (direct B-rep always: the reference cut)
                if (stress && mode > 1) continue;
                string ml = $"{label} mode {mode}";
                var mesher = MakeMesher(part, mode, seed, box, box);
                var sw = Stopwatch.StartNew();
                bool ok;
                if (checkSerialParallel && runs.Count == 0) {
                    long prevBudget = gParallel.SmallLoopBudgetTicksOnThisThread;
                    try {
                        gParallel.SmallLoopBudgetTicksOnThisThread = 1;
                        ok = mesher.Compute();
                    } finally {
                        gParallel.SmallLoopBudgetTicksOnThisThread = prevBudget;
                    }
                } else {
                    ok = mesher.Compute();
                }
                if (sw.Elapsed.TotalSeconds > H.SingleOpLimitSeconds) return $"{ml}: took {sw.Elapsed.TotalSeconds:F1} s";
                if (!ok) {
                    bool doc = (mesher.Status == PolyhedralMesherStatus.TopologyError || mesher.Status == PolyhedralMesherStatus.BudgetExceeded || mesher.Status == PolyhedralMesherStatus.PartitionFailed)
                        && !string.IsNullOrEmpty(mesher.Error);
                    if (!doc) return $"{ml}: Compute() false with status {mesher.Status}, error \"{mesher.Error}\" (C1)";
                    refused++;
                    continue;
                }
                if (mesher.Status != PolyhedralMesherStatus.Success) return $"{ml}: Compute() true with status {mesher.Status} (C1)";
                string r = CheckConformalAndConserved(mesher, part, ml);
                if (r != "") return r;
                r = CheckNoCellCrossesAPlane(mesher, mode, box, ml);
                if (r != "") return r;
                meshed++;
                PolyhedralMesh3 firstResult = mesher.Result;
                PolyhedralMeshMetrics firstMetrics = mesher.Metrics;
                runs.Add((mode, firstResult, firstMetrics, new Dictionary<int, double>(firstMetrics.MaterialVolumes)));

                // C5a: reuse (second Compute() on the same instance must be bit-for-bit identical in PolyhedralMesh3 and Metrics)
                if (runs.Count == 1) {
                    if (!mesher.Compute() || mesher.Status != PolyhedralMesherStatus.Success)
                        return $"{ml}: second Compute() on the instance failed: {mesher.Status} {mesher.Error} (C5)";
                    string reuseDiff = CheckPolyhedralBitIdentical(firstResult, mesher.Result, Similarity.Identity, ml + " reuse");
                    if (reuseDiff != "") return reuseDiff + " (C5)";
                    string reuseMetDiff = CheckMetricsBitIdentical(firstMetrics, mesher.Metrics, Similarity.Identity, ml + " reuse");
                    if (reuseMetDiff != "") return reuseMetDiff + " (C5)";
                }
            }

            // C4: the exact sums of every material are the same rational in every mode, so the doubles are equal bit for bit
            for (int k = 1; k < runs.Count; ++k)
                foreach (var kv in runs[0].vol)
                    if (!runs[k].vol.TryGetValue(kv.Key, out double v) || v != kv.Value)
                        return $"{label}: material {kv.Key} volume {kv.Value:R} (mode {runs[0].mode}) against {(runs[k].vol.TryGetValue(kv.Key, out double w) ? w.ToString("R") : "missing")} (mode {runs[k].mode}) (C4)";

            // C5b: forced-parallel handover (SmallLoopBudgetTicksOnThisThread = 1) vs serial (SerialOnThisThread = true + ArrangementSingleShard = true)
            // in both forward (0) and reverse (-1) loop order, bit-for-bit identical in PolyhedralMesh3 and Metrics.
            if (checkSerialParallel && runs.Count > 0) {
                var first = runs[0];
                foreach (int serialOrder in new[] { 0, -1 }) {
                    string orderLabel = serialOrder == 0 ? "serial(fwd)=parallel" : "serial(rev)=parallel";
                    ExactMeshPartition serialPart;
                    PolyhedralCutCellMesher serialMesher;
                    double sps;
                    bool serialOk;
                    bool prevSerial = gParallel.SerialOnThisThread;
                    int prevOrder = gParallel.SerialOrderOnThisThread;
                    try {
                        gParallel.SerialOnThisThread = true;
                        gParallel.SerialOrderOnThisThread = serialOrder;
                        serialPart = Partition(scene, seed, out sps, stress, singleShard: true);
                        if (sps > H.SingleOpLimitSeconds) return $"{label}: {orderLabel} partition took {sps:F1} s (C5)";
                        if (serialPart.Status != PartitionStatus.Success || !serialPart.RoundingClean)
                            return $"{label}: {orderLabel} partition status {serialPart.Status} (clean={serialPart.RoundingClean}) vs parallel Success (C5)";
                        serialMesher = MakeMesher(serialPart, first.mode, seed, box, box);
                        serialOk = serialMesher.Compute();
                    } finally {
                        gParallel.SerialOrderOnThisThread = prevOrder;
                        gParallel.SerialOnThisThread = prevSerial;
                    }
                    if (!serialOk || serialMesher.Status != PolyhedralMesherStatus.Success)
                        return $"{label} mode {first.mode}: {orderLabel} Compute() failed ({serialMesher.Status} {serialMesher.Error}) (C5)";
                    string serialDiff = CheckPolyhedralBitIdentical(first.mesh, serialMesher.Result, Similarity.Identity, $"{label} mode {first.mode} {orderLabel}");
                    if (serialDiff != "") return serialDiff + " (C5)";
                    string serialMetDiff = CheckMetricsBitIdentical(first.metrics, serialMesher.Metrics, Similarity.Identity, $"{label} mode {first.mode} {orderLabel}");
                    if (serialMetDiff != "") return serialMetDiff + " (C5)";
                }
            }

            // C6: Similarity invariance — full Similarity.All() when requested, or exact 2^k frame (alternating 2^10 and 2^-10)
            if (runs.Count > 0 && !farAndScaled) {
                var firstOnly = new[] { (runs[0].mode, runs[0].mesh, runs[0].metrics) };
                if (checkAllSimilarities) {
                    foreach (Similarity sim in Similarity.All()) {
                        string simErr = CheckSimilarityFrame(scene, part, box, firstOnly, seed, stress, sim, label, requireSuccess: false);
                        if (simErr != "") return simErr;
                    }
                } else if (withFrame) {
                    Similarity exactSim = (uSeed % 2u == 0u) ? Similarity.Pow2Large : Similarity.Pow2Small;
                    string simErr = CheckSimilarityFrame(scene, part, box, firstOnly, seed, stress, exactSim, label, requireSuccess: true);
                    if (simErr != "") return simErr;
                }
            }
            return "";
        }

        // ------------------------------------------------------------------ tests

        // PR-tier smoke tests (fast, < 5 s): all 4 modes + UTM, including raw half-face audit, bit-identical reuse, and serial = parallel
        [Theory]
        [InlineData(0, false)] [InlineData(1, false)] [InlineData(2, false)] [InlineData(3, false)] [InlineData(5, true)]
        public void CutCells_Smoke_PropertiesHoldOnASeededScene(int seed, bool farAndScaled)
        {
            string r = CheckScene(seed, farAndScaled, withFrame: false, out int meshed, out int refused, checkSerialParallel: true);
            Assert.True(r == "", r);
            Assert.True(meshed > 0, "no mode produced a complex");
        }

        // PR-tier Similarity.All() smoke test (fast, < 5 s per frame): every frame of Similarity.All() across all 4 CutModes
        // (exact 2^k frames bit-identical in PolyhedralMesh3 + Metrics; all frames required to succeed and conserve per-material volumes)
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CutCells_Smoke_SimilarityAll_BitIdenticalOnExactFrames(string simName)
        {
            Similarity sim = Similarity.ByName(simName);
            const int seed = 0;
            DMesh3[] scene = MakeScene(seed, 1.0, utm: false);
            ExactMeshPartition refPart = Partition(scene, seed, out _);
            Assert.True(refPart.Status == PartitionStatus.Success && refPart.RoundingClean, $"ref partition failed: {refPart.Status} {refPart.Error}");
            AxisAlignedBox3d refBox = SceneBounds(scene);

            var refRuns = new List<(int mode, PolyhedralMesh3 mesh, PolyhedralMeshMetrics metrics)>(4);
            for (int mode = 0; mode < 4; ++mode) {
                PolyhedralCutCellMesher refMesher = MakeMesher(refPart, mode, seed, refBox, refBox);
                Assert.True(refMesher.Compute() && refMesher.Status == PolyhedralMesherStatus.Success, $"ref mode {mode} failed: {refMesher.Status} {refMesher.Error}");
                string chk = CheckConformalAndConserved(refMesher, refPart, $"ref seed {seed} mode {mode}");
                Assert.True(chk == "", chk);
                refRuns.Add((mode, refMesher.Result, refMesher.Metrics));
            }

            string err = CheckSimilarityFrame(scene, refPart, refBox, refRuns, seed, stress: false, sim, $"cut-cell smoke seed {seed}", requireSuccess: true);
            Assert.True(err == "", err);
        }

        // Nightly: the run is the check (rotating seeds, up to 3 cuts of every scene with raw half-face audit, reuse, serial=parallel, exact 2^k bit-identity and periodic Similarity.All(), ~60-90 s, above the 10 s of the PR tier)
        [Fact, Trait("Category", "Nightly")]
        public void Nightly_PolyhedralCutCellMesher_SeedsOfTheDay()
        {
            int baseSeed = H.ResolveNightlyBase(DateTime.UtcNow, Environment.GetEnvironmentVariable(H.NightlyOverrideVariable), Environment.GetEnvironmentVariable(NightlySeeds.OverrideVariable));
            output.WriteLine($"PolyhedralCutCellMesher nightly base seed {baseSeed} (repeat with {H.NightlyOverrideVariable}={baseSeed})");
            var failures = new List<string>();
            var wall = Stopwatch.StartNew();
            int total = 0, meshed = 0, refused = 0, serialChecked = 0, simAllChecked = 0;
            for (int i = 0; i < 200 && wall.Elapsed.TotalMinutes < 6.0; ++i, ++total) {
                bool far = (i % 4 == 3);
                bool doSerial = (i % 7 == 0); // coprime to 4 (far) and 5 (stress)
                bool doSimAll = (i % 17 == 0) && !far; // coprime to 4 and 5: full Similarity.All() across rotating modes/scenes
                bool doExactFrame = (i % 3 == 0) && !far && !doSimAll;
                if (!NightlyReplay.Wants(baseSeed + 400 + i)) continue;
                string r = CheckScene(baseSeed + 400 + i, farAndScaled: far, withFrame: doExactFrame, out int m, out int f, checkSerialParallel: doSerial, checkAllSimilarities: doSimAll);
                meshed += m; refused += f;
                if (m > 0) {
                    if (doSerial) serialChecked++;
                    if (doSimAll) simAllChecked++;
                }
                if (r != "") failures.Add(r);
            }
            output.WriteLine($"{total} scenes, {meshed} cuts meshed, {refused} documented refusals ({serialChecked} serial=parallel, {simAllChecked} Similarity.All), {wall.Elapsed.TotalSeconds:F0} s");
            Assert.True(failures.Count == 0, $"cut-cell nightly base {baseSeed}: {failures.Count} failure(s):\n" + string.Join("\n", failures.Take(NightlyReplay.Shown)));
            Assert.True(NightlyReplay.Active || meshed + refused >= total, $"only {meshed} cuts and {refused} refusals for {total} scenes");
            Assert.True(NightlyReplay.Active || serialChecked > 0 && simAllChecked > 0, $"expected serial=parallel and Similarity.All coverage (got {serialChecked}, {simAllChecked})");
        }
    }
}
