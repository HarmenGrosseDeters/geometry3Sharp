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
    /// Nightly fuzzing of <see cref="PolyhedralCutCellMesher"/> (#2139) on procedural seeded scenes, plan on #2235 (#2153 item 6), one fast PR-tier smoke case per mode.
    /// <para>
    /// A scene is 1 to 3 closed convex solids (box, cylinder, sphere, star prism, rotated, overlapping; every 4th seed in the frame scaled by 1000 and shifted to UTM),
    /// partitioned once by an exact <see cref="ExactMeshPartition"/> (rule per seed: lowest index wins or exact occupancy mask). The partition is then cut in up to
    /// three ways by one mesher each, from the same partition:
    /// </para>
    /// <list type="bullet">
    /// <item>(C1) honest status: Success, or a documented refusal (PartitionFailed, TopologyError, BudgetExceeded) with an error text, in at most 20 s;</item>
    /// <item>(C2) on Success the complex is conformal, as the mesher's own metrics say: closed cells of positive exact volume, every internal face matched by its twin, no dangling edge,
    /// no hanging node, exactly planar faces, nothing dropped. There is no exemption: a pinch or a touching cavity that is in the exact partition is valid output and gives a
    /// conformal complex; one that rounding made is a failure of the partition, reported as a refusal;</item>
    /// <item>(C3) volume conservation, two ways: (a) the exact sum of the cell volumes of a material, converted to double, equals the exact volume of the material in the rounded complex
    /// the cells are cut from, bit for bit (both are the correct rounding of one rational: no tolerance); (b) it lies in the exact enclosure
    /// <c>ExactMaterialVolumes</c> of the unrounded arrangement within the rounding cap of the partition (derived in CellVolumeTolerance; loose, 1e-5 of the box);</item>
    /// <item>(C4) the modes agree: the cells of every mode partition the same exact regions, so the exact sums, and the doubles, of every material are equal bit for bit between the
    /// modes (a plane that moves a cut, a dropped face or a wrong sign changes them);</item>
    /// <item>(C7) no cell crosses a cutting plane of its mode (volumes alone can not tell a missing cut);</item>
    /// <item>(C5) reuse: Compute() twice on one instance gives the same counts and volumes;</item>
    /// <item>(C6) in an exact frame (scale 2^10, no rounding) counts are equal and the volumes scale by 2^30 bit for bit (nightly only).</item>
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
            var rng = new Random(seed * 7727 + 13);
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

        /// <summary>the cut of mode k (0 uniform grid, 1 direct B-rep, 2 custom planes, 3 adaptive octree) of a scene, planes in the scene's own frame (scaled by planeScale)</summary>
        static PolyhedralCutCellMesher MakeMesher(ExactMeshPartition part, int mode, int seed, AxisAlignedBox3d box, double planeScale)
        {
            var rng = new Random(seed * 1217 + mode * 31 + 5);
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
                    for (int i = 0; i < np; ++i) {
                        int axis = rng.Next(3);
                        double lo = box.Min[axis], hi = box.Max[axis];
                        // a dyadic position inside the box (a multiple of 1/64 of its extent, so on the grid of the planes of the other modes now and then)
                        double t = (1 + rng.Next(63)) / 64.0;
                        planes.Add(RationalPlane.FromDouble(axis, lo + t * (hi - lo)));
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

        static ExactMeshPartition Partition(DMesh3[] meshes, int seed, out double seconds, bool stress = false)
        {
            var sw = Stopwatch.StartNew();
            PartitionMaterialRule rule = seed % 2 == 0 ? PartitionMaterialRule.LowestIndexWins : PartitionMaterialRule.ExactOccupancyMask;
            bool absorb = true;
            if (stress) MetamorphicNewOpsTests.MakePartitionScene(seed, out _, out rule, out absorb);
            var p = new ExactMeshPartition(meshes.Select(m => new DMesh3(m)).ToArray()) {
                Rule = rule, AbsorbThinCells = absorb,
                SafeRounding = true, StrictRounding = true
            };
            p.Compute();
            seconds = sw.Elapsed.TotalSeconds;
            return p;
        }

        // ------------------------------------------------------------------ the checks

        /// <summary>
        /// The tolerance of C3, derived. ExactMaterialVolumes encloses the volume of the UNROUNDED exact arrangement; the cells are cut from the rounded complex (vertices at
        /// double coordinates, each within MaxRoundingBound of its exact position, so every point of a boundary triangle moves by at most that), and a boundary that moves by at most
        /// e everywhere changes the volume by at most e times the area it sweeps: e * (A_before + A_after) = at most 2 e A of the material's boundary A (the areas differ by a few
        /// e / edge, absorbed by the factor 2 against 1 + 1). Plus one correct rounding of the exact sum to double (2^-52 relative). With no rounding (e = 0: dyadic scenes) the
        /// tolerance is that last rounding only.
        /// </summary>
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

        /// <summary>
        /// The tolerance of C3, derived. ExactMaterialVolumes encloses the volume of the UNROUNDED exact arrangement; the cells are cut from the rounded complex (vertices at
        /// double coordinates, each within MaxRoundingBound of its exact position, so every point of a boundary triangle moves by at most that), and a boundary that moves by at most
        /// e everywhere changes the volume by at most e times the area it sweeps: e * (A_before + A_after) = at most 2 e A of the material's boundary A (the areas differ by a few
        /// e / edge, absorbed by the factor 2 against 1 + 1). Plus one correct rounding of the exact sum to double (2^-52 relative). With no rounding (e = 0: dyadic scenes) the
        /// tolerance is that last rounding only.
        /// </summary>
        /// <summary>
        /// The volume of a closed material mesh of the partition by the signed tetrahedra against its first vertex, and the rounding bound of that double sum:
        /// every term has a relative error of a few 2^-53 (three differences, a determinant) and a sum of N terms adds at most N 2^-53 of the sum of the absolute terms,
        /// so (N + 16) 2^-52 of that sum covers it. The cells of every mode are cut from this same rounded complex, so their exact volume sum must equal this volume within the bound.
        /// </summary>
        static double ReferenceVolume(DMesh3 mat, out double bound)
        {
            Vector3d c = mat.GetVertex(mat.VertexIndices().First());
            double sum = 0, abs = 0;
            foreach (int t in mat.TriangleIndices()) {
                Index3i tri = mat.GetTriangle(t);
                Vector3d a = mat.GetVertex(tri.a) - c, b = mat.GetVertex(tri.b) - c, d = mat.GetVertex(tri.c) - c;
                double term = a.Dot(b.Cross(d)) / 6.0;
                sum += term; abs += Math.Abs(term);
            }
            bound = (mat.TriangleCount + 16) * Math.Pow(2.0, -52) * abs;
            return sum;
        }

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
            var planes = new List<(int axis, double pos, double tol)>();
            double tolRational = 1e-9 * box.DiagonalLength;
            if (mode == 2) {
                foreach (RationalPlane rp in mesher.CustomPlanes) {
                    double pos = rp.ToDouble();
                    if (pos > box.Min[rp.Axis] && pos < box.Max[rp.Axis]) planes.Add((rp.Axis, pos, 0.0));
                }
            } else if (mode == 0) {
                Index3i n = mesher.GridResolution;
                for (int axis = 0; axis < 3; ++axis)
                    for (int k = 1; k < n[axis]; ++k)
                        planes.Add((axis, box.Min[axis] + k * (box.Max[axis] - box.Min[axis]) / n[axis], tolRational));
            } else if (mode == 3) {
                for (int axis = 0; axis < 3; ++axis)
                    planes.Add((axis, 0.5 * (box.Min[axis] + box.Max[axis]), tolRational));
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
                foreach (var pl in planes)
                    if (lo[pl.axis] < pl.pos - pl.tol && hi[pl.axis] > pl.pos + pl.tol)
                        return $"{label}: cell {cell.CellId} spans [{lo[pl.axis]:R}, {hi[pl.axis]:R}] along axis {pl.axis} across the plane {pl.pos:R} (C7)";
            }
            return "";
        }

        /// <summary>checks one scene; "" if all hold. refusals counts the documented refusals, meshed the successful modes</summary>
        internal static string CheckScene(int seed, bool farAndScaled, bool withFrame, out int meshed, out int refused)
        {
            meshed = 0; refused = 0;
            // every 5th seed is a stress scene of the partition fuzz (near-coplanar tet tip, sandwich, grazing tet, acute wedge; ulp-scale features), cut by modes 0 and 1 only
            bool stress = seed % 5 == 4 && !farAndScaled;
            DMesh3[] scene = stress ? MetamorphicNewOpsTests.MakePartitionScene(seed, out _, out _, out _) : MakeScene(seed, farAndScaled ? 1000.0 : 1.0, farAndScaled);
            string label = $"cut-cell seed {seed}{(farAndScaled ? " (scaled 1000, UTM)" : "")}{(stress ? " (partition stress scene)" : "")}";
            ExactMeshPartition part = Partition(scene, seed, out double ps, stress);
            if (ps > H.SingleOpLimitSeconds) return $"{label}: partition took {ps:F1} s";
            if (part.Status != PartitionStatus.Success || !part.RoundingClean) {
                // the partition of the scene is not clean (honest refusal of the partition): not a scene for the mesher
                refused++;
                bool honest = (part.Status == PartitionStatus.RoundingNotClean || part.Status == PartitionStatus.BudgetExceeded) && !string.IsNullOrEmpty(part.Error);
                return honest || part.Status == PartitionStatus.Success ? "" : $"{label}: partition status {part.Status}, error \"{part.Error}\"";
            }
            AxisAlignedBox3d box = scene.Select(H.TriBounds).Aggregate((a, b) => { var r = a; r.Contain(b); return r; });
            var volumes = new List<(int mode, Dictionary<int, double> vol)>();
            for (int mode = 0; mode < 4; ++mode) {
                if (mode != seed % 4 && mode != 1 && mode != (seed + 1) % 4) continue;   // 3 of the 4 modes per seed (direct B-rep always: the reference cut)
                if (stress && mode > 1) continue;
                string ml = $"{label} mode {mode}";
                var mesher = MakeMesher(part, mode, seed, box, 1.0);
                var sw = Stopwatch.StartNew();
                bool ok = mesher.Compute();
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
                volumes.Add((mode, new Dictionary<int, double>(mesher.Metrics.MaterialVolumes)));
                // C5 reuse, on the first successful mode
                if (volumes.Count == 1) {
                    int cells = mesher.Metrics.CellCount, faces = mesher.Metrics.FaceCount;
                    if (!mesher.Compute()) return $"{ml}: second Compute() on the instance failed: {mesher.Status} {mesher.Error} (C5)";
                    if (mesher.Metrics.CellCount != cells || mesher.Metrics.FaceCount != faces) return $"{ml}: second Compute() changed the counts (C5)";
                    foreach (var kv in volumes[0].vol)
                        if (mesher.Metrics.MaterialVolumes[kv.Key] != kv.Value) return $"{ml}: second Compute() changed the volume of material {kv.Key} (C5)";
                }
            }
            // C4: the exact sums of every material are the same rational in every mode, so the doubles are equal bit for bit
            for (int k = 1; k < volumes.Count; ++k)
                foreach (var kv in volumes[0].vol)
                    if (!volumes[k].vol.TryGetValue(kv.Key, out double v) || v != kv.Value)
                        return $"{label}: material {kv.Key} volume {kv.Value:R} (mode {volumes[0].mode}) against {(volumes[k].vol.TryGetValue(kv.Key, out double w) ? w.ToString("R") : "missing")} (mode {volumes[k].mode}) (C4)";
            // C6: the exact frame scale 2^10 (the scene is unchanged: scaling the inputs is exact), plane positions scaled too
            if (withFrame && !farAndScaled && volumes.Count > 0) {
                double s = 1024.0;
                DMesh3[] big = scene.Select(m => { var r = new DMesh3(m); foreach (int v in r.VertexIndices()) r.SetVertex(v, s * r.GetVertex(v)); return r; }).ToArray();
                ExactMeshPartition bigPart = Partition(big, seed, out _, stress);
                if (bigPart.Status != PartitionStatus.Success || !bigPart.RoundingClean) return $"{label}: the scene at scale 2^10 gives partition status {bigPart.Status} (C6)";
                int mode = volumes[0].mode;
                AxisAlignedBox3d bbig = big.Select(H.TriBounds).Aggregate((a, b) => { var r = a; r.Contain(b); return r; });
                var m1 = MakeMesher(part, mode, seed, box, 1.0); m1.Compute();
                var m2 = MakeMesher(bigPart, mode, seed, bbig, s); m2.Compute();
                if (m1.Status != m2.Status) return $"{label} mode {mode}: status {m1.Status} against {m2.Status} at scale 2^10 (C6)";
                if (m1.Status == PolyhedralMesherStatus.Success) {
                    if (m1.Metrics.CellCount != m2.Metrics.CellCount || m1.Metrics.FaceCount != m2.Metrics.FaceCount) return $"{label} mode {mode}: counts differ at scale 2^10 (C6)";
                    foreach (var kv in m1.Metrics.MaterialVolumes)
                        if (m2.Metrics.MaterialVolumes[kv.Key] != kv.Value * s * s * s) return $"{label} mode {mode}: material {kv.Key} volume does not scale by 2^30 (C6)";
                }
            }
            return "";
        }

        // ------------------------------------------------------------------ tests

        // seeds: one per mode of the first successful cut (seed % 4 picks the mode); the last two in the frame scaled by 1000 at UTM
        [Theory]
        [InlineData(0, false)] [InlineData(1, false)] [InlineData(2, false)] [InlineData(3, false)] [InlineData(5, true)]
        public void CutCells_Smoke_PropertiesHoldOnASeededScene(int seed, bool farAndScaled)
        {
            string r = CheckScene(seed, farAndScaled, withFrame: false, out int meshed, out int refused);
            Assert.True(r == "", r);
            Assert.True(meshed > 0, "no mode produced a complex");
        }

        // Nightly: the run is the check (rotating seeds, up to 3 cuts of every scene, about 40 s, above the 10 s of the PR tier)
        [Fact, Trait("Category", "Nightly")]
        public void Nightly_PolyhedralCutCellMesher_SeedsOfTheDay()
        {
            int baseSeed = H.ResolveNightlyBase(DateTime.UtcNow, Environment.GetEnvironmentVariable(H.NightlyOverrideVariable), Environment.GetEnvironmentVariable(NightlySeeds.OverrideVariable));
            output.WriteLine($"PolyhedralCutCellMesher nightly base seed {baseSeed} (repeat with {H.NightlyOverrideVariable}={baseSeed})");
            var failures = new List<string>();
            var wall = Stopwatch.StartNew();
            int total = 0, meshed = 0, refused = 0;
            for (int i = 0; i < 200 && wall.Elapsed.TotalMinutes < 6.0; ++i, ++total) {
                string r = CheckScene(baseSeed + 400 + i, farAndScaled: i % 4 == 3, withFrame: i % 3 == 0, out int m, out int f);
                meshed += m; refused += f;
                if (r != "") failures.Add(r);
            }
            output.WriteLine($"{total} scenes, {meshed} cuts meshed, {refused} documented refusals, {wall.Elapsed.TotalSeconds:F0} s");
            Assert.True(failures.Count == 0, $"cut-cell nightly base {baseSeed}: {failures.Count} failure(s):\n" + string.Join("\n", failures.Take(10)));
            Assert.True(meshed + refused >= total, $"only {meshed} cuts and {refused} refusals for {total} scenes");
        }
    }
}
