// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using g3.CoreMathPort;

// MeshRepairMetrics: the input's solid as the metrics see it, the scaling to the unit frame and the sampled IoU with its interval
namespace gs
{
    public static partial class MeshRepairMetrics
    {
        /// <summary> an answer of VolumeIoUAtLeast (seed and samples by default) with what it was asked with. The reference is held weakly: the answer must not keep its tree in memory </summary>
        internal sealed class VolumeAnswer
        {
            readonly WeakReference<SolidReference> reference;
            readonly double minIoU;
            readonly bool useCells;
            readonly int childBudget;
            internal readonly double IoU;
            internal VolumeAnswer(SolidReference reference, double minIoU, bool useCells, int childBudget, double iou)
            {
                this.reference = new WeakReference<SolidReference>(reference);
                this.minIoU = minIoU;
                this.useCells = useCells;
                this.childBudget = childBudget;
                IoU = iou;
            }
            internal bool Answers(SolidReference r, double min, bool cells, int budget)
            {
                return reference.TryGetTarget(out SolidReference own) && ReferenceEquals(own, r) && minIoU == min && useCells == cells && childBudget == budget;
            }
        }

        /// <summary>
        /// The input's solid as the metrics see it (its oriented copy and a winding number tree), built once for several
        /// results (eg the stages of MeshRobustRepair)
        /// </summary>
        internal sealed class SolidReference
        {
            /// <summary> the last answer of VolumeIoUAtLeast for this solid as the result (MeshRobustRepair.volume_check_against), or null </summary>
            internal VolumeAnswer Checked;
            internal readonly DMesh3 Mesh;
            internal Func<Vector3d, bool> Inside { get; private set; }
            /// <summary> the winding number tree behind Inside (null: none, eg for no triangles or a given inside test) </summary>
            internal readonly DMeshAABBTree3 Tree;
            int windingClosed = -1;
            /// <summary> ExactMeshBoolean.IsWindingClosed(Mesh), computed once; false without a tree, and with the nonzero rule (the cells take the space of positive winding number) </summary>
            internal bool WindingClosed
            {
                get {
                    if (windingClosed < 0)
                        windingClosed = signs == null && Tree != null && Mesh.TriangleCount > 0 && ExactMeshBoolean.IsWindingClosed(Mesh) ? 1 : 0;
                    return windingClosed == 1;
                }
            }
            List<AxisAlignedBox3d> componentBoxes;
            /// <summary> boxes of the closed connected components of Mesh (computed once) </summary>
            internal List<AxisAlignedBox3d> ComponentBoxes()
            {
                if (componentBoxes == null) {
                    var comps = new MeshConnectedComponents(Mesh);
                    comps.FindConnectedT();
                    componentBoxes = comps.Components.Where(c => c.Indices.All(t => {
                        Index3i te = Mesh.GetTriEdges(t);
                        return !Mesh.IsBoundaryEdge(te.a) && !Mesh.IsBoundaryEdge(te.b) && !Mesh.IsBoundaryEdge(te.c);
                    })).Select(c => {
                        var box = AxisAlignedBox3d.Empty;
                        foreach (int tid in c.Indices) box.Contain(Mesh.GetTriBounds(tid));
                        return box;
                    }).ToList();
                }
                return componentBoxes;
            }

            readonly object gate = new object();
            bool closedOnly, closedTried;
            SolidReference closed;
            DMesh3 original;            // the input itself (the welded copy for an unwelded input, as Apply() gives it; null: none, no closed reference)
            SolidReference parent;      // the reference this one is the scaled copy of (see VolumeIoUAtLeast), and the factor
            double parentScale = 1;
            /// <summary>
            /// The reference of the closed parts of the input (ClosedReference, from the input itself, not its oriented copy), for the case that this one has no solid at all, or null
            /// if there are none, or this is already that reference (#1932). Built once (a scaled copy takes that of its parent).
            /// </summary>
            internal SolidReference ClosedOnly()
            {
                lock (gate) {
                    if (closedTried == false) {
                        closedTried = true;
                        DMesh3 m = null;
                        if (closedOnly == false) {
                            if (parent != null)
                                m = parent.ClosedMeshAtScale(parentScale);
                            else if (original != null)
                                m = ClosedReference(original);
                        }
                        if (m != null) {
                            closed = new SolidReference(m, false);
                            closed.closedOnly = true;
                        }
                    }
                    return closed;
                }
            }

            DMesh3 scaledClosed;
            double scaledClosedScale;
            bool scaledClosedDone;
            // ClosedReference of the input, scaled by scale (the checks run on the normalized size, where its volumes and samples are
            // normal numbers), kept for the next call with the same scale (the results of a repair share one scale)
            DMesh3 ClosedMeshAtScale(double scale)
            {
                lock (gate) {
                    if (scaledClosedDone == false || scaledClosedScale != scale) {
                        scaledClosedDone = true;
                        scaledClosedScale = scale;
                        scaledClosed = original == null ? null : ClosedReference(scale == 1 ? original : scaled(original, scale));
                    }
                    return scaledClosed;
                }
            }

            /// <summary> a copy of this reference with every coordinate times scale (a power of two); its closed reference is that of the input, scaled </summary>
            internal SolidReference Scaled(double scale)
            {
                var r = Unoriented(scaled(Mesh, scale));
                if (signs != null)
                    r = r.Nonzero();
                r.parent = this;
                r.parentScale = scale;
                r.closedOnly = closedOnly;
                return r;
            }

            internal SolidReference(DMesh3 input) : this(input, true, null) { }

            internal SolidReference(DMesh3 input, Func<DMesh3, DMesh3> orientF) : this(input, true, orientF) { }

            SolidReference(DMesh3 input, bool orient, Func<DMesh3, DMesh3> orientF = null)
            {
                if (orient)
                    original = input;
                Mesh = input.TriangleCount > 0 && orient
                    ? (orientF != null ? orientF(input) : (OrientedForVolume(input) ?? WindingContouring.OrientedCopy(input)))
                    : input;
                if (Mesh.TriangleCount > 0)
                    Inside = winding_inside(Mesh, out Tree);
                else
                    Inside = (p) => false;
            }

            // the nonzero rule: the sign of each part (null: the plain winding number)
            MeshRobustRepairPartSigns signs;
            /// <summary>
            /// the same mesh and tree with the nonzero rule for each connected part (MeshRobustRepairPartSigns): a region that a part encloses the other way round (one lobe of a
            /// figure eight, an inside-out part) is solid too, and a cavity stays empty, also where it overlaps another
            /// </summary>
            internal SolidReference Nonzero()
            {
                if (Tree == null)
                    return this;
                var r = new SolidReference(this, null) { signs = new MeshRobustRepairPartSigns(Mesh, Tree) };
                r.Inside = (p) => r.Winding(p) > 0.5;
                return r;
            }
            /// <summary> the same mesh, tree and rule with another inside test </summary>
            internal SolidReference With(Func<Vector3d, bool> inside)
            {
                return new SolidReference(this, inside);
            }
            /// <summary> the winding number of Mesh at p as the rule of this reference counts it </summary>
            internal double Winding(Vector3d p)
            {
                double w = Tree.FastWindingNumber(p);
                return signs == null ? w : signs.Winding(p, w);
            }
            /// <summary> Winding(p), for comparisons with t and t2 only (DMeshAABBTree3.FastWindingFor) </summary>
            internal double WindingFor(Vector3d p, double t, double t2)
            {
                return signs == null ? Tree.FastWindingFor(p, t, t2) : Winding(p);
            }
            /// <summary>
            /// 1 if p is solid (Winding at least inside) only by a part that adds byPart to it (without it at most outside), -1 if it is empty only by that part, otherwise 0
            /// </summary>
            internal int SolidByPart(Vector3d p, double byPart, double inside, double outside)
            {
                // (both cases need this much of the part. The slack is far above the rounding of the difference below)
                if (Math.Abs(byPart) < inside - outside - 1e-6)
                    return 0;
                double all = signs == null ? Tree.FastWindingBetween(p, inside, outside, byPart) : Winding(p), without = all - byPart;
                return all >= inside && without <= outside ? 1 : all <= outside && without >= inside ? -1 : 0;
            }
            /// <summary> what the connected part that starts with this triangle adds to Winding, for its own winding number w </summary>
            internal double Counted(int firstTriangle, double w)
            {
                return signs == null ? w : signs.Counted(firstTriangle, w);
            }
            SolidReference(SolidReference of, Func<Vector3d, bool> inside)
            {
                Mesh = of.Mesh;
                Tree = of.Tree;
                Inside = inside;
                signs = of.signs;
            }

            /// <summary> the solid of mesh as it is (not its oriented copy), as SolidInside sees it: for results </summary>
            internal static SolidReference Unoriented(DMesh3 mesh)
            {
                return new SolidReference(mesh, false);
            }
            /// <summary> mesh (its components) with a given inside test (for tests) </summary>
            internal SolidReference(DMesh3 mesh, Func<Vector3d, bool> inside)
            {
                Mesh = mesh;
                Inside = inside;
            }
        }

        /// <summary> inside test of a mesh's solid (generalized winding number &gt; 0.5), thread-safe; false everywhere for no triangles </summary>
        internal static Func<Vector3d, bool> SolidInside(DMesh3 mesh)
        {
            return mesh.TriangleCount > 0 ? winding_inside(mesh) : (p) => false;
        }

        /// <summary> what one VolumeIoUAtLeast did (for tests and the benchmark) </summary>
        /// <summary>
        /// the volume check evaluates the samples of a round in Morton order (the votes are written at the sample's own index, so the result is the same bit for bit)
        /// from this many triangles of the larger of the two meshes on: below it the sort costs more than the cache locality of the winding queries gives
        /// (1 to 2 ms of a 5 to 17 ms check at 12 to 100 triangles; from about 1000 triangles on the saving is 11 to 50 %: benchmarks/MeshRepairBenchmark/MORTON_VOLUME_PILOT.md)
        /// </summary>
        internal const int MortonMinTriangles = 1000;

        internal static bool SortsSamplesByMorton(int inputTriangles, int resultTriangles)
        {
            return Math.Max(inputTriangles, resultTriangles) >= MortonMinTriangles;
        }

        internal sealed class VolumeCheckStats
        {
            /// <summary> the cells were used (both meshes winding-closed); otherwise the region of sample_region </summary>
            internal bool Cells;
            /// <summary> the cells were built but sampled more volume than the region, which was used instead </summary>
            internal bool CellsRejected;
            /// <summary> null: by MortonMinTriangles (the default); true / false: always / never (tests, benchmarks) </summary>
            internal bool? SortSamplesByMorton;
            internal int MortonSortedSamples;
            internal int Samples, UnionSamples, SampledCells, ChildTests, Depth, Unclassified, WindingEvaluations;
            /// <summary> volume of the sampled region, and of the cells known to be in the union (exactly) </summary>
            internal double SampledVolume, KnownUnion, KnownBoth;
            /// <summary> confidence interval of the IoU when the samples stopped (z standard deviations) </summary>
            internal double IoULow, IoUHigh;
            internal long BuildTicks, SampleTicks;
        }

        /// <summary>
        /// The power of two that brings the extent of the triangles of a and b into [2^-300, 2^300] when it lies outside,
        /// otherwise 1. The volume checks compute volumes (the cube of the extent overflows above about 5e102 and
        /// underflows below about 1e-103) and far points at a few times the extent. Outside that range their IoU was
        /// NaN, which passed as "no solid" (a result that lost most of a solid of size 1e160 was accepted), and near
        /// 1e308 the far points were infinite and the exact predicates threw. Scaling by a power of two is exact (the
        /// same inside decisions, the same IoU as at the scaled size; the checks give the same IoU for 2^k scales),
        /// except for coordinates that become subnormal (below about 2^-1322 times the extent). 1 if a bound is not
        /// finite (a NaN coordinate may not show in the bounds; it stays NaN), or if scaling up would make the
        /// coordinates not finite (a tiny extent far from the origin).
        /// </summary>
        internal static double normalizing_scale(DMesh3 a, DMesh3 b)
        {
            AxisAlignedBox3d box = TriangleBounds(a);
            if (b != null && b.TriangleCount > 0)
                box.Contain(TriangleBounds(b));
            double largest = Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
            if (!(largest <= double.MaxValue))
                return 1;
            double ext = box.MaxDim;
            double low = BitConverter.Int64BitsToDouble((long)(1023 - 300) << 52), high = BitConverter.Int64BitsToDouble((long)(1023 + 300) << 52);
            if (ext >= low && ext <= high)
                return 1;
            // (an extent that overflows: the largest coordinate's exponent)
            double r = ext > 0 && ext <= double.MaxValue ? ext : largest;
            if (!(r > 0))
                return 1;
            // as little as needed: the extent into [2^299, 2^300) or [2^-300, 2^-299), so small parts far from the large
            // ones keep their coordinates normal (scaled to [1, 2), a unit sphere next to a part of size 1e308 became
            // subnormal and lost its shape)
            int k = exponent(r);
            int e = k > 0 ? 299 - k : -300 - k;
            double s = BitConverter.Int64BitsToDouble((long)(1023 + e) << 52);
            // (scaling up a tiny extent far from the origin, eg x = 2^1000 with an extent of 2^-400 in y, would overflow the
            // coordinates; scaling down never does, also for a mesh far from the origin; the margin of 2^6 keeps the far
            // points of the exact winding finite)
            if (s > 1 && !(largest * s <= double.MaxValue / 64))
                return 1;
            return s;
        }

        /// <summary>
        /// The power of two (a normal double) that brings the largest extent of box (or, if that is not finite, its
        /// largest coordinate) to about 1 (into [1, 4), or below 1 for an extent below 2^-1022) when the extent lies
        /// outside [2^lowExp, 2^highExp], otherwise 1 (also for an empty box or one with a coordinate that is not
        /// finite). Exact scaling (see normalizing_scale). The scaled coordinates themselves can overflow (a tiny
        /// extent far from the origin): scale differences of coordinates, not coordinates
        /// </summary>
        internal static double unit_scale(AxisAlignedBox3d box, int lowExp, int highExp)
        {
            if (!(box.Max.x >= box.Min.x && box.Max.y >= box.Min.y && box.Max.z >= box.Min.z))
                return 1;
            double largest = Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
            if (!(largest <= double.MaxValue))
                return 1;
            double ext = box.MaxDim;
            if (ext >= BitConverter.Int64BitsToDouble((long)(1023 + lowExp) << 52) && ext <= BitConverter.Int64BitsToDouble((long)(1023 + highExp) << 52))
                return 1;
            double r = ext > 0 && ext <= double.MaxValue ? ext : largest;
            if (!(r > 0))
                return 1;
            // (2^e normal: e in [-1022, 1023]; an extent of 2^1023 or more is scaled into [2, 4))
            int e = Math.Max(-1022, Math.Min(1023, -exponent(r)));
            return BitConverter.Int64BitsToDouble((long)(1023 + e) << 52);
        }

        /// <summary>
        /// The power of two that brings the extent of the triangles of mesh into [1, 4) when it lies outside
        /// [2^lowExp, 2^highExp] (default [2^-100, 2^100]: where the squares of lengths and the products of areas overflow or underflow, and an
        /// absolute threshold like 1e-12 * diagonal^2 is infinite or 0), else 1. With (0, 0) every extent but 1 is scaled, into [1, 2):
        /// the canonical scale (MeshWindingNumberSolidify). Also 1 if scaling the coordinates would
        /// overflow or leave the normal range (a tiny extent far from the origin, subnormal coordinates): then the
        /// caller works on the mesh as it is. A 2^k scale of the vertices is exact, so an operation run on the scaled
        /// mesh and scaled back (ScaleVertices) gives the unit-scale result, times 2^k, bit for bit.
        /// </summary>
        internal static double unit_scale_for_mesh(DMesh3 mesh, bool readOnly = false, int lowExp = -100, int highExp = 100)
        {
            AxisAlignedBox3d box = TriangleBounds(mesh);
            double s = unit_scale(box, lowExp, highExp);
            if (s == 1)
                return 1;
            double largest = Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
            if (!(largest * s <= 1e300))
                return 1;
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                bool used = !readOnly || mesh.GetVtxEdgeCount(v) > 0;
                for (int k = 0; k < 3; ++k) {
                    double x = Math.Abs(p[k]);
                    // (an unused vertex far away is scaled with the others: it must not overflow)
                    if (!(x * s <= 1e300))
                        return 1;
                    // (exact both ways only if no non-zero coordinate of a used vertex is subnormal before or after scaling; readOnly: the
                    // caller works on a scaled copy and only maps lengths back, so subnormal coordinates are fine: scaling them up is exact)
                    if (used && x != 0 && ((readOnly == false && x < 2.2250738585072014e-308) || x * s < 2.2250738585072014e-308))
                        return 1;
                }
            }
            return s;
        }

        /// <summary> the vertices of mesh times s (a power of two from unit_scale_for_mesh: exact) </summary>
        internal static void ScaleVertices(DMesh3 mesh, double s)
        {
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, s * mesh.GetVertex(v));
        }

        // exponent of x > 0 (finite): x in [2^e, 2^(e+1))
        static int exponent(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            if (e != 0)
                return e - 1023;
            bits = BitConverter.DoubleToInt64Bits(x * 18446744073709551616.0);    // 2^64 (subnormal: exact)
            return (int)((bits >> 52) & 0x7FF) - 1023 - 64;
        }

        // a copy with every coordinate times s (a power of two)
        static DMesh3 scaled(DMesh3 mesh, double s)
        {
            if (mesh == null)
                return null;
            var m = new DMesh3(mesh);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, s * m.GetVertex(v));
            return m;
        }

        /// <summary>
        /// VolumeIoUAtLeast of the solids of input and result (result: SolidReference.Unoriented, as SolidInside). If
        /// both meshes are winding-closed, the samples are drawn only from the cells near the surfaces
        /// (VolumeSampleCells), and the cells known to be inside a solid count with their exact volume; otherwise
        /// from sample_region. useCells = false: always sample_region (for benchmarks, an A/B in one build, and tests).
        /// </summary>
        internal static bool VolumeIoUAtLeast(SolidReference input, SolidReference result, double minIoU, out double iou, int samples = 100000,
            int seed = 1, double z = 4, VolumeCheckStats stats = null, bool useCells = true, int childBudget = VolumeSampleCells.DefaultChildBudget)
        {
            iou = 0;
            if (input.Mesh.TriangleCount == 0)
                return iou >= minIoU;
            double scale = normalizing_scale(input.Mesh, result.Mesh);
            if (scale != 1)
                return VolumeIoUAtLeast(input.Scaled(scale), SolidReference.Unoriented(scaled(result.Mesh, scale)),
                    minIoU, out iou, samples, seed, z, stats, useCells, childBudget);
            var timer = System.Diagnostics.Stopwatch.StartNew();
            bool atLeast;
            bool sort = stats?.SortSamplesByMorton ?? SortsSamplesByMorton(input.Mesh.TriangleCount, result.Mesh.TriangleCount);
            bool certifiedWinding = input.Tree != null && (result.Mesh.TriangleCount == 0 || result.Tree != null);
            SampleRegion sampled = null;        // (the region the estimate sampled, if any: its strata are shared with has_solid)
            if (useCells && result.Mesh.TriangleCount > 0 && input.WindingClosed && result.WindingClosed) {
                AxisAlignedBox3d root = TriangleBounds(input.Mesh);
                root.Contain(TriangleBounds(result.Mesh));
                root.Expand(0.01 * root.DiagonalLength);
                var cells = new VolumeSampleCells(input.Mesh, input.Tree, result.Mesh, result.Tree, root, childBudget);
                // the cells are kept only if they sample less volume than the region of the components' boxes: with small
                // components far apart, the cells at the depth the budget allows can be far larger
                SampleRegion region = sample_region(input.Mesh, result.Mesh, certifiedWinding);
                // Volume() is exact union volume up to MaxSampledComponents and O(1) box-volume-sum upper bound above
                if (cells.SampledVolume > region.Volume()) {
                    sampled = region;
                    if (stats != null) {
                        stats.CellsRejected = true;
                        stats.BuildTicks = timer.ElapsedTicks;
                    }
                    timer.Restart();
                    atLeast = volume_iou_at_least(input.Inside, region, null, result.Inside, minIoU, out iou, samples, seed, z, stats, sort);
                    goto done;
                }
                if (stats != null) {
                    stats.Cells = true;
                    stats.SampledCells = cells.Sampled.Count;
                    stats.ChildTests = cells.ChildTests;
                    stats.Depth = cells.Depth;
                    stats.Unclassified = cells.Unclassified;
                    stats.WindingEvaluations = cells.WindingEvaluations;
                    stats.SampledVolume = cells.SampledVolume;
                    stats.KnownUnion = cells.KnownUnion;
                    stats.KnownBoth = cells.KnownBoth;
                    stats.BuildTicks = timer.ElapsedTicks;
                }
                timer.Restart();
                atLeast = volume_iou_at_least(input.Inside, null, cells, result.Inside, minIoU, out iou, samples, seed, z, stats, sort);
            } else {
                SampleRegion region = sample_region(input.Mesh, result.Mesh, certifiedWinding);
                sampled = region;
                if (stats != null)
                    stats.BuildTicks = timer.ElapsedTicks;
                timer.Restart();
                atLeast = volume_iou_at_least(input.Inside, region, null, result.Inside, minIoU, out iou, samples, seed, z, stats, sort);
            }
        done:
            if (stats != null)
                stats.SampleTicks = timer.ElapsedTicks;
            if (double.IsNaN(iou)) {
                if (has_solid(input.Inside, input.Mesh, seed, sampled, certifiedWinding)) {
                    iou = 0;
                    return iou >= minIoU;
                }
                // no solid in the oriented copy, but closed parts (their solids turned inside out by the reversal of the whole, #1932): not accepted
                // by default; what the result lacks of them is judged (not its extra volume: open parts may be closed in it). iou = 1 - that share
                SolidReference closed = input.ClosedOnly();
                if (closed != null) {
                    double share = missing_share(closed.Inside, closed_region(closed.Mesh), result.Inside, samples, seed, false, 1 - minIoU, z);
                    if (double.IsNaN(share) == false) {
                        iou = 1 - share;
                        return share <= 1 - minIoU;
                    }
                    if (has_solid(closed.Inside, closed.Mesh, seed)) {
                        iou = 0;
                        return iou >= minIoU;
                    }
                }
            }
            return atLeast;
        }

        /// <summary>
        /// as above, against a reference solid given by its inside test (see VolumeIoU), sampled in box (expanded by 1%). iou comes from the samples used up to the
        /// answer, which can be as few as samples / 32: it decides the question, it is not a measurement (a 0.9 cube in a unit cube, true IoU 0.729, reads 0.756 at
        /// samples 20000 with minIoU 0.99, and 0.730 with minIoU 0.729, where all samples are used). Use VolumeIoU for the value
        /// </summary>
        public static bool VolumeIoUAtLeast(Func<Vector3d, bool> referenceInside, AxisAlignedBox3d box, DMesh3 result, double minIoU, out double iou, int samples = 100000, int seed = 1, double z = 4)
        {
            box.Expand(0.01 * box.DiagonalLength);
            return volume_iou_at_least(referenceInside, new SampleRegion(box), null, SolidInside(result), minIoU, out iou, samples, seed, z, null, SortsSamplesByMorton(0, result.TriangleCount));   // (the reference is a function: the result's size decides)
        }

        /// <summary>
        /// erfc(x) for x >= 0, relative error below 1e-13 up to x = 26 (compared with 30 digits). Below 1.5: 1 - erf(x) with the series erf(x) = 2 / sqrt(pi) exp(-x^2) sum 2^n x^(2n+1) / (2n+1)!!
        /// (Abramowitz and Stegun, 7.1.6). From 1.5 on, where that difference starts to cancel: Laplace's continued fraction sqrt(pi) exp(x^2) erfc(x) = 1/(x + (1/2)/(x + 1/(x + (3/2)/(x + ...)))) (7.1.14),
        /// evaluated from the inside. CoreMath.Exp: the same bits on every platform
        /// </summary>
        internal static double erfc(double x)
        {
            const double InvSqrtPi = 0.56418958354775628695;
            double e = CoreMath.Exp(-x * x) * InvSqrtPi;
            if (x < 1.5) {
                double term = x, sum = x;
                for (int n = 1; term > 1e-17 * sum; ++n) {
                    term *= 2 * x * x / (2 * n + 1);
                    sum += term;
                }
                return 1 - 2 * e * sum;
            }
            double f = x;
            for (int n = 120; n > 0; --n)
                f = x + 0.5 * n / f;
            return e / f;
        }

        // the z of each of two intervals that together miss at most as often as one interval at z (Bonferroni: each gets
        // half of the two-sided tail probability erfc(z / sqrt 2)); z = 4 gives about 4.17
        internal static double BonferroniZ(double z) { return BonferroniZ(z, 2); }

        // the z of each of k intervals that together miss at most as often as one interval at z (each gets 1 / k of the tail)
        internal static double BonferroniZ(double z, int k)
        {
            double target = erfc(z / Math.Sqrt(2)) / k;
            double lo = z, hi = z + 4;
            for (int i = 0; i < 100; ++i) {
                double mid = 0.5 * (lo + hi);
                if (erfc(mid / Math.Sqrt(2)) > target) lo = mid; else hi = mid;
            }
            return hi;
        }

        // Wilson score interval of a share k / n, z standard deviations
        internal static void wilson(int k, int count, double z, out double lo, out double hi)
        {
            double n = count, ph = k / n, z2 = z * z;
            double center = (ph + z2 / (2 * n)) / (1 + z2 / n);
            double half = z * Math.Sqrt(ph * (1 - ph) / n + z2 / (4 * n * n)) / (1 + z2 / n);
            lo = center - half;
            hi = center + half;
        }

        // The samples come from region, or from the sampled cells of cells (then the known cells count with their
        // volume). With cells, the share of the union in only one solid is
        //   p = (Ko + S u q) / (K + S u),
        // K the known volume of the union, Ko its part in only one solid, S the sampled volume, u the share of the
        // samples in the union and q the share of those in only one solid. u and q get Wilson intervals; p is
        // monotone in q (for u > 0) and in u (for fixed q), so its bounds are at the corners of the two intervals. The
        // answer is given when they lie on one side of 1 - minIoU. Both intervals use BonferroniZ(z): together they miss
        // at most as often as one interval at z, the rule of the region path. Without known volume (K = 0), p = q:
        // only q's interval is used, at z, exactly as on the region path.
        // the interval of p = 1 - IoU after done samples, union of them in the union, onlyOne in only one solid; K, Ko the
        // known volume of the union and of its part in only one solid, S the sampled volume (see below); z for one
        // interval, BonferroniZ(z) for each of the two when K > 0
        internal static void share_interval(int done, int union, int onlyOne, double K, double Ko, double S, double z, out double pLow, out double pHigh)
        {
            double zEach = K > 0 ? BonferroniZ(z) : z;
            double qLow = 0, qHigh = 1;
            if (union > 0)
                wilson(onlyOne, union, zEach, out qLow, out qHigh);
            if (K == 0) {
                // Wilson score interval of the share p of the union in only one solid (1 - IoU)
                pLow = qLow;
                pHigh = qHigh;
                return;
            }
            double uLow, uHigh;
            wilson(union, done, zEach, out uLow, out uHigh);
            uLow = Math.Max(uLow, 0); uHigh = Math.Min(uHigh, 1);
            qLow = Math.Max(qLow, 0); qHigh = Math.Min(qHigh, 1);
            pLow = double.MaxValue; pHigh = double.MinValue;
            foreach (double uu in new[] { uLow, uHigh })
                foreach (double qq in new[] { qLow, qHigh }) {
                    double pc = (Ko + S * uu * qq) / (K + S * uu);
                    pLow = Math.Min(pLow, pc);
                    pHigh = Math.Max(pHigh, pc);
                }
        }

        internal static bool volume_iou_at_least(Func<Vector3d, bool> referenceInside, SampleRegion region, VolumeSampleCells cells, Func<Vector3d, bool> resultInside,
            double minIoU, out double iou, int samples, int seed, double z, VolumeCheckStats stats, bool sortSamples)
        {
            double K = 0, Ko = 0, Kb = 0, S = 0, knownInput = 0;
            if (cells != null) {
                K = cells.KnownUnion;
                Kb = cells.KnownBoth;
                Ko = cells.KnownOnlyA + cells.KnownOnlyB;
                knownInput = cells.KnownBoth + cells.KnownOnlyA;
                S = cells.SampledVolume;
                if (cells.Sampled.Count == 0)
                    samples = 0;
            }
            var rnd = new Random(seed);
            Vector3d[] pts = new Vector3d[samples];
            int[] cls = new int[samples];
            int done = 0, both = 0, onlyOne = 0, inputSolid = 0;
            double maxShare = 1 - minIoU;
            int round = Math.Max(1, samples / 32);
            double pLow = 0, pHigh = 1;
            ulong[] packedOrder = null;
            bool strataPilotChecked = false;
            double strataPilotRate = 0;
            while (samples > 0) {
                int end = Math.Min(samples, done + round);
                for (int k = done; k < end; ++k)        // same sequence as VolumeIoU (on the region path)
                    pts[k] = cells != null ? cells.Next(rnd) : region.Next(rnd);
                void Classify(int index)
                {
                    bool a = referenceInside(pts[index]), b = resultInside(pts[index]);
                    cls[index] = (a ? 1 : 0) | (b ? 2 : 0);
                }
                var range = Interval1i.FromToInclusive(done, end - 1);
                if (sortSamples) {
                    MeshBatchQueries.SortPackedPointOrder(pts, done, end - done, ref packedOrder);
                    gParallel.ForEach(range, k => Classify(done + unchecked((int)(uint)packedOrder[k - done])));
                } else {
                    gParallel.ForEach(range, Classify);
                }
                for (int k = done; k < end; ++k) {
                    if (cls[k] == 3) both++; else if (cls[k] != 0) onlyOne++;
                    if ((cls[k] & 1) != 0) inputSolid++;
                }
                done = end;
                round = done;
                int union = both + onlyOne;
                // no sample (or known cell) in the input's solid yet: it may be small rather than absent, which only
                // all samples (and has_solid) can tell
                bool decidable = (union > 0 || K > 0) && (inputSolid > 0 || knownInput > 0);
                if (decidable)
                    share_interval(done, union, onlyOne, K, Ko, S, z, out pLow, out pHigh);
                if (done == samples)
                    break;
                if (decidable && (pHigh < maxShare || pLow > maxShare))
                    break;
                // Above MaxSampledComponents (WholeBox): if round 1 did not already decide, test the strata's pilot before
                // spending the remaining ~97% of uniform whole-box samples on empty space (#2142). Dense scenes that decide
                // in round 1 never build strata; sparse scenes switch immediately once strata hit the input solid more often.
                if (!strataPilotChecked && cells == null && region != null && region.WholeBox && samples > SampleStrata.PilotSamples) {
                    strataPilotChecked = true;
                    SampleStrata strata = region.Strata;
                    if (strata != null) {
                        strataPilotRate = strata.PilotHitRate(referenceInside, seed);
                        if (strataPilotRate > (double)inputSolid / done) {
                            if (stats != null) {
                                stats.Samples = done;
                                stats.MortonSortedSamples = sortSamples ? done : 0;
                                stats.UnionSamples = union;
                            }
                            return strata.VolumeIoUAtLeast(referenceInside, resultInside, minIoU, out iou, samples, seed, z, stats, pilotAlreadyPassed: true);
                        }
                    }
                }
            }
            if (stats != null) {
                stats.Samples = done;
                stats.MortonSortedSamples = sortSamples ? done : 0;
                stats.UnionSamples = both + onlyOne;
                stats.IoULow = 1 - pHigh;
                stats.IoUHigh = 1 - pLow;
            }
            if (inputSolid == 0 && knownInput == 0) {
                // (no sample in the input's solid: the strata, as in volume_iou, #1985)
                SampleStrata strata = cells == null ? region?.Strata : null;
                if (strata != null) {
                    if (strataPilotChecked && !(strataPilotRate > 0)) {
                        iou = double.NaN;
                        return true;
                    }
                    return strata.VolumeIoUAtLeast(referenceInside, resultInside, minIoU, out iou, samples, seed, z, stats);
                }
                iou = double.NaN;       // no reference solid (eg a single open sheet): not defined
                return true;
            }
            if (cells == null) {
                // (all the samples were used and the region's hits are fewer per sample than the strata's: they decide, as in volume_iou, #2005)
                // When the region is a certified tight component-box cover that already hits the input solid at >= 1%, skip redundant strata pilot.
                SampleStrata moreHits = (done == samples && region != null && !(region.CertifiedEmptyRest && !region.WholeBox && (long)inputSolid * 100 >= done)) ? region.Strata : null;
                if (moreHits != null) {
                    double pilotRate = strataPilotChecked ? strataPilotRate : moreHits.PilotHitRate(referenceInside, seed);
                    if (pilotRate > (double)inputSolid / done)
                        return moreHits.VolumeIoUAtLeast(referenceInside, resultInside, minIoU, out iou, samples, seed, z, stats, pilotAlreadyPassed: true);
                }
                iou = (double)both / (both + onlyOne);
            } else
                iou = (Kb + (done > 0 ? S * both / done : 0)) / (K + (done > 0 ? S * (both + onlyOne) / done : 0));
            return iou >= minIoU;
        }

        /// <summary>
        /// As above, against a reference solid given by its inside test (eg the exact boolean of the
        /// inputs' winding numbers), sampled in box (expanded by 1%). NaN if no sample is inside the reference.
        /// referenceInside is called in parallel and must be thread-safe.
        /// </summary>
        public static double VolumeIoU(Func<Vector3d, bool> referenceInside, AxisAlignedBox3d box, DMesh3 result, out double missing, out double extra, int samples = 100000, int seed = 1)
        {
            box.Expand(0.01 * box.DiagonalLength);
            return volume_iou(referenceInside, new SampleRegion(box), result, out missing, out extra, samples, seed);
        }

        static double volume_iou(Func<Vector3d, bool> referenceInside, SampleRegion region, DMesh3 result, out double missing, out double extra, int samples, int seed)
        {
            return volume_iou(referenceInside, region, SolidInside(result), out missing, out extra, samples, seed, false);
        }

        // the IoU of the solids given by both inside tests, from samples points of region (Random(seed)); serial: no
        // parallel loop (the same result)
        /// <summary>
        /// The sample points and the answers of a result's inside test of the last volume_iou that was given it: the next call
        /// with the same inside test takes the answer for every point it shares with it (a point is the same if its
        /// coordinates are, eg for two reference solids with the same sample region and seed), so the test, a winding
        /// number query, is not repeated
        /// </summary>
        internal sealed class InsideCache
        {
            internal Vector3d[] Points;
            internal bool[] Inside;
        }

        static bool same_bits(double a, double b) { return BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b); }

        internal static double volume_iou(Func<Vector3d, bool> referenceInside, SampleRegion region, Func<Vector3d, bool> resultInside,
            out double missing, out double extra, int samples, int seed, bool serial, InsideCache resultCache = null, Func<bool> cancel = null)
        {
            missing = extra = 0;
            var rnd = new Random(seed);
            Vector3d[] pts = new Vector3d[samples];
            for (int k = 0; k < samples; ++k)
                pts[k] = region.Next(rnd);
            int[] cls = new int[samples];
            // (the reference's test first, on its own, and a pilot of the region's first samples before the rest: the strata may take over, and then neither the
            // rest of the region's points nor the result's test on them is evaluated; when region is already a certified tight component-box cover whose
            // pilot already hits the solid at >= 1%, skip the redundant strata build and pilot; never suppress strata when hit rate is low or 0, #1985/#2005)
            SampleStrata strata = null;
            bool hasStrata = region.StrataSource != null;
            int pilot = hasStrata ? Math.Min(samples, SampleStrata.PilotSamples) : 0;
            double strataPilotRate = -1;
            if (pilot > 0) {
                classify_reference(referenceInside, pts, cls, 0, pilot, serial);
                int pilotHits = 0;
                for (int k = 0; k < pilot; ++k)
                    pilotHits += cls[k];
                bool skipStrataPilot = region.CertifiedEmptyRest && !region.WholeBox && (long)pilotHits * 100 >= pilot;
                if (!skipStrataPilot) {
                    strata = region.Strata;
                    if (strata != null) {
                        // the strata sample the cells at the components: where they hit the reference's solid more often per sample than the region did (#2005: a few hits
                        // in a region far larger than the parts see a lost part by chance, 100 boxes and a far sheet read IoU 1 with a tenth of them missing; the solid may be
                        // too small a share of the region to be hit at all, parts far apart, #1985). Both are unbiased; the one that puts more samples in the solid decides
                        strataPilotRate = strata.PilotHitRate(referenceInside, seed);
                        if (strataPilotRate > (double)pilotHits / pilot)
                            return strata.VolumeIoU(referenceInside, resultInside, out missing, out extra, samples, seed, serial, pilotAlreadyPassed: true);
                    }
                }
            }
            // (with cancel: in chunks, asked on this thread between them; NaN, the caller discards the result, #2818)
            const int cancelChunk = 8192;
            for (int from = pilot; from < samples; from += cancelChunk) {
                if (cancel != null && cancel())
                    return double.NaN;
                classify_reference(referenceInside, pts, cls, from, cancel == null ? samples : Math.Min(samples, from + cancelChunk), serial);
                if (cancel == null)
                    break;
            }
            int inputSolid = 0;
            foreach (int c in cls)
                inputSolid += c;
            if (inputSolid == 0) {
                // no sample in the reference's solid: the strata (NaN if they find none either, eg a single open sheet: not defined)
                if (strata == null && hasStrata)
                    strata = region.Strata;
                if (strata != null) {
                    if (strataPilotRate == 0)
                        return double.NaN;
                    return strata.VolumeIoU(referenceInside, resultInside, out missing, out extra, samples, seed, serial);
                }
                return double.NaN;
            }
            Vector3d[] known = resultCache != null && resultCache.Points != null && resultCache.Points.Length == samples ? resultCache.Points : null;
            bool[] knownInside = known != null ? resultCache.Inside : null;
            bool[] inside = resultCache != null ? new bool[samples] : null;
            for (int from = 0; from < samples; from += cancel == null ? samples : cancelChunk) {
                if (cancel != null && cancel())
                    return double.NaN;
                gParallel.BlockStartEnd(from, (cancel == null ? samples : Math.Min(samples, from + cancelChunk)) - 1, (start, end) => {
                for (int k = start; k <= end; ++k) {
                    bool b = (known != null && same_bits(known[k].x, pts[k].x) && same_bits(known[k].y, pts[k].y) && same_bits(known[k].z, pts[k].z)) ? knownInside[k] : resultInside(pts[k]);
                    if (inside != null) inside[k] = b;
                    cls[k] |= b ? 2 : 0;
                }
                }, 256, serial);
            }
            if (resultCache != null) {
                resultCache.Points = pts;
                resultCache.Inside = inside;
            }
            int both = 0, onlyIn = 0, onlyOut = 0;
            foreach (int c in cls) {
                if (c == 3) both++; else if (c == 1) onlyIn++; else if (c == 2) onlyOut++;
            }
            missing = (double)onlyIn / inputSolid;
            extra = (double)onlyOut / inputSolid;
            int union = both + onlyIn + onlyOut;
            return (double)both / union;
        }

        static void classify_reference(Func<Vector3d, bool> referenceInside, Vector3d[] pts, int[] cls, int from, int to, bool serial)
        {
            if (to <= from)
                return;
            gParallel.BlockStartEnd(from, to - 1, (start, end) => {
                for (int k = start; k <= end; ++k)
                    cls[k] = referenceInside(pts[k]) ? 1 : 0;
            }, 256, serial);
        }

        static Func<Vector3d, bool> winding_inside(DMesh3 mesh)
        {
            DMeshAABBTree3 tree;
            return winding_inside(mesh, out tree);
        }

        static Func<Vector3d, bool> winding_inside(DMesh3 mesh, out DMeshAABBTree3 tree)
        {
            var t = new DMeshAABBTree3(mesh, true);
            t.FastWindingNumber(Vector3d.Zero);    // cache before parallel use
            tree = t;
            return (p) => t.FastWindingFor(p, 0.5) > 0.5;
        }

        // Does the input (with no sample of the IoU in its solid) enclose a volume after all, too small to be hit?
        // Sampled only near the input itself.
        // shared: the region the caller's estimate sampled (of input and its result), whose strata, if built, are taken here instead of building
        // those of input alone again (#1985: the components and a grid of up to 2^21 cells). Their core holds input's components (and the
        // result's), so its samples reach input's solids as those of input's own strata; the first loop, on input's own region, is as before
        internal static bool has_solid(Func<Vector3d, bool> inside, DMesh3 input, int seed, SampleRegion shared = null, bool allowEmptyRestCertificate = true)
        {
            SampleRegion region = sample_region(input, null, allowEmptyRestCertificate);
            var rnd = new Random(seed);
            for (int k = 0; k < 4096; ++k)
                if (inside(region.Next(rnd)))
                    return true;
            // (then the core of the strata, the cells at the components: in a region far larger than the solids, eg parts far apart, a solid is
            // too small a share of it to be hit, #1985)
            // (only where input's own region is the whole-box fallback, as before: a shared region can be that fallback for the result's
            // components alone)
            SampleStrata strata = region.WholeBox == false ? null : (shared?.Strata ?? region.Strata);
            if (strata != null && strata.HasCore)
                for (int k = 0; k < 4096; ++k)
                    if (inside(strata.NextCore(rnd)))
                        return true;
            return false;
        }
    }
}
