// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using g3.CoreMathPort;

// MeshRepairMetrics: the volume comparisons of a result with its input (volume IoU, lost and missing solid, the readings of the nesting)
namespace gs
{
    public static partial class MeshRepairMetrics
    {
        /// <summary>
        /// Intersection over union of the solids of input and result, from samples (deterministic): a point is
        /// inside the input where the generalized winding number of its oriented copy (WindingContouring.OrientedCopy:
        /// inside-out parts flipped, as the solidify fallback does; the nesting of closed shells is read by the nonzero rule: an outward shell inside
        /// another merges; ComponentsFlippedByNesting, NestingReadingsIoU, #1609, #2609) is > 0.5, inside the result likewise. 1 = same
        /// solid. Also returns the parts of the input solid missing in the result (eg lost thin walls) and the result
        /// solid not in the input (eg filled cavities), relative to the input solid. NaN if the input encloses no
        /// volume (eg a single open sheet: it has no closed component of nonzero volume either), 0 if the input has no
        /// triangles, and 0 (missing and extra NaN) if the input's solid is too small to be hit by the samples at all
        /// (then the result's solid is far larger). If the oriented copy encloses nothing although the input has closed
        /// components of nonzero volume (far open parts can decide the sign of the whole and turn the closed solids
        /// inside out, #1932), the result is not accepted by default: the closed components of the input (the welded copy for an unwelded input, as Apply() gives it) count as the solid (ClosedReference:
        /// without those that a nearly closed open body encloses, oriented by the nonzero rule,
        /// MeshPostRepairCleanup.OrientationFlips), and only what the result lacks of it is judged, not its extra volume (open parts may be
        /// closed in a repair). The returned value is then 1 - the missing share of that solid (not an IoU), missing is that share and extra NaN.
        /// NaN stays where there are no such closed components, or where they have no solid either.
        /// Estimated from samples random points (fixed seed, so repeatable) in the bounds of the triangles of both
        /// meshes, or, for meshes with up to MaxSampledComponents components, only near the components (where the
        /// winding number can reach 0.5), so components far apart are sampled as densely as a single one; small
        /// differences are sampling noise. Above MaxSampledComponents components, where none of the samples of the whole box lies in the input's
        /// solid (parts far apart, #1985), they are drawn again in strata, the grid cells at the components and the rest of the box (SampleStrata),
        /// before the input counts as having no solid.
        /// </summary>
        public static double VolumeIoU(DMesh3 input, DMesh3 result, out double missing, out double extra, int samples = 100000, int seed = 1)
        {
            missing = extra = 0;
            if (input.TriangleCount == 0)
                return 0;
            double scale = normalizing_scale(input, result);
            if (scale != 1)
                return VolumeIoU(scaled(input, scale), scaled(result, scale), out missing, out extra, samples, seed);
            // the solid the solidify fallback sees: inside-out inputs (winding number -1 inside) count as
            // their solid, not as none
            return volume_iou_of(new SolidReference(input), SolidReference.Unoriented(result), out missing, out extra, samples, seed);
        }

        /// <summary>
        /// (#3132) The solid of an input whose triangles disagree in orientation (InconsistentlyOrientedEdges > 0): welded and made consistent per component
        /// (as MeshRobustRepair reads its input for ResultVolumeIoU), then oriented as WindingContouring.OrientedCopy does. The raw winding number of such an
        /// input cancels inside the solid, so an IoU against it measured a solid that is not there. Null for a consistently oriented input (the callers then
        /// read it as before, bit for bit).
        /// </summary>
        internal static DMesh3 OrientedForVolume(DMesh3 input)
        {
            return OrientedForVolume(input, out _);
        }

        /// <summary> OrientedForVolume(input), and per triangle id of the result the id of the triangle of input it comes from (null with a null result) </summary>
        internal static DMesh3 OrientedForVolume(DMesh3 input, out int[] triangleIds)
        {
            triangleIds = null;
            return input.TriangleCount > 0 && InconsistentlyOrientedEdges(input) > 0 ? MeshRobustRepair.OrientedReference(input, out triangleIds) : null;
        }

        /// <summary> VolumeIoU of two solids whose inside tests (and trees) exist already </summary>
        internal static double VolumeIoU(SolidReference input, SolidReference result, out double missing, out double extra, int samples, int seed)
        {
            missing = extra = 0;
            if (input.Mesh.TriangleCount == 0)
                return 0;
            double scale = normalizing_scale(input.Mesh, result.Mesh);
            if (scale != 1)
                return volume_iou_of(input.Scaled(scale), SolidReference.Unoriented(scaled(result.Mesh, scale)), out missing, out extra, samples, seed);
            return volume_iou_of(input, result, out missing, out extra, samples, seed);
        }

        // Without a solid in the input's oriented copy (NaN) but with closed parts that no open body encloses, and only then, the reference is the solid of those
        // closed parts (ClosedReference) and only what the result lacks of it is judged (#1932)
        static double volume_iou_of(SolidReference input, SolidReference result, out double missing, out double extra, int samples, int seed)
        {
            SampleRegion region = sample_region(input.Mesh, result.Mesh);
            double iou = volume_iou(input.Inside, region, result.Inside, out missing, out extra, samples, seed, false);
            if (double.IsNaN(iou)) {
                if (has_solid(input.Inside, input.Mesh, seed, region)) {
                    missing = extra = double.NaN;
                    return 0;
                }
                SolidReference closed = input.ClosedOnly();
                if (closed != null) {
                    double share = missing_share(closed.Inside, closed_region(closed.Mesh), result.Inside, samples, seed, false, double.NaN, 0);
                    if (double.IsNaN(share) == false) {
                        missing = share;
                        extra = double.NaN;     // (extra volume is not judged: open parts of the input may be closed in the result)
                        return 1 - share;
                    }
                    if (has_solid(closed.Inside, closed.Mesh, seed)) {
                        missing = extra = double.NaN;
                        return 0;
                    }
                }
            }
            return iou;
        }

        /// <summary>
        /// The closed parts of input (the input itself, not its oriented copy) that stand in for its solid where the oriented copy (WindingContouring.OrientedCopy) encloses
        /// nothing although the input has closed components of nonzero exact volume (#1932: the flux of far open parts decides the sign of the whole
        /// and turns the closed solids inside out): the closed components, without those that an odd number of nearly closed open components
        /// enclose (a cavity of an open shell, a solid inside one: their meaning depends on the open body), each outward unless it is a cavity
        /// of closed components by parity (MeshPostRepairCleanup.FindInvertedComponents), with no global reversal. null if none is left.
        /// </summary>
        internal static DMesh3 ClosedReference(DMesh3 input)
        {
            return input == null || input.TriangleCount == 0 ? null : MeshPostRepairCleanup.ClosedReference(input);
        }

        /// <summary>
        /// The sample region of a closed reference (ClosedReference): the boxes of its connected components, each expanded by 1 % of its diagonal, with
        /// no cap on their number. (sample_region, made for open surfaces, expands the boxes for their winding margin and falls back to the whole box
        /// above MaxSampledComponents components: far too sparse here, where the share of the samples in the solid decides how small a missing part can be seen.)
        /// </summary>
        internal static SampleRegion closed_region(DMesh3 closed)
        {
            var comps = new MeshConnectedComponents(closed);
            comps.FindConnectedT();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (var comp in comps.Components) {
                var box = AxisAlignedBox3d.Empty;
                foreach (int tid in comp.Indices)
                    box.Contain(closed.GetTriBounds(tid));
                box.Expand(0.01 * box.DiagonalLength);
                boxes.Add(box);
            }
            return boxes.Count == 0 ? new SampleRegion(TriangleBounds(closed)) : new SampleRegion(boxes, true);
        }

        /// <summary>
        /// The share of the samples in the solid of the reference (referenceInside, sampled in region, Random(seed)) that lie outside the
        /// result: what the result lacks of the reference. Extra volume of the result is not judged. NaN if no sample is in the reference.
        /// maxShare (not NaN): as VolumeIoUAtLeast, samples in rounds, stopping when the Wilson interval (z) of the share lies on one
        /// side of maxShare. Deterministic (counts only), also in parallel.
        /// </summary>
        internal static double missing_share(Func<Vector3d, bool> referenceInside, SampleRegion region, Func<Vector3d, bool> resultInside,
            int samples, int seed, bool serial, double maxShare, double z)
        {
            var rnd = new Random(seed);
            int done = 0, solid = 0, missing = 0;
            int round = double.IsNaN(maxShare) ? samples : Math.Max(1, samples / 32);
            while (done < samples) {
                int count = Math.Min(samples, done + round) - done;
                var pts = new Vector3d[count];
                for (int k = 0; k < count; ++k)
                    pts[k] = region.Next(rnd);
                var cls = new byte[count];
                gParallel.BlockStartEnd(0, count - 1, (start, end) => {
                    for (int k = start; k <= end; ++k)
                        if (referenceInside(pts[k]))
                            cls[k] = (byte)(resultInside(pts[k]) ? 1 : 2);
                }, 256, serial);
                foreach (byte c in cls) {
                    if (c != 0) ++solid;
                    if (c == 2) ++missing;
                }
                done += count;
                round = done;
                if (double.IsNaN(maxShare) == false && solid > 0 && done < samples) {
                    double lo, hi;
                    wilson(missing, solid, z, out lo, out hi);
                    if (hi < maxShare || lo > maxShare)
                        break;
                }
            }
            return solid == 0 ? double.NaN : (double)missing / solid;
        }

        /// <summary>
        /// Does result lack more than maxShare of the solid of asGiven, if the space inside its inside-out parts (winding number below -0.5) counts as
        /// solid where reading (the same input, re-oriented) is solid? The winding number of the input as given has such an open part as empty, so a
        /// result without it agrees with asGiven alone. A cavity is not solid in reading and does not count.
        /// </summary>
        internal static bool LosesInsideOutParts(SolidReference reading, SolidReference asGiven, SolidReference result, double maxShare,
            int samples = 100000, int seed = 1, double z = 4)
        {
            DMeshAABBTree3 tree = asGiven.Tree;
            if (tree == null)
                return false;
            double scale = normalizing_scale(asGiven.Mesh, result.Mesh);
            if (scale != 1)
                return LosesInsideOutParts(reading.Scaled(scale), asGiven.Scaled(scale), result.Scaled(scale), maxShare, samples, seed, z);
            Func<Vector3d, bool> solid = (p) => {
                double w = tree.FastWindingFor(p, 0.5);
                return w > 0.5 || (w < -0.5 && reading.Inside(p));
            };
            return missing_share(solid, sample_region(asGiven.Mesh, null), result.Inside, samples, seed, false, maxShare, z) > maxShare;
        }

        // winding numbers of an open mesh up to which a point is outside and from which it is inside; between them, near a hole, the mesh does not say (the middle
        // between the values of a closed mesh, 0 and 1, and the threshold 1/2 of the solid)
        const double DecidedOutside = 0.25, DecidedInside = 0.75;

        /// <summary>
        /// VolumeIoUAtLeast, but the points where the winding number of the reference (nonzero rule: each part by its sign) lies between 1/4 and 3/4 count as agreeing: an
        /// open mesh does not say there on which side of a hole's cap they are
        /// </summary>
        internal static bool DecidedVolumeIoUAtLeast(SolidReference reference, SolidReference result, double minIoU, out double iou)
        {
            DMeshAABBTree3 tree = reference.Tree;
            if (tree == null || result.Mesh.TriangleCount == 0)
                return VolumeIoUAtLeast(reference, result, minIoU, out iou);
            // (scaled here: the inside test below holds for this pair at this size)
            double scale = normalizing_scale(reference.Mesh, result.Mesh);
            if (scale != 1)
                return DecidedVolumeIoUAtLeast(reference.Scaled(scale), result.Scaled(scale), minIoU, out iou);
            var decided = reference.With((p) => {
                double w = reference.WindingFor(p, DecidedInside, DecidedOutside);
                return w >= DecidedInside || (w > DecidedOutside && result.Inside(p));
            });
            return VolumeIoUAtLeast(decided, result, minIoU, out iou);
        }

        /// <summary>
        /// Does result lack more than MaxCutShare of the reference's solid (winding number beyond 1/2), or has the reference none? On a flat cap of a hole the
        /// winding number is about 1/2, and the missing cap only lowers it inside, so the solid at 1/2 lies within the true one where the hole was flat or
        /// convex: a hole fill that lies outside it may be right, one that cuts into it caves in. Judged at all points, also where the winding number does not decide
        /// </summary>
        internal static bool CutsIntoTheSolid(SolidReference reference, SolidReference result, int samples = 100000, int seed = 1, double z = 4)
        {
            double scale = normalizing_scale(reference.Mesh, result.Mesh);
            if (scale != 1)
                return CutsIntoTheSolid(reference.Scaled(scale), result.Scaled(scale), samples, seed, z);
            double missing = missing_share(reference.Inside, sample_region(reference.Mesh, null), result.Inside, samples, seed, false, MaxCutShare, z);
            return !(missing <= MaxCutShare);
        }
        // on 500 random damaged shapes with a known solid every result that was worse than the fallback's by more than 1 % of volume lacked at least 4 %
        internal const double MaxCutShare = 0.03;

        /// <summary>
        /// Does result lack most of a connected part of the reading, an open one included, or fill most of a cavity whose wall is such a part? The space that only this part makes solid (winding number
        /// of the reading at least 3/4, without the part at most 1/4: between them the winding number of an open mesh does not decide) is sampled in the part's box until 64 of at most 2048 points lie in it; the
        /// part is lost if fewer than half of them lie in the result. For the wall of a cavity it is the space that
        /// is empty in the reading, solid without the wall, and lost if more than half of it is solid in the result. Parts with fewer than 8 such points (sheets, wide open parts, walls thin against their box, parts inside others) and parts below MinComponentDiagonal of the largest are not
        /// judged; at most maxParts, the largest boxes first. Deterministic (seed); stops at the first lost part, and at each part where the rest of its points cannot change the answer. Unlike LostComponents, which leaves open parts out.
        /// </summary>
        internal static bool LosesAPartOrCavity(SolidReference reading, SolidReference result, int maxParts = 1000, int seed = 1)
        {
            DMesh3 mesh = reading.Mesh;
            if (mesh.TriangleCount == 0 || reading.Tree == null)
                return false;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var parts = new List<KeyValuePair<double, int[]>>();
            foreach (var comp in comps.Components) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in comp.Indices)
                    box.Contain(mesh.GetTriBounds(t));
                parts.Add(new KeyValuePair<double, int[]>(MeshRobustRepairLostParts.diagonal(box), comp.Indices));
            }
            double min = MinComponentDiagonal * parts.Max(p => p.Key);
            parts = parts.Where(p => p.Key > 0 && p.Key >= min).OrderByDescending(p => p.Key).Take(maxParts).ToList();
            // (the first lost part decides: the others stop. No answer but this one leaves the loop, so it does not depend on their order)
            bool found = false;
            gParallel.ForEach(Interval1i.Range(parts.Count), (k) => {
                if (Volatile.Read(ref found))
                    return;
                var part = DMesh3.WithoutNormals();
                var map = new Dictionary<int, int>();
                Func<int, int> vertex = (v) => {
                    int m;
                    if (map.TryGetValue(v, out m) == false)
                        map[v] = m = part.AppendVertex(mesh.GetVertex(v));
                    return m;
                };
                foreach (int t in parts[k].Value) {
                    Index3i tri = mesh.GetTriangle(t);
                    part.AppendTriangle(vertex(tri.a), vertex(tri.b), vertex(tri.c));
                }
                DMeshAABBTree3 own;
                winding_inside(part, out own);
                AxisAlignedBox3d box = TriangleBounds(part);
                var rnd = new Random(seed + 7919 * k);
                int inside = 0, covered = 0;
                // (a sheet in a coordinate plane: each point of its box lies on it, where it adds one half. With no more than that the point is solid by this part only if the whole is at the limit to the
                // last digits, so the whole, which is far larger, is not asked)
                double enough = box.Width == 0 || box.Height == 0 || box.Depth == 0 ? DecidedInside - DecidedOutside + 1e-6 : 0;
                // (up to where half of the 64 points are covered, or more than half are not: the rest cannot change the answer)
                for (int tries = 0; tries < 2048 && covered < 32 && inside - covered <= 32; ++tries) {
                    if (Volatile.Read(ref found))
                        return;
                    var p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    double byPart = reading.Counted(parts[k].Value[0], own.FastWindingNumber(p));
                    if (Math.Abs(byPart) < enough)
                        continue;
                    int side = reading.SolidByPart(p, byPart, DecidedInside, DecidedOutside);
                    if (side == 0)
                        continue;
                    bool solid = side > 0;
                    inside++;
                    if (result.Inside(p) == solid)
                        covered++;
                }
                if (inside >= 8 && 2 * covered < inside)
                    Volatile.Write(ref found, true);
            });
            return found;
        }

        /// <summary>
        /// Is VolumeIoU(input, result) at least minIoU? Samples are classified in rounds (samples / 32, then
        /// doubling), and after each round the share of the union that is in only one of the solids gets a
        /// confidence interval (Wilson score, z standard deviations); the answer is given as soon as the interval
        /// lies on one side of 1 - minIoU and the input's solid has been found. An early answer differs from the one
        /// with all samples only by chance, about the probability of a z-sigma deviation (z = 4: about 3e-5, times the
        /// number of rounds; with cells, two intervals share it).
        /// If the oriented input and the result are both winding-closed (ExactMeshBoolean.IsWindingClosed), the
        /// samples are drawn only from the cells of an octree that the surfaces touch (VolumeSampleCells); the cells
        /// no triangle touches lie inside or outside each solid entirely and count with their exact volume. This
        /// estimates the same IoU with less variance and fewer samples (docs/internal/design/VOLUME_CHECK_SAMPLING.md).
        /// Otherwise (open meshes) the samples are those of VolumeIoU: with all of them (results close to minIoU) the
        /// answer and iou are those of VolumeIoU.
        /// iou is the estimate from the samples used; NaN (and true) if the input encloses no volume (no solid in its oriented copy
        /// and no closed component of nonzero volume that no open body encloses, or none with a solid), as VolumeIoU; in the fallback of VolumeIoU
        /// (#1932: the closed components stand in for an oriented copy without a solid) iou is 1 - the share of their solid that the result lacks,
        /// true if that share is at most 1 - minIoU; 0 (and false) if its solid is too small to be hit by the samples.
        /// Typically 10-30x cheaper than VolumeIoU for results that clearly agree with the input.
        /// </summary>
        public static bool VolumeIoUAtLeast(DMesh3 input, DMesh3 result, double minIoU, out double iou, int samples = 100000, int seed = 1, double z = 4)
        {
            return VolumeIoUAtLeast(new SolidReference(input), SolidReference.Unoriented(result), minIoU, out iou, samples, seed, z);
        }

        /// <summary>
        /// The number of closed components of input that the reference of VolumeIoU (WindingContouring.OrientedCopy) reverses although they are outward
        /// by their own volume, the number of shells that the nonzero rule orients differently from the parity reading (#1609, #2609, as
        /// MeshRobustRepair.ComponentsFlippedByNesting): by parity a closed shell inside an odd number of others is a cavity, so an outward shell inside another
        /// (an insert in a housing, a part modelled twice) would be reversed and hollow, where the nonzero rule merges it. 0 for an input without such a shell,
        /// and for a real cavity (inward inside outward). The reference follows the nonzero rule; the IoU of the two readings is NestingReadingsIoU
        /// </summary>
        public static int ComponentsFlippedByNesting(DMesh3 input)
        {
            return MeshPostRepairCleanup.CountFlippedByNesting(input);
        }

        /// <summary>
        /// The volume IoU of the two readings of the nesting of input (#1609): its parity reading (a shell
        /// inside an odd number of others is a cavity) and its oriented copy (WindingContouring.OrientedCopy, the nonzero rule). 1 if they are the same solid, in
        /// particular for an input with no outward shell inside another (count 0, no sampling); otherwise the VolumeIoU of the two readings with samples
        /// samples (an estimate, repeatable, the same for 2^k scales). The VolumeIoU of a result against input follows the nonzero reading. count is ComponentsFlippedByNesting(input)
        /// </summary>
        public static double NestingReadingsIoU(DMesh3 input, out int count, int samples = 100000, int seed = 1)
        {
            DMesh3 reading, union;
            MeshPostRepairCleanup.NestingReadings(input, out reading, out union, out count);
            if (count == 0)
                return 1;
            double missing, extra;
            return VolumeIoU(reading, union, out missing, out extra, samples, seed);
        }

        /// <summary>
        /// The volume IoU of the two readings of the nesting below which an input counts as ambiguous (#2609, owner decision 2026-12-11): the nonzero
        /// rule reads the input unless the parity reading (a shell inside another is a cavity) is a different solid by more than half, ie an inner shell
        /// of more than half of the volume of the one around it (a hollow body whose inner wall has the wrong orientation). A MinVolumeIoU below this
        /// stands (the check is off for 0)
        /// </summary>
        internal const double NestingMinIoU = 0.5;

        /// <summary>
        /// the volume IoU below which the two readings count as ambiguous for a caller's MinVolumeIoU: at most NestingMinIoU, but a value above 1 (every
        /// ambiguity refused, as before) and the caller's own lower value keep their meaning
        /// </summary>
        internal static double NestingBound(double minVolumeIoU) => minVolumeIoU > 1 ? minVolumeIoU : Math.Min(minVolumeIoU, NestingMinIoU);

        // is the nesting of mesh ambiguous (#1609): an outward shell inside another (count) and the volume IoU of the parity reading and the plain
        // union below minIoU? For the operations that read their input by WindingContouring.OrientedCopy; minIoU 0 only counts
        internal static bool NestingAmbiguous(DMesh3 mesh, double minIoU, out int count, Func<bool> cancel = null)
        {
            if (!(minIoU > 0)) {
                count = MeshPostRepairCleanup.CountFlippedByNesting(mesh);
                return false;
            }
            DMesh3 reading, union;
            MeshPostRepairCleanup.NestingReadingsWithOutward(mesh, out reading, out union, out count, out int outward);
            // (only an outward shell inside an outward one is refused: two inward shells of the same orientation merge like two outward ones: the owner decided to refuse only the outward case, #2609)
            if (count == 0 || outward == 0)
                return false;
            // (a cancel before the sampling: the caller sees it and stops)
            if (cancel != null && cancel())
                return false;
            double iou;
            // (the reading is oriented already)
            return VolumeIoUAtLeast(SolidReference.Unoriented(reading), SolidReference.Unoriented(union), NestingBound(minIoU), out iou) == false;
        }
    }
}
