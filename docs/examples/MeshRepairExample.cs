using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Mesh repair. MeshAutoRepair keeps the input triangles where it can (welds, removes degenerate and
    /// duplicate parts, fills holes, orients). MeshRobustRepair runs it; when the result is not clean (open,
    /// non-manifold or self-intersecting) it resolves the self-intersections exactly (keeps the geometry),
    /// falls back to winding number solidify when that is not clean either, and to an alpha wrap as the
    /// last resort (AlphaWrapFallback).
    /// </summary>
    public static class MeshRepairExample
    {
        /// <summary> Repairs a copy of input with MeshAutoRepair. Always read the result from repair.Mesh. </summary>
        public static DMesh3 AutoRepair(DMesh3 input)
        {
            var repair = new MeshAutoRepair(new DMesh3(input)) {   // modifies the mesh it gets
                PostRepairCleanup = true                         // also remove duplicates, bowties, folds, inside-out parts
            };
            repair.Apply();     // false only if cancelled; true does not mean closed, so check the result
            return repair.Mesh; // a compacted copy, with vertex normals
        }

        /// <summary>
        /// Repair with a guaranteed clean result. usedExactResolve / usedSolidify say which fallback was needed
        /// (neither: the repair result was clean).
        /// </summary>
        public static DMesh3 RobustRepair(DMesh3 input, out bool usedExactResolve, out bool usedSolidify, out string fallbackReason)
        {
            var repair = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 96 };
            if (!repair.Apply()) {
                usedExactResolve = usedSolidify = false;
                fallbackReason = "failed";
                return null;
            }
            usedExactResolve = repair.UsedExactResolve;   // why not: repair.ExactResolveReason
            usedSolidify = repair.UsedSolidify;
            fallbackReason = repair.FallbackReason;       // "" if the repair result was clean, eg "self-intersections"
            return repair.Mesh;                           // MeshRobustRepair.NotCleanReason(repair.Mesh) == ""
        }

        /// <summary>
        /// The lost-area report (MeasureLostArea, opt-in): the share of the input's surface that is farther than the stage's tolerance from the
        /// result. An interior wall of a solid is lost by design (the result is the solid), so a large share is not damage by itself.
        /// </summary>
        public static double LostAreaShare(DMesh3 input, out int lostTriangles, out double maxDistance)
        {
            var repair = new MeshRobustRepair(new DMesh3(input)) { MeasureLostArea = true };
            repair.Apply();         // false for a lost part, a cancel: the report is there wherever a result is (NaN without one)
            lostTriangles = repair.LostTriangleIds.Count;       // ids of input's triangles, to locate the loss
            maxDistance = repair.LostAreaMaxDistance;           // the largest distance of any sample of the input to the result
            return repair.LostAreaShare;                        // repair.LostArea is the area; both sides of a sheet count
        }

        /// <summary>
        /// Repair with a check of the outside (MarkLostSurface, on by default): wallLost says that the result has lost surface there, eg a wall that is
        /// thinner than a cell of the solidify's grid; sheetLost, that an open sheet is gone, which no closed result can keep (thicken it first). The result
        /// is a clean solid either way; whether it is still useful is the caller's to say.
        /// </summary>
        public static DMesh3 RepairAndCheckWalls(DMesh3 input, out bool wallLost, out bool sheetLost, out double lostShare)
        {
            var repair = new MeshRobustRepair(new DMesh3(input));
            bool ok = repair.Apply();
            wallLost = (repair.ResultLosses & MeshRobustRepair.Losses.OuterSurface) != 0;
            sheetLost = (repair.ResultLosses & MeshRobustRepair.Losses.OpenSurface) != 0;
            lostShare = repair.LostSurfaceShare;                // of the input's area; NaN if there is no result to measure
            return ok ? repair.Mesh : null;                     // null: see repair.ResultReason
        }

        /// <summary>
        /// Repair that tries again where the result lost surface (RepairLostSurface, opt-in): the result is only replaced by one that keeps
        /// the shape better. triedAgain says that it was; the mesh can then be an alpha wrap, with many more triangles.
        /// </summary>
        public static DMesh3 RepairKeepingWalls(DMesh3 input, out bool triedAgain, out bool stillLost)
        {
            var repair = new MeshRobustRepair(new DMesh3(input)) { RepairLostSurface = true };
            bool ok = repair.Apply();
            triedAgain = repair.LostSurfaceAttempt != MeshRobustRepair.LostSurfaceAttempts.None;
            // (ThickenedSurface is no loss: a flat sheet was kept, as a thin plate)
            stillLost = (repair.ResultLosses & ~MeshRobustRepair.Losses.ThickenedSurface) != MeshRobustRepair.Losses.None;    // no attempt was better: look at it, or thicken the input
            return ok ? repair.Mesh : null;
        }

        /// <summary>
        /// Repair of a file that may be no solid at all but only surfaces, eg a stage set or a scanned terrain (WrapInput; by default only filled attics and the like are wrapped): such a file becomes a solid
        /// around its surfaces. thickness says about how far it reaches beyond them, 0 for a file that was repaired as a solid.
        /// </summary>
        public static DMesh3 RepairSurfaces(DMesh3 input, out double thickness)
        {
            var repair = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles };
            bool ok = repair.Apply();
            bool thickened = (repair.ResultLosses & MeshRobustRepair.Losses.ThickenedSurface) != 0;
            thickness = thickened ? repair.UsedSurfaceThickness : 0;    // (the same units as the input)
            return ok ? repair.Mesh : null;
        }

        /// <summary>
        /// Repair of a broken triangle soup that keeps its sharp edges if the repair ends in the alpha wrap: the sharp-feature
        /// pass on the wrap, with the creases taken from the soup's varifold (no welded edges needed). wrapped says whether the
        /// wrap was used (otherwise the switches change nothing). wrapRelativeAlpha: the wrap's alpha is the diagonal over it
        /// (the offset a tenth of that), the repair's default 300; smaller is coarser and faster.
        /// </summary>
        public static DMesh3 RobustRepairKeepingCreases(DMesh3 soup, out bool wrapped, double wrapRelativeAlpha = 300)
        {
            var repair = new MeshRobustRepair(new DMesh3(soup)) {
                WrapRelativeAlpha = wrapRelativeAlpha, WrapRelativeOffset = 10 * wrapRelativeAlpha,
                AlphaWrapSharpFeatures = true,          // recover the input's creases on the raw wrap
                AlphaWrapSharpFeaturesOnSoups = true    // ... also where the input has no edge with two triangles
            };
            wrapped = false;
            if (!repair.Apply())
                return null;
            wrapped = repair.UsedAlphaWrap;               // repair.AlphaWrapSharpFeaturesApplied: the pass changed the wrap
            return repair.Mesh;
        }
    }
}
