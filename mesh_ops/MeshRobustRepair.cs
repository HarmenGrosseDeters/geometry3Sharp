// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Repair that ends with a clean solid wherever possible: MeshAutoRepair (with the post-repair
    /// cleanup) first, which keeps the input triangles; if its result is not clean, its self-intersections
    /// are resolved exactly (ExactResolve: ExactMeshBoolean.Resolve, which keeps the geometry); if that is not
    /// clean either, the repaired mesh is solidified (winding number, adaptive dual contouring), which gives a
    /// closed, manifold surface without self-intersections at the cost of remeshing it (deviation about a
    /// cell, see SolidifyResolution). If the solidify fails or its result is not clean either (rare:
    /// self-intersections where thin sheets meet in few cells), the mesh is alpha wrapped (MeshAlphaWrap,
    /// AlphaWrapFallback), whose result is always closed, manifold and free of self-intersections, but wraps
    /// over cavities and gaps narrower than about 2 alpha and lies about Offset outside the input (simplified,
    /// SimplifyAlphaWrap: within half an Offset of that).
    ///
    /// Clean means: closed, no bowties, no degenerate triangles, consistently oriented, no inside-out components (read by the nonzero rule, #2609: an outward shell inside an outward one is
    /// none, so a result may keep such a redundant nested shell) and, if CheckSelfIntersections, no self-intersections (exact, MeshRepairMetrics).
    ///
    /// A result can still have lost volume (eg a self-overlapping input made non-overlapping by dropping a
    /// layer, or parts removed by erosion): if its solid agrees with the input's winding number solid less than
    /// MinVolumeIoU, or it lost a whole component of the input (CheckLostComponents: a part too small for the IoU),
    /// the input itself is used instead, resolved exactly, solidified or wrapped (its winding number solid is the
    /// reference; UsedInput). The solidify and the wrap themselves are not checked for volume (they change the geometry by about
    /// a cell or the offset, and lose parts smaller than that); a separable part they lose is reported by the final check below.
    ///
    /// Components far apart compared to their size (eg a part 1e8 away from parts of size 1): the degenerate area of
    /// NotCleanReason, 1e-12 of the squared diagonal of all triangles, then covers their real triangles, and the cleanups
    /// of the exact resolve collapse them. If the exact resolve fails and some component has triangles below that area,
    /// it runs once more with the cleanups relative to the diagonal of the largest component; if that resolve is clean
    /// but for the area of NotCleanReason, Apply() returns false with the resolved mesh in Mesh and ResultReason
    /// ScaleDisparity (the solidify and the wrap, relative to the same diagonal, would lose the parts). With such components
    /// (the input has a triangle below that area) the repair stage's cleanup and tolerances (MeshAutoRepair.CleanupReferenceDiagonal,
    /// the relative tolerances) and the cleanups of the exact resolve are relative to the largest component from the first attempt on,
    /// so a part is not collapsed or eroded by the diagonal of all triangles (before: a part kept 70 to 85 % of its volume with true).
    /// In every other scene of several parts (components whose boxes meet are one part) the lengths by which the cleanups may move or remove surface are
    /// fractions of the largest part, not of all triangles (#3248: a thin plate next to a part 600 away kept half its volume with true).
    /// A resolve the first attempts accept is otherwise unchanged, except where a closed part of the input is missing from it (judged relative to
    /// the largest connected component, MeshRepairMetrics.LostComponents): that resolve is rejected and the retry starts from the input.
    /// An Apply() that ends with such a part lost, by any stage, is false with ResultReason LostFarPart (never a silent loss
    /// with true). Only for inputs whose components lie so far apart that a triangle of one is below that area; the relative cleanups and tolerances only for a closed input of at most 64 components (a cracked surface or a soup has pieces, not parts), the lost part checks only with MinVolumeIoU &gt; 0; independent of CheckLostComponents, which judges relative to all triangles and stays off by default.
    /// Last, for any input of two or more separable parts (components whose boxes, padded by 1e-3 of their own diagonals, meet; closed
    /// and open), every part of at least 4 triangles is judged against its own diagonal: one the result does not reach makes Apply() false
    /// with LostFarOpenPart (open), LostHollowSpace (the wall of a hollow space), LostFarPart (closed, components far apart as above) or LostSeparatePart (closed, otherwise), also where
    /// the far-part switch above does not fire (MeshRobustRepairLostParts;
    /// only with MinVolumeIoU &gt; 0, as the other checks against the input). Also a speck below 1e-3 of the largest component, which the
    /// repair removes and LostComponents does not judge, is reported then (the owner's rule of 2026-11-10: no silent loss of a part).
    ///
    /// Behaviour: the result is in <see cref="Mesh"/> after Apply(), a new mesh object. The mesh passed to the
    /// constructor is used as the working mesh of MeshAutoRepair and is modified by it (also its unused vertices are
    /// removed, they are no part of the solid), so pass a copy if
    /// you need the input afterwards. Check UsedExactResolve / UsedSolidify / UsedAlphaWrap / FallbackReason (and
    /// ExactResolveReason, SolidifyReason) to see which path was taken.
    /// Cost: the self-intersection check and the volume comparison are cheap compared to the solidify
    /// fallback, whose cost grows with SolidifyResolution. With the alpha wrap fallback (and
    /// CheckSelfIntersections), a solidify whose contour self-intersects is stopped before its cleanup and
    /// reduction (MeshWindingNumberSolidify.StopIfSelfIntersecting) and wrapped right away.
    ///
    /// Use MeshAutoRepair alone if the input triangles must be kept (no remeshing), MeshWindingNumberSolidify
    /// to always remesh, ExactMeshBoolean.Resolve to resolve self-intersections exactly without remeshing.
    ///
    /// Working frame: Apply() scales the mesh by a power of two (exact) to an extent in [1, 2), runs every stage there and scales the result back,
    /// so a scene and its 2^k scaled copy give the same result up to the scale, bit for bit, at every scale of the supported range (design note
    /// docs/internal/design/ROBUST_REPAIR_SCALE_FREE.md, option A). Lengths set by the caller are in its units and are scaled into the frame
    /// (RoundingAbsoluteTolerance, the absolute tolerances and CleanupReferenceDiagonal set by ConfigureRepair, as constants: do not derive them from
    /// repair.Mesh, which is in the frame); the callbacks ConfigureRepair and ConfigureWrapQuality see frame objects. ConfigureRepair is called once on an empty
    /// probe first: with ToleranceMode.Absolute, or if it throws there, the frame is not used. The meshes and lengths of the public Solidify and AlphaWrap (Result, Mesh, UsedCellSize,
    /// UsedAlpha, UsedOffset) are in the caller's units after Apply(); the length diagnostics of ExactResolveRounding and SeparatedRounding
    /// (MaxDrift, MaxLength, ...) stay in the frame. There is no frame with RepairF (a function on the caller's coordinates) or for a mesh that
    /// cannot be scaled exactly (a tiny extent far from the origin). The result is checked once more by NotCleanReason on the mesh in the caller's frame.
    ///
    /// Components far apart compared to their size (the far-part mode): the alpha wrap, whose alpha and offset are fractions of the diagonal of
    /// all triangles, is taken only if alpha + offset is at most 5 % of the largest component's diagonal (WrapTooCoarse otherwise, in
    /// WrapReason): a part below alpha is replaced by a blob of that size, which no check sees. Only with MinVolumeIoU > 0, and for at most 64
    /// connected components (a triangle soup is not a set of parts), whatever WrapRelativeAlpha is (a coarse alpha is refused in that mode). The
    /// check runs also for an input of 2 to 64 components whose diagonal of all triangles is more than 13 times its largest component's diagonal,
    /// where no triangle is below the degenerate area of all triangles (a scale disparity of about 13 to 1e5, #1813; a wrap that is too coarse is
    /// then refused, with the solidify result judged as always; a single component, or parts that lie close together, are not checked there);
    /// with a disparity above that (the lost-part mode) it runs for up to 64 components, one included. The diagonals are those of axis-aligned
    /// boxes, which change under a rotation by up to a factor of sqrt(3): a decision near the ratio 13 can depend on the frame.
    ///
    /// Parts the solidify or the wrap does not keep (#1882): the solidify grid is sized from the box of all triangles too, so where parts lie far apart a cell can be as
    /// large as a small part, which the solidify replaces by a blob or a speck (within about a cell of it: the lost-part checks see nothing). With MinVolumeIoU &gt; 0
    /// the solidify result is compared with the separable parts of its input (MeshRobustRepairSolidifyGuard; up to 4096 components): a part whose diagonal spans
    /// fewer than 16 coarse cells is not kept if a component of the result has surface at it and at another part (by the nearest input triangle, not the boxes), or
    /// if its volume in the result differs from its own by more than 25 % (plus, for an open part, how far the closure of its openings can move it). Then SolidifyReason
    /// starts with SolidifyTooCoarse and the wrap runs; if it is not taken, Apply() is false with that reason and the solidify result in Mesh. The wrap is judged
    /// the same way with alpha for the cell (WrapPartNotKept: the solidify result is judged instead), also above 64 components and below the ratio 13.
    ///
    /// Per-cluster repair (#1930): where the input as a whole is not repaired (Apply() would be false: eg the solidify of parts far apart fails and
    /// its wrap is refused as WrapTooCoarse or WrapPartNotKept), and it splits into 2 to 64 clusters of separable parts (components whose
    /// axis-aligned boxes, padded by 1e-3 of their own diagonals, meet: a rotation can merge or split clusters near that padding), each cluster is
    /// repaired on its own by the same stages, settings and checks (the solidify grid and the wrap's alpha then relative to the cluster), in the
    /// working frame of the whole input (a power of two from the frame Apply() picks for the cluster alone, which by the frame's design gives the
    /// same result up to that scale), and the results are joined. The outcome of the whole stays (ClusterStop says why) if a cluster is not
    /// repaired, if a cluster's result reaches the box of another cluster's input or result (the union would overlap), if it has triangles
    /// degenerate by the diagonal of the whole input (the union would not be clean), if the union is not clean by NotCleanReason, or if the
    /// predicted work (SolidifyResolution^2 times area / diagonal^2 per cluster) is above a cap (MaxClusterWork: not tried), or if the work counted
    /// after a cluster (its solidify's octree nodes and its result's triangles, deterministic) is above MaxClusterCountedWork, a bound on counted
    /// work, not on time (the wrap of a cluster stops early once its result must be above what is left of the bound); the attempt stops at the first such cluster. See
    /// ClusterCount, Clusters and ClusterStop; an input repaired as a whole is not changed.
    ///
    /// Clean parts (PassThroughCleanParts, on by default): a closed component that is clean on its own and whose box meets no other component's box is passed through
    /// untouched, and only the other components go through the stages (design note, option B, stage 0); see PassThroughCleanParts. An input that is clean as a
    /// whole (NotCleanReason empty; any number of parts, their boxes may meet, eg a cavity) is returned as it is (ResultPath PassThrough), unless ConfigureRepair
    /// is set (a configured tolerance asks for a change of a clean mesh; clean parts beside a broken one still pass through).
    ///
    /// Supported input range (docs/internal/QA.md 2.5a): every nonzero coordinate has a magnitude in [2^-200, 2^400], no subnormal coordinates, and the extent of the input is
    /// at least 2^-40 of the largest magnitude. Parts that lie far apart
    /// compared to their size are handled up to the limits of ScaleDisparity (Apply() false beyond, the mesh is kept);
    /// the extent of the whole input is below about 1e154 (ScaleNotFinite). Outside the coordinate range the result is not guaranteed.
    /// </summary>
    public partial class MeshRobustRepair
    {
        /// <summary> input mesh; after a successful Apply() the repaired (or solidified) result </summary>
        public DMesh3 Mesh;
        /// <summary> cells along the bounding box diagonal for the solidify fallback </summary>
        public int SolidifyResolution = 128;
        /// <summary>
        /// if true, self-intersections make the repair result unclean (triggers the solidify fallback). If false, the
        /// exact stage does not check its results for them either: the sliver cleanup after the resolve can leave some
        /// </summary>
        public bool CheckSelfIntersections = true;
        /// <summary> minimum volume IoU of the repaired mesh with the input's winding number solid (0 = no volume checks, also not CheckLostComponents nor the lost part checks) </summary>
        public double MinVolumeIoU = 0.99;
        /// <summary>
        /// Opt-in (false, the default; #2919): the volume checks of the whole input judge the result against the input itself (its oriented copy; which stage's mesh is the reference after a sheet capping is not pinned by a test), not against
        /// the library's reading of it (welded within a hundredth of the shortest edge, then with the nonzero union of nested shells). The
        /// reading drops duplicate and collapsing triangles and merges redundant shells, which the check then counts as lost space when the
        /// exact result keeps the input's surface. Only with MinVolumeIoU &gt; 0.
        /// </summary>
        public bool RawInputReference = false;
        /// <summary>
        /// On by default (#2429): where every exact result was refused only for its volume against the library's reading of the input (welded and
        /// re-oriented, see RawInputReference), the first of them that agrees with the input as given is accepted before the solidify and the wrap: it passes the
        /// same checks (MinVolumeIoU and CheckLostComponents) against the reference of RawInputReference, lacks no part that is inside out there, and
        /// keeps every connected part and every cavity of the reading (a wide open part whose winding number decides nothing, below 3/4 everywhere, is not judged). A result the reading accepts is found first and stays the same. RepairVolumeIoU is then the
        /// IoU with the input as given; ResultVolumeIoU stays the one with the reading, so a low value there marks such a result. false: only the
        /// reading counts. Without effect with RawInputReference or MinVolumeIoU &lt;= 0.
        /// </summary>
        public bool AcceptInputAsGiven = true;
        /// <summary>
        /// Off by default (#3248): the volume of an open input depends on how its holes are closed, so the volume check can refuse the right exact result, and the solidify that
        /// follows loses walls thinner than its cells. With true the refused exact results are compared with the result of the solidify or the wrap, and the one that lacks least of the input
        /// replaces it if it lacks at most 1 %, or at most half as much, has no more new surface (caps of holes) and keeps the walls inside that the other keeps. Never one that lacks a
        /// separate part or fills a hollow space, also not one whose wall has holes, where the other result has none; a hollow space behind a badly damaged wall thinner than about two cells of the grid can still be filled, and ResultLosses then has OpenSpaceFilled if it is large.
        /// An opening can also be closed in the wrong place (a sheet across half of a slot, a block through an open frame) without that mark: seen in 2 of 33 real models whose result changed, so look at the result where
        /// ExactKeptOnLoss is true. ExactKeptOnLoss says that it happened; what the result still lacks is in LostSurfaceShare and ResultLosses. false: the result of the
        /// solidify or the wrap stays. Without effect with AcceptInputAsGiven false, RawInputReference or MinVolumeIoU &lt;= 0.
        /// </summary>
        public bool KeepExactOnLoss;
        /// <summary> the result is an exact one that the volume check had refused, as it lacks less of the input than that of the solidify or the wrap (KeepExactOnLoss); for a union of clusters: that of one of them </summary>
        public bool ExactKeptOnLoss { get; private set; }
        /// <summary> the result agrees with the input as given only, not with the library's reading of it (AcceptInputAsGiven); for a union of clusters: that of one of them does </summary>
        public bool AcceptedAsGiven { get; private set; }
        /// <summary>
        /// Opt-in (false, the default; #3248), for open inputs and parts that cross themselves: where every exact attempt was refused, the exact resolve is tried
        /// once more before the solidify and the wrap, with two other rules.
        /// The nonzero winding rule: a part that crosses itself, eg an open strip twisted like a figure eight and closed by its hole fill, encloses one
        /// region the right way round (winding number 1) and another inside out (-1). The attempts before keep the first only; here both are solid. Each connected
        /// part is read on its own: the wall of a cavity counts against the solid, so a cavity stays empty, also where it overlaps another or leaves the body.
        /// The volume check counts only where the input decides: a point is solid with a generalized winding number (by the same rule) of at least 3/4 and empty with
        /// at most 1/4. In between, near the holes of an open input, the input does not say where its solid ends, and the hole fill does. MinVolumeIoU bounds
        /// the rest, no connected part may be lost and no cavity filled, and at most 3 % of the solid at the threshold 1/2 is missing: a hole fill may bulge out of a hole, but one that caves in cuts real space away.
        /// It is also tried where an attempt before was accepted but lacks more than 0.1 % of the input's surface on the outside (the volume check judges by the
        /// same reading of the input that dropped it, so it does not see that), and replaces that result only if it lacks at most half as much. Any other result of
        /// the attempts before is unchanged. RepairVolumeIoU is then the IoU of this check; ResultVolumeIoU counts all points and positive winding numbers only,
        /// so it can be low. With RawInputReference the check reads the input as given, as the others do. Without effect without ExactResolve or with MinVolumeIoU &lt;= 0.
        /// </summary>
        public bool ResolveOpenInputs = false;
        /// <summary>
        /// On by default (#3413; owner 2026-12-24), for exact results that are already marked as lacking outside surface of a solid (Losses.OuterSurface; so without effect
        /// with MarkLostSurface = false), eg half a body with an inside-out part joined to it: the repair runs once more, with the exact resolve by the nonzero rule in the place of the accepted one, and that
        /// result is taken if it passes the same checks and lacks at most half as much. Every other result stays bit for bit, and costs no time. false: the marked result stays. ResolvedOpenInput says that it was taken. Without
        /// effect with ResolveOpenInputs, which includes it, without ExactResolve or with MinVolumeIoU &lt;= 0.
        /// </summary>
        public bool ResolveLostParts = true;
        /// <summary> the result is the exact resolve of ResolveOpenInputs or ResolveLostParts; for a union of clusters: that of one of them is </summary>
        public bool ResolvedOpenInput { get; private set; }
        /// <summary>
        /// also a result that lost a connected component of the input (MeshRepairMetrics.LostComponents: a part too small
        /// for the volume IoU, eg a screw of an assembly) is treated like one whose volume differs ("parts of the input lost").
        /// Only with MinVolumeIoU &gt; 0 (0 turns off both). Off by default: on the 430 Thingi10K meshes of
        /// benchmarks/MeshRepairBenchmark it found no lost part, but rejected 3 repairs whose nested closed parts were
        /// oriented differently from the reference (a part inside another taken for a cavity: the ambiguity that ComponentsFlippedByNesting and ResultReason NestingAmbiguous report, #1566), and the fallbacks from
        /// the open input were worse (one mesh fewer repaired). For inputs with separate small parts (assemblies). The fallbacks after such a rejection (solidify, wrap) are not
        /// checked for it: their ResultReason can be "" although they lost the same part (unless it is a separable part, which the final
        /// lost-part check of Apply() reports), see FallbackReason and UsedInput.
        /// </summary>
        public bool CheckLostComponents = false;
        /// <summary> configures the first stage (eg tolerances) </summary>
        public Action<MeshAutoRepair> ConfigureRepair = null;
        /// <summary> replaces the first stage (input -> repaired mesh); null = MeshAutoRepair </summary>
        public Func<DMesh3, DMesh3> RepairF = null;
        /// <summary> return true to cancel (checked after the repair stage, during solidify, the alpha wrap and its simplification) </summary>
        public Func<bool> CancelF = () => { return false; };
        /// <summary>
        /// before solidifying: resolve the self-intersections exactly (the solid where the winding number is
        /// positive, ExactMeshBoolean.Resolve); used if the result is clean and its volume agrees with the input.
        /// Only for meshes that are closed in the winding number sense (exact winding numbers).
        /// </summary>
        public bool ExactResolve = true;
        /// <summary>
        /// exact resolve: repair the self-intersections and degenerate slivers that rounding the new vertices to double
        /// leaves, by local edits checked exactly (ExactMeshBoolean.SafeRounding; after SeparateTouchingVertices again
        /// with MeshRoundingRepair). Without it, the cleanup collapses slivers and the resolve is repeated.
        /// </summary>
        public bool SafeRounding = true;
        /// <summary>
        /// the settings of SafeRounding, passed to the exact resolve (ExactMeshBoolean.RoundingMaxDisplacement,
        /// RoundingUlpFactor, RoundingAbsoluteTolerance) and to the repair after SeparateTouchingVertices
        /// (MeshRoundingRepair.MaxDisplacement, UlpFactor, AbsoluteTolerance); see MeshRoundingRepair
        /// </summary>
        public double RoundingMaxDisplacement = 1e-5, RoundingUlpFactor = 256, RoundingAbsoluteTolerance = 0;
        /// <summary>
        /// SafeRounding's effort budget, passed to the exact resolve (ExactMeshBoolean.RoundingMaxPairTests) and to the
        /// repair after SeparateTouchingVertices (MeshRoundingRepair.MaxPairTests). Default 5M; both grow it with the initial
        /// defects (RoundingPairTestsDefectScale, RoundingPairTestsMaxGrowth; by up to 4 times at their defaults; and per part of the mesh that holds defects, MeshRoundingRepair.PairTestsMaxParts, #2763)
        /// </summary>
        public long RoundingMaxPairTests = 5000000;
        /// <summary> SafeRounding's growth of the budget with the defects (MeshRoundingRepair.PairTestsDefectScale), passed to the exact resolve and to the repair after SeparateTouchingVertices </summary>
        public double RoundingPairTestsDefectScale = 20000;
        /// <summary> its ceiling, as a factor of RoundingMaxPairTests (MeshRoundingRepair.PairTestsMaxGrowth) </summary>
        public double RoundingPairTestsMaxGrowth = 4;
        /// <summary>
        /// ExactMeshBoolean.StrictRounding for the exact resolve (and the relative bound only for the repair after
        /// SeparateTouchingVertices): a resolve whose rounding is not clean within the relative bound fails
        /// (ExactResolveReason starts with "rounding not clean (StrictRounding)"), and the repair goes on with its other
        /// stages. The repair after the separation does not fail on its own: what it leaves is handled as before (another
        /// round, or the stage's reason). No effect without SafeRounding. Off by default
        /// </summary>
        public bool StrictRounding = false;
        /// <summary>
        /// the repairs of the last exact resolve round: the resolve's SafeRounding (ExactMeshBoolean.Rounding) and the one
        /// after SeparateTouchingVertices; null if not run (diagnostics). Reset by Apply; a later stage that returns before
        /// its rounds keeps those of an earlier one
        /// </summary>
        public MeshRoundingRepair ExactResolveRounding, SeparatedRounding;
        /// <summary> rounding the new vertices to double can create tiny self-intersections: resolve again, up to this often </summary>
        public int ExactResolveRounds = 4;
        /// <summary>
        /// the exact resolve is not tried for meshes with more self-intersecting triangle pairs than this (its time
        /// grows with them; a heavily overlapping mesh is solidified instead); 0 = no limit
        /// </summary>
        public int ExactResolveMaxPairs = 200000;
        /// <summary>
        /// a mesh with more self-intersecting pairs than ExactResolveMaxPairs gets the exact resolve after all if its arrangement has
        /// at most this many pieces and it has at most this many such pairs: the time of the resolve grows with the pieces (about 8 to
        /// 25 us each on 4 cores), and the same number of pairs can give a hundred times as many of them in one mesh as in another. The
        /// pieces are known before most of that time is spent. 0 = not tried above ExactResolveMaxPairs. MeshRobustRepairCompletion does not
        /// use it: its own resolve keeps to the limit of the pairs
        /// </summary>
        public long ExactResolveMaxPieces = 0;
        /// <summary> last resort: alpha wrap the mesh if the solidify fails or its result is not clean </summary>
        public bool AlphaWrapFallback = true;
        /// <summary> alpha wrap fallback: alpha = bounding box diagonal / WrapRelativeAlpha </summary>
        public double WrapRelativeAlpha = 300;
        /// <summary> alpha wrap fallback: offset = bounding box diagonal / WrapRelativeOffset </summary>
        public double WrapRelativeOffset = 3000;
        /// <summary>
        /// opt-in (default false): when the final lost-part check refuses an alpha wrap result (LostFarPart: a part of the input is covered by less than half
        /// of its solid; holes wider than alpha let the wrap into it, #3019), the alpha wrap stage runs again with alpha and offset multiplied by 2 and, if that is refused too,
        /// by 4 (powers of two: scale invariant); the first retry that passes the check is the result. The stages before the wrap (repair, exact resolve, solidify and their checks) do not depend on alpha and are not run again: the retry holds the first attempt's outputs of them (Solidify, FallbackReason, SolidifyReason, ...), #3104. A wrap that passes at the default alpha is untouched, bit for bit.
        /// Each retry runs on a copy of the instance, which holds the first attempt's outputs of the stages before the wrap: if none passes, or the run is cancelled, this instance is exactly as without the option (the work of the failed retries is added to counted_work). WrapAlphaEscalation reports the factor used. A retried result is coarser than the default (offset and alpha x2 or x4), see ALPHA_WRAP_LOST_PART_RETRY.md
        /// </summary>
        public bool WrapLostPartRetry = false;
        /// <summary> the factor on alpha and offset of the retry that gave the result (WrapLostPartRetry): 1 if the default alpha was used or no retry passed </summary>
        public int WrapAlphaEscalation { get; private set; } = 1;
        /// <summary>
        /// opt-in (default false): refuse an alpha wrap that leaves out more than 5 % of the input's solid (WrapMissingVolume, #3494). A wrap encloses its input, so a point inside the input and outside the wrap
        /// is lost volume: the ball passed openings wider than alpha and wrapped both sides of the surface. ThinShellWrap sees that only where the whole wrap is a shell; a solid part beside it hides it. A refused wrap is tried
        /// again with alpha and offset x2, then x4 (as in WrapLostPartRetry; WrapAlphaEscalation reports the factor); if none passes, Apply() is false and the wrap, not simplified, stays in Mesh. A wrap that passes is untouched, bit for bit.
        /// WrapMissingVolumeShare is the measured share. See MeshRobustRepairWrapVolume for what counts as inside. With the option off such a wrap is a success with the mark Losses.EnclosedSpace
        /// </summary>
        public bool RefuseWrapMissingVolume = false;
        /// <summary>
        /// the share (0 to 1; sampled) of the input's solid that the alpha wrap of the result leaves out; what the input's surface encloses counts as solid. Above 5 %, ResultLosses has EnclosedSpace, except for a wrap of the file as given (InputWrapReason) or where only the sheets of a file that is mostly surface without a solid (ThickenedSurfaceShare above 50 %) enclose what is missing. NaN if not measured (MarkLostSurface and
        /// RefuseWrapMissingVolume off, no wrap, a false Apply() for another reason, cancelled) or if the input encloses nothing: such a wrap is neither marked nor refused
        /// </summary>
        public double WrapMissingVolumeShare { get; private set; } = double.NaN;
        // the factor on alpha and offset in effect for the wrap of the current attempt (1, 2 or 4)
        int wrapAlphaScale = 1;
        /// <summary>
        /// alpha wrap fallback for a small input: below this many triangles the wrap does not go finer than the input's own feature size,
        /// alpha = max(bounding box diagonal / WrapRelativeAlpha, median edge length / SmallInputWrapEdgeDivisor), with the offset in the
        /// same ratio to alpha as without it (WrapRelativeAlpha / WrapRelativeOffset). The wrap size depends on diagonal / alpha only, so
        /// a few triangles with the default alpha took seconds for about 200 000 wrap triangles (#636). The wrap still encloses the
        /// input at the offset it reports (UsedOffset). 0 turns it off; an input of this many triangles or more is wrapped as before, and so is one with far parts (the wrap is judged against the largest component then: WrapTooCoarse).
        /// A coarser wrap than before for such an input: alpha up to a quarter of its edge length, a small feature next to larger ones can be wrapped over.
        /// </summary>
        public int SmallInputWrapTriangles = 64;
        /// <summary> the divisor of the median edge length for the alpha of a small input (see <see cref="SmallInputWrapTriangles"/>) </summary>
        public double SmallInputWrapEdgeDivisor = 4;
        /// <summary>
        /// alpha wrap fallback: the raw-size budget of the wrap (MeshAlphaWrap.MaxEstimatedTriangles; 0 = off, the default): above this
        /// estimated size the wrap's alpha and offset are coarsened before the refinement, and AlphaWrapCoarsening reports the factor.
        /// The wrap's size, and the time of the wrap and its simplification, go with the input's surface area / alpha^2, not with its
        /// triangle count (issue #694: 260 triangles of a flattened sphere wrapped to 211,614 triangles, about 6 s per Apply).
        /// </summary>
        public int WrapMaxEstimatedTriangles = 0;
        /// <summary> alpha wrap fallback: the limit of the coarsening that WrapMaxEstimatedTriangles applies (MeshAlphaWrap.MaxAlphaCoarsening; 0 = no limit, the default) </summary>
        public double WrapMaxAlphaCoarsening = 0;
        /// <summary> alpha wrap fallback: correct the budget with the real count of the first wrap (MeshAlphaWrap.TwoPassBudget; false = off, the default; needs WrapMaxEstimatedTriangles) </summary>
        public bool WrapTwoPassBudget = false;
        /// <summary> alpha wrap fallback: do not enter a space through a gap of the input narrower than the alpha ball (MeshAlphaWrap.GuardNarrowPassages; default true, false: the wraps of before) </summary>
        public bool WrapGuardNarrowPassages = true;
        /// <summary> threads of the alpha wrap's carving and sharp-feature pass (MeshAlphaWrap.MaxThreads: 0 = all cores, 1 = one thread); the result is the same for every value </summary>
        public int WrapMaxThreads = 0;
        /// <summary>
        /// alpha wrap fallback: simplify the wrap (it has many small triangles, about alpha in size, also on flat
        /// regions). Collapses create no self-intersections (Reducer.PreventSelfIntersections, exact, also if
        /// CheckSelfIntersections is false); the result is kept only if it is clean and certified within half the
        /// wrap offset of the unsimplified wrap (one-sided Hausdorff upper bound), so it stays about half an offset
        /// outside the input (vertices at least about 0.35 offset, measured on 20 Thingi10K meshes); otherwise the unsimplified
        /// wrap is (AlphaWrapSimplified false). The wrap encloses the input strictly, and so does the simplification: a collapse
        /// whose new triangles touch or cross a triangle of the input (exact tests, Reducer.KeepClearOf) is skipped. Before
        /// 2026-11-09 only the distance to the wrap was certified, and 247 of 692,674 triangles (all 20 meshes) cut a convex
        /// crease of the input, by at most 0.07 offset.
        /// </summary>
        public bool SimplifyAlphaWrap = true;
        /// <summary>
        /// alpha wrap fallback, opt-in (0 = off, the default; the result is then bit for bit the one without this option): reduce the
        /// simplified wrap further, until it has at most this many triangles or no collapse is left that keeps the guarantees.
        /// The reduction continues from the simplified wrap with Reducer.MaxDeviation measured from the unsimplified wrap (a
        /// certified bound on every collapse, not only on the result) and the same exact checks as the simplification (no
        /// self-intersection, no contact with the input), so the result is closed, 2-manifold, encloses the input without touching
        /// it, and is certified within WrapTargetMaxDistance offsets of the unsimplified wrap (with the default 0.5 the certificate of
        /// the simplification itself). The target is an upper bound: a wrap that is simplified below it is not refined. Needs
        /// SimplifyAlphaWrap. If the target is out of reach, AlphaWrapTargetLimit says why and AlphaWrapTargetReached is the count
        /// reached. The raw wrap is not coarsened for the target (that fills cavities, see WrapMaxEstimatedTriangles, and
        /// can be combined with it). Takes precedence over WrapTargetFactor. Costs time: one serial Reducer with a certified deviation per
        /// collapse, measured against the unsimplified wrap (benchmarks/MeshRepairBenchmark README, "Alpha wrap triangle target"),
        /// so it grows with the wrap's size: 17 to 29 s more on a 210,000-triangle wrap.
        /// </summary>
        public int WrapTargetTriangles = 0;
        /// <summary>
        /// alpha wrap fallback, opt-in (0 = off, the default): WrapTargetTriangles as a factor of the triangle count of the
        /// input of Apply() (1 = about the input's size), used if WrapTargetTriangles is 0
        /// </summary>
        public double WrapTargetFactor = 0;
        /// <summary>
        /// alpha wrap fallback: the distance, in offsets of the wrap, within which the reduction to the target is certified of the
        /// unsimplified wrap (default 0.5, the simplification's own bound; a smaller value counts as 0.5). A larger one reaches
        /// smaller counts and keeps the result farther from the input: at most (distance + 1) offsets plus the wrap's own
        /// distance to the input at the vertices; the input is never touched
        /// </summary>
        public double WrapTargetMaxDistance = 0.5;
        /// <summary>
        /// alpha wrap fallback: after the simplification, improve the triangle quality (before the simplification's
        /// quality guard of Alpha Wrap 2.0, the simplified wrap kept slivers down to about 1.7 degrees): edge flips and tangential vertex moves around triangles with a minimum
        /// angle below 30 degrees, each kept only if every changed triangle stays within half the wrap offset of the
        /// unsimplified wrap (TriangleDeviationBounds.IsWithin) and, like the simplification, creates no
        /// self-intersection (exact). Every changed triangle is certified within the distance when it is made, the
        /// others keep the simplification's certificate, so the improved mesh is within half the offset by
        /// construction; it is kept only if it is clean, otherwise the simplified one (AlphaWrapQualityImproved false).
        /// The default settings (DefaultWrapQuality) also split caps above 160 degrees (at most 5 % more triangles),
        /// flip caps above 150 degrees, and keep the normals as close to the unsimplified wrap's (0.1 degree slack per
        /// operation). The smallest angle of the mesh does not drop; the largest is not bounded globally (flips and
        /// moves may raise it locally).
        /// Off by default (owner decision 2026-11-08, Alpha Wrap 2.0; on by default from #292 until then): since the
        /// simplification no longer creates caps (its quality guard), the pass adds little (the 1 %-worst angle about
        /// 0.15 degrees, no triangle below 0.5 or above 170 degrees either way) at about 30 % of the pipeline's time
        /// (benchmarks/MeshRepairBenchmark README, "Alpha wrap quality pass"). true runs it as before.
        /// </summary>
        public bool AlphaWrapQualityPass = false;
        /// <summary>
        /// alpha wrap fallback: before the simplification, recover the input's sharp edges on the raw wrap (AlphaWrapFeaturePass:
        /// vertices onto the offset surface's planes, vertices and split points onto its creases near the input's sharp edges,
        /// edges flipped along them). Every operation is checked exactly: no self-intersection, no contact with the input, no
        /// input triangle in the region it sweeps, vertices at least 0.9 offset from the input, angle floors; so the wrap's
        /// guarantees are kept. Off by default (opt-in, Alpha Wrap 3.0 lever 6; the default is decided on the 800 mesh run).
        /// On the 20 T1 meshes of the sharp-feature study: edge F 0.61 -> 0.88, crease normal error 14.7 -> 4.6 degrees,
        /// 0.72x the triangles, the pipeline 3.8 -> 5.1 s (median; the pass itself 0.8 s; benchmarks/SharpFeatureProbe, variant KR).
        /// </summary>
        public bool AlphaWrapSharpFeatures = false;
        /// <summary>
        /// with AlphaWrapSharpFeatures: take the input's creases from its unoriented varifold (a measure on position x plane, no
        /// connectivity) instead of the dihedral angles of its edges. For unwelded, duplicated, flipped or T-junctioned triangle
        /// soups, where an edge has one triangle and the dihedral finds no crease at all (so the pass did nothing). The same
        /// checks and guarantees; the cost is a measure of the input at 1.75 alpha spacing, built once (about 0.2-0.5 s at
        /// 100k-triangle CAD soups, docs/internal/design/VARIFOLD_CREASE_INPUT.md). Off by default.
        /// </summary>
        public bool AlphaWrapSharpFeaturesOnSoups = false;
        /// <summary> alpha wrap fallback: true if AlphaWrapSharpFeatures ran and changed the raw wrap </summary>
        public bool AlphaWrapSharpFeaturesApplied;
        /// <summary> (benchmarks, tests) sets the switches of the sharp-feature pass (AlphaWrapSharpFeatures) </summary>
        internal Action<AlphaWrapFeaturePass> ConfigureWrapFeatures;
        /// <summary> (benchmarks, tests) sets the variant switches of the quality pass (AlphaWrapQualityPass) </summary>
        internal Action<AlphaWrapQualityPass> ConfigureWrapQuality;

        /// <summary>
        /// reject an exact resolve result whose genus differs from the mesh it resolved (TopologyChanged): the
        /// fallbacks (solidify, alpha wrap) run instead. Off by default: a union can change the genus legitimately
        /// (overlapping parts that form a ring), and in Thingi10K 357788 the extra handles are tunnels the exact
        /// union of a crumpled, self-overlapping region really has.
        /// </summary>
        public bool RejectTopologyChange = false;

        // outputs
        /// <summary>
        /// exact stage: true if the genus of its result (GenusAfter) differs from the genus of the mesh it resolved
        /// (GenusBefore, the repair result or the input) while the number of components stays the same: handles a
        /// component gained or lost by resolving its own self-intersections (eg tunnels between self-overlapping
        /// layers, Thingi10K 357788). A union of several parts changes the components, and so the genus, by
        /// construction (on Thingi10K 76 of 175 exact results): not flagged. Only judged when the resolved mesh is
        /// closed and has no bowtie vertices (genus defined); otherwise false and both genera NaN. Reported, not a
        /// defect: the result is clean. Valid together with UsedExactResolve: false and NaN when the result is not
        /// the exact resolve (a resolve rejected by RejectTopologyChange is reported in ExactResolveReason only).
        /// </summary>
        public bool TopologyChanged;
        /// <summary> exact stage: total genus (MeshTopologySummary) of the mesh it resolved and of its result; NaN if not judged </summary>
        public double GenusBefore = double.NaN, GenusAfter = double.NaN;
        /// <summary> true if the result was produced by the solidify fallback (remeshed), false if it is the repair result </summary>
        public bool UsedSolidify;
        /// <summary>
        /// true if the fallbacks (exact resolve, solidify, alpha wrap) started from the input instead of the repair
        /// result, because the repair result's solid differs from the input's (or it is empty). The exact resolve
        /// tries the repair result first even then (its result must agree with the input's volume): false if that
        /// was used
        /// </summary>
        public bool UsedInput;
        /// <summary> why the repair result was not used ("" if it was) </summary>
        public string FallbackReason = "";
        /// <summary>
        /// volume IoU with the input (NaN if the input has no solid or not checked) of the repair result, or of the
        /// exact resolve if that is used; an estimate from as many samples as the check needed
        /// (MeshRepairMetrics.VolumeIoUAtLeast). Where the input's oriented copy encloses nothing although it has closed parts that no open body
        /// encloses (#1932), it is 1 - the share of their solid that the result lacks (extra volume is not judged: not an IoU)
        /// </summary>
        public double RepairVolumeIoU = double.NaN;
        /// <summary>
        /// Diagnostic, additive (changes no other output): measure ResultVolumeIoU after a successful Apply(). Off by default;
        /// see ResultVolumeIoU for what it costs.
        /// </summary>
        public bool MeasureResultVolumeIoU = false;
        /// <summary>
        /// Diagnostic (MeasureResultVolumeIoU): the volume IoU of the FINAL result in Mesh against the input as given to Apply() (with the caps of curved open sheets that cross a solid, #2011, as the volume checks read it),
        /// whichever stage produced it (pass-through, repair, exact resolve, solidify, alpha wrap): the same reference (the input's
        /// winding number solid, inside-out parts oriented as the metrics do), the same sampling and the same estimate as the volume
        /// checks (an estimate from as many samples as the check needs: it stops early where the interval lies clearly on one side of MinVolumeIoU, so
        /// a value far from it is good to a few hundredths only) (MeshRepairMetrics.VolumeIoUAtLeast at MinVolumeIoU, 0.99 if the checks are off), so it equals RepairVolumeIoU
        /// where the repair result is the final one. It is not a guard: Apply(), ResultReason and every other output are
        /// the same with or without it. NaN where it is not computed (off, Apply() false, a wrap that WrapInput took, the input encloses no volume: an
        /// open sheet has almost no reference solid; in the fallback of the volume check, #1932, it is 1 - the share of the input's closed parts that the result lacks, as RepairVolumeIoU, and a low value for an open or self-intersecting input may say more about
        /// the reference than about the result, compare it with MeshFidelityMetrics.OuterVolumeIoU, docs/internal/roadmap/alpha-wrap-and-repair.md).
        /// </summary>
        public double ResultVolumeIoU = double.NaN;
        /// <summary>
        /// Report, changes no result: with more than 0, a successful Apply() measures how much volume the final result lost and added, from this many random points (100000: about 0.001 of the
        /// solid; outputs MeasuredVolumeIoU, ResultVolumeMissing, ResultVolumeExtra). The figures of MeshRepairMetrics.VolumeIoU(input, result, ..., ResultVolumeSamples, 1) for the solid the repair
        /// reads, but with the search trees that the repair has built already: on large models a small part of the time of that call. Default 0: not measured
        /// </summary>
        public int ResultVolumeSamples = 0;
        /// <summary> output (ResultVolumeSamples): the volume common to input and result over the volume of both together, from all samples (ResultVolumeIoU stops as soon as it is clear). NaN, never 0 or 1: not measured, or the input encloses nothing, or no point met its solid; it says nothing about the result then </summary>
        public double MeasuredVolumeIoU { get; private set; } = double.NaN;
        /// <summary> output (ResultVolumeSamples): the share of the input's solid that the result lacks. 0: measured, no sample is lost. NaN: as MeasuredVolumeIoU; something may be lost then </summary>
        public double ResultVolumeMissing { get; private set; } = double.NaN;
        /// <summary> output (ResultVolumeSamples): the volume of the result outside the input's solid, relative to that solid. 0: measured, no sample was added. NaN: not measured, or not judged (see MeshRepairMetrics.VolumeIoU); something may have been added then </summary>
        public double ResultVolumeExtra { get; private set; } = double.NaN;
        bool measures_volume { get { return MeasureResultVolumeIoU || ResultVolumeSamples > 0; } }
        /// <summary>
        /// Report, additive (changes no result, status or other output): measure how much of the INPUT's surface the result does not represent
        /// (LostArea, LostAreaShare, LostTriangleIds, LostAreaMaxDistance). Off by default: then no extra pass, no copy of the input and no
        /// allocation for it. On, it copies the input and costs one nearest-triangle query per sample (a few samples per input triangle; about 40 % of
        /// the repair on a sphere of 99k triangles, 25 to 110 % on the other inputs, benchmarks/LostAreaBenchmark README). It reports and does not judge: an
        /// interior wall of a solid is lost by design, a damaged result reads the same. It is a LOWER bound of the lost area by the blind band of the
        /// tolerance (LostAreaTolerance): input surface closer than that to the result counts as present. Cancelling (CancelF) during the report makes
        /// Apply() false, as a cancel in any stage does; the result stays in Mesh and the report is NaN.
        /// </summary>
        public bool MeasureLostArea = false;
        /// <summary>
        /// MeasureLostArea: the distance in the caller's units beyond which an input sample counts as lost. 0 (default) = derived (UsedLostAreaTolerance),
        /// from what the stage that made the result may move the surface by. Anything that is not a finite number above 0 (negative, NaN, infinity) counts
        /// as 0, as the other settings of this class that make no sense fall back to their defaults. The derived value is a sum of the stage's term and
        /// the query's own error: the stage's term is the largest of (the blind band of the path, in units of the input's size)
        ///   Solidify: 2 grid cells, the coarsest cell the contour used (Solidify.UsedCellSize * RefineFactor; 2 / SolidifyResolution of the diagonal, 1.6 % at the
        ///   default 128; the dual contour's vertices are within a cell diagonal of the surface, and the unrefined cells are the coarse ones);
        ///   AlphaWrap: the larger of 2 and (1 + WrapTargetMaxDistance, at least 1.5) offsets with a target (WrapTargetTriangles), else 2 offsets (the wrap lies at
        ///   the offset from the input, its simplification within half an offset of the wrap, the reduction to a target within WrapTargetMaxDistance offsets; 0.067 %
        ///   of the diagonal at the default offset of 1/3000);
        /// and, for every path, the rounding bound of the exact resolve: the largest of RoundingMaxDisplacement times the diagonal of the largest component
        /// (1e-5), RoundingUlpFactor times the unit in the last place of the largest coordinate and RoundingAbsoluteTolerance (MeshRoundingRepair's bound of an
        /// edit; also the movement of the repair's cleanups where it is not configured otherwise: set LostAreaTolerance for a repair that moves more). The query's
        /// own error is added: 64 units in the last place of the largest coordinate. The distance is that of the sample to the nearest point the query returns
        /// (not the query's own distance, which is wrong by about 5e-9 times the size of a triangle on a point on it); what is left is the sample's rounding (3
        /// operations of at most 1 unit each), the nearest point's (a few units) and the difference; measured on spheres and sheared boxes with samples on the result,
        /// at most 2.5 units far from the origin (offset 1e3 to 1e7) and 14 units near it, so the term is 4.5 times the worst measured. A setting of the rounding
        /// (RoundingMaxDisplacement, RoundingUlpFactor, RoundingAbsoluteTolerance) that is not a finite number of at least 0 counts as 0 there, the other terms stand
        /// (the repair passes such a setting on: MeshRoundingRepair rejects every edit for a bound that is not finite); with nothing valid to derive it from the
        /// report is not measured (NaN), never 0 lost.
        /// All terms are exact powers of two times the input's lengths, so the tolerance scales exactly with a 2^k scaled input
        /// </summary>
        public double LostAreaTolerance = 0;
        /// <summary> MeasureLostArea: the tolerance the last Apply() used, in the caller's units (NaN if not measured) </summary>
        public double UsedLostAreaTolerance = double.NaN;
        /// <summary>
        /// MeasureLostArea: the estimated area of the input (as given to Apply()) that lies farther than UsedLostAreaTolerance from the result in Mesh, in the
        /// caller's units squared; both sides of a sheet count as the input has them (a triangle counts once, with its area). Sampled: every input triangle at
        /// the centroids of 1, 4, 9 or 16 equal sub-triangles (fewer for larger inputs, about 500000 samples in all; a triangle of more than the mean
        /// area gets more, up to 1024, in proportion to its area), so an area is resolved to its sub-triangles. A lower bound by the blind band of the
        /// tolerance (see LostAreaTolerance): a removed wall, fin or contact face within it of a kept surface reads 0. NaN if not measured (off, Apply()
        /// without a result, empty input).
        /// </summary>
        public double LostArea = double.NaN;
        /// <summary> MeasureLostArea: LostArea divided by the area of the input (NaN if not measured or the input has no area); 0 for a result that covers the whole input </summary>
        public double LostAreaShare = double.NaN;
        /// <summary>
        /// The number of closed components the exact resolve removed before the union as of numerically zero volume (#1983): closed
        /// components of its input whose mean thickness (2 |V| / A) is below one unit in the last place of their largest coordinate (the rule
        /// of #1067, which the rounding repair applies to the components of its result, here applied to the resolve's input, where it was
        /// bypassed: such a component is united with the rest before the rounding repair sees it), unless they come from a qualifying
        /// component of the input: a vertex of theirs is a vertex of a closed component of the welded input (whatever its volume) or of an
        /// open one whose volume, its boundary loops capped, is not numerically zero, and of no other component of the input. The typical case
        /// is an open sheet that the repair stage capped with a flat fill, exactly flat in one frame, a sub-ulp sliver in a rotated one, whose
        /// fate then depended on the frame; it goes also where it touches a closed component (the positions it shares are not exclusive). A
        /// real solid of the input stays, also one that the repair stage thinned below one ulp. An open input component whose capped mean
        /// thickness is below one ulp of its coordinates counts as a sheet by the same rule (eg a cube 2.6 ulps wide with one triangle
        /// missing). As in the rounding repair (#985), nothing is removed if every triangle of the resolve's input would go.
        /// Set where the result comes from the exact resolve (also the ScaleDisparity result it returns with Apply() false), 0 otherwise,
        /// eg where the repair stage's result is clean and no resolve runs. Apply(), ResultReason and NotCleanReason are unchanged by it;
        /// the area they covered, in the caller's units squared, is ThinComponentsArea (both sides counted)
        /// </summary>
        public int ThinComponentsRemoved;
        /// <summary> the area of the components ThinComponentsRemoved counts, in the caller's units squared (0 if none) </summary>
        public double ThinComponentsArea;
        /// <summary>
        /// MeasureLostArea: the part of LostArea that lies outside the result's solid (#1479): at the lost samples where the generalized winding number
        /// of the result is at most 1/2. Lost surface inside the solid (an interior wall, the contact face of touching parts, a part inside a part) is
        /// dropped by the definition of the solid's boundary; lost surface outside it is gone (the part of an open sheet through a solid that sticks out,
        /// the skin of a part the stages mis-oriented). A report like LostArea, no judgment, and not zero on every correct result: on the inputs of
        /// docs/research/ROBUST_REPAIR_AREA_LOSS_2026-11.md up to about 1.3 % of the input's area for assemblies whose interior walls were dropped by
        /// design (triangles that straddle the parts' intersection curves). For an empty result every lost sample is outside. In the caller's units
        /// squared; NaN if not measured. Costs one winding number query per lost sample on top of LostArea.
        /// </summary>
        public double LostOutsideArea = double.NaN;
        /// <summary> MeasureLostArea: LostOutsideArea divided by the area of the input (NaN if not measured or the input has no area) </summary>
        public double LostOutsideShare = double.NaN;
        /// <summary>
        /// MeasureLostArea: the triangle ids (of the input as given to Apply()) with area and more than half of their samples lost, in increasing order;
        /// empty if not measured. To locate the loss: the input is the caller's, so it can be kept by copying it before Apply() (the mesh is modified in place)
        /// </summary>
        public List<int> LostTriangleIds = new List<int>();
        /// <summary>
        /// MeasureLostArea: the largest distance of any sample of the input to the result (also if it is within the tolerance), in the caller's units;
        /// NaN if not measured, PositiveInfinity for an empty result
        /// </summary>
        public double LostAreaMaxDistance = double.NaN;
        /// <summary>
        /// Mark (#3248), on by default, additive: changes no result, status, reason or other output. Sets a flag in ResultLosses (OuterSurface, OpenSurface) where more than
        /// LostSurfaceMarkShare of the input's area lies outside the result's solid and farther from the result than LostSurfaceMarkTolerance times the diagonal of
        /// the input's largest part (components whose boxes meet, so that empty space between parts does not hide a lost wall). The measure of LostOutsideShare, but with one tolerance for every path: the derived tolerance of MeasureLostArea is 2 grid cells after a
        /// Solidify (1.6 % of the diagonal), so a wall thinner than that which the grid lost reads as present there. Independent of MeasureLostArea and its outputs.
        /// It says that surface is gone, not what is right, and does not make Apply() false. An open sheet or a fin that a
        /// solid cannot keep has a flag of its own, Losses.OpenSurface. It does not see a loss below LostSurfaceMarkShare, a filled hollow, nor added volume. Costs a
        /// copy of the input and a report of its own, for the input's triangles that are not in the result unchanged.
        /// Cancelling (CancelF) during it ends the mark only: Apply() keeps its value, LostSurfaceShare is NaN
        /// </summary>
        public bool MarkLostSurface = true;
        /// <summary> MarkLostSurface: the distance beyond which surface counts as lost, relative to the diagonal of the input's largest part (components whose boxes meet) </summary>
        public const double LostSurfaceMarkTolerance = 1e-3;
        /// <summary> MarkLostSurface: the share of the input's area above which ResultLosses has OuterSurface </summary>
        public const double LostSurfaceMarkShare = 0.01;
        /// <summary> what the result in Mesh is known to have lost of the input (ResultLosses). A flag can be set after an Apply() that is true and after one that is false </summary>
        [Flags]
        public enum Losses
        {
            /// <summary> nothing known: also where nothing was measured (LostSurfaceShare is NaN then) </summary>
            None = 0,
            // (1 and 2 are reserved for filled hollow spaces, #3248)
            /// <summary>
            /// surface of a solid is gone on the outside of the result, eg a thin wall (only with MarkLostSurface; its share is LostSurfaceShare - LostOpenSurfaceShare)
            /// </summary>
            OuterSurface = 4,
            // (8 is reserved for an orientation that is not settled, #3248)
            /// <summary>
            /// surface is gone that bounded no solid of the input, eg an open sheet or a fin: no closed result can keep it as it is (only with MarkLostSurface; its
            /// share is LostOpenSurfaceShare). The input's winding number decides, so in a file with contradictory orientations a solid's surface can count here
            /// </summary>
            OpenSurface = 16,
            /// <summary>
            /// narrow space of the input is filled: more than LostSurfaceMarkShare of its surface had empty space beside it and lies inside the result's solid, eg the gap between two walls
            /// that an alpha wrap closes (only for a result that RepairLostSurface took; LostSurfaceShare does not include it)
            /// </summary>
            NarrowSpace = 32,
            /// <summary> a closed body of the input is gone (more than half of its solid) and could not be put back (BodiesLost), however small it is </summary>
            Body = 64,
            /// <summary>
            /// space that the input leaves open may be filled: more than OpenSpaceMarkShare of the result's solid lies where the input's winding number decides nothing (between -1/2 and 1/2), away from its surface, and the
            /// result of the solidify or the wrap was empty there. Usually an opening that the exact result closes in another way, sometimes a hollow space with a badly damaged wall (only with ExactKeptOnLoss)
            /// </summary>
            OpenSpaceFilled = 128,
            /// <summary>
            /// surfaces without thickness became thin plates. More than LostSurfaceMarkShare of the input's area, eg a flat sheet beside a solid, where the grid step or the alpha wrap made the result (with MarkLostSurface,
            /// ThickenedSurfaceShare); or the whole result is no repair but a solid around the surfaces of the file (with WrapInput; see InputWrapReason and UsedSurfaceThickness)
            /// </summary>
            ThickenedSurface = 256,
            /// <summary>
            /// space that the input's surface encloses is empty in the result: more than 5 % of the space that reads as solid lies outside the alpha wrap that made the result (with MarkLostSurface, WrapMissingVolumeShare). Either the wrap went
            /// in through openings wider than alpha and the solid is gone, or the space was air, eg in a lampshade or under a roof on walls, and the result is right: the file does not say which. RefuseWrapMissingVolume refuses such a wrap.
            /// On real files it was air each time (5 marks on 16 wraps), so read it as a question. Not set for a wrap of the file as given (InputWrapReason): that is a skin around the surfaces in any case.
            /// Where more than half of the input is surface without a solid (ThickenedSurfaceShare), eg a scanned terrain, its large sheets don't count: only what the other connected parts enclose is asked
            /// </summary>
            EnclosedSpace = 512
        }
        /// <summary> KeepExactOnLoss: the share of the result's solid above which ResultLosses has OpenSpaceFilled </summary>
        public const double OpenSpaceMarkShare = 0.1;
        /// <summary> the known losses of the result of the last Apply() </summary>
        public Losses ResultLosses { get; private set; }
        /// <summary> MarkLostSurface: the share of the input's area that is lost outside the result's solid, at the tolerance LostSurfaceMarkTolerance (NaN if not measured) </summary>
        public double LostSurfaceShare { get; private set; } = double.NaN;
        /// <summary> MarkLostSurface: the part of LostSurfaceShare that bounded no solid of the input, see Losses.OpenSurface (NaN if not measured) </summary>
        public double LostOpenSurfaceShare { get; private set; } = double.NaN;
        /// <summary>
        /// opt-in (default false): measure AddedSurfaceShare. Changes no result; costs one distance query per sample of the result's surface
        /// </summary>
        public bool MeasureAddedSurface = false;
        /// <summary> MeasureAddedSurface: surface of the result counts as added from this distance to the input's surface on, as a share of the diagonal of the input's bounding box </summary>
        public const double AddedSurfaceTolerance = 0.005;
        /// <summary>
        /// MeasureAddedSurface: the share (0 to 1) of the result's area that lies farther than AddedSurfaceTolerance from every triangle of the input, eg the lid over an opening that the repair
        /// closed. A closed solid needs such surface wherever the input is open, so the number describes the result and does not judge it. NaN if not measured, if there is no result, or if cancelled
        /// </summary>
        public double AddedSurfaceShare { get; private set; } = double.NaN;
        /// <summary>
        /// opt-in (default false): measure FilledSpaceShare. Changes no result; costs ray and distance queries on both surfaces, about 0.1 to 1.5 s on files of up to 50,000 triangles: little beside a grid or wrap, a good part of a quick repair
        /// </summary>
        public bool MeasureFilledSpace = false;
        /// <summary>
        /// MeasureFilledSpace: the share (0 to 1) of the input's area in front of which a large empty space, open to the outside, is solid in the result although its opening was no hole in the
        /// surface, eg an attic between beams that got a false floor. A hole closed from open edge to open edge does not count, nor do gaps narrower than 1.5 % of the diagonal and rooms that
        /// are closed all around. 0 for most results; from about 0.001 on it is worth a look at the result. NaN if not measured, if there is no result, or if cancelled
        /// </summary>
        public double FilledSpaceShare { get; private set; } = double.NaN;
        /// <summary> the stage that produced the result in Mesh (ResultPath) </summary>
        public enum ResultPaths
        {
            /// <summary> no stage produced a result: Apply() was not run, or stopped before the stages (empty input, ScaleNotFinite, OutsideRange, NoArea), or failed without a result. A false Apply() that leaves a result in Mesh (a lost part, ScaleDisparity) keeps the stage that made it </summary>
            None,
            /// <summary> every part of the input is clean and passed through untouched (PassThroughCleanParts), nothing was repaired </summary>
            PassThrough,
            /// <summary> the repair result (MeshAutoRepair, or RepairF); with PassedThroughTriangles &gt; 0 for the parts that were not passed through </summary>
            Repair,
            /// <summary> the exact resolve (UsedExactResolve) </summary>
            ExactResolve,
            /// <summary> the solidify fallback (UsedSolidify) </summary>
            Solidify,
            /// <summary> the alpha wrap fallback (UsedAlphaWrap) </summary>
            AlphaWrap
        }
        /// <summary>
        /// the stage that produced the result of the last Apply() (with passed through parts: the stage that produced the rest; they
        /// are in the result untouched, PassedThroughTriangles). Derived from UsedAlphaWrap, UsedSolidify and UsedExactResolve
        /// </summary>
        public ResultPaths ResultPath { get; private set; } = ResultPaths.None;
        /// <summary> the solidify fallback, if it ran (for its statistics); null otherwise </summary>
        public MeshWindingNumberSolidify Solidify;
        /// <summary>
        /// "" if the result in Mesh is clean (see class comment), otherwise why not (NotCleanReason or refusal reason).
        /// Every Apply() that returns true leaves ResultReason == "" and NotCleanReason(Mesh, CheckSelfIntersections) == "";
        /// an unclean solidify or alpha wrap result returns false with the defect reason here and the mesh kept in Mesh.
        /// </summary>
        public string ResultReason = "";
        /// <summary> a separable part of the input that a refused result does not reach (LostParts) </summary>
        public sealed class LostPart
        {
            /// <summary> its triangles (ids of the input) </summary>
            public List<int> TriangleIds { get; internal set; }
            /// <summary> it encloses nothing: an open sheet (also one stored in two layers), or a body with a gap. Corners at equal positions count as joined </summary>
            public bool Open { get; internal set; }
            /// <summary> it is the wall of a hollow space: closed, with solid of the input around it and none inside </summary>
            public bool Hollow { get; internal set; }
            /// <summary> its share of the input's area </summary>
            public double AreaShare { get; internal set; }
            /// <summary> its box, in the input's coordinates </summary>
            public AxisAlignedBox3d Bounds { get; internal set; }
        }
        /// <summary>
        /// The separate parts of the input that the result in Mesh does not reach (the test behind LostFarPart, LostFarOpenPart, LostSeparatePart and LostHollowSpace, #3499), so that the caller knows
        /// what to remove or to thicken. Only after a false Apply() that leaves a result in Mesh, in the order of their first triangles; else empty (see LostPartsSearched). Not every loss: a
        /// piece of fewer than 4 triangles, one closer to the result than a quarter of its own diagonal, and one whose box touches another component's box can be gone without being listed.
        /// How much surface is gone in all is LostSurfaceShare: a part named here is often the smaller loss
        /// </summary>
        public IReadOnlyList<LostPart> LostParts { get; private set; } = new LostPart[0];
        /// <summary> lost parts were looked for. false: after a success, a cancel or a refusal without a result, and for an input that has no separate parts to judge (one part, more than 4,096 components, MinVolumeIoU 0) </summary>
        public bool LostPartsSearched { get; private set; }
        /// <summary> why the solidify result was not used ("" if it was or did not run) </summary>
        public string SolidifyReason = "";
        /// <summary> true if the result is the alpha wrap (last resort) </summary>
        public bool UsedAlphaWrap;
        /// <summary>
        /// why the alpha wrap result was not accepted ("" if accepted or did not run): its Status and Error, a coarse/part-not-kept
        /// guard (then the solidify result is judged), or NotCleanReason if the wrap itself was not clean (then the wrap stays in
        /// Mesh with UsedAlphaWrap true, ResultReason = WrapReason, and Apply() returns false)
        /// </summary>
        public string WrapReason = "";
        /// <summary> the alpha wrap fallback, if it ran; null otherwise </summary>
        public MeshAlphaWrap AlphaWrap;
        /// <summary> alpha wrap fallback: triangles of the wrap before simplification (0 if not run) </summary>
        public int AlphaWrapTriangles;
        /// <summary>
        /// alpha wrap fallback: the factor by which WrapMaxEstimatedTriangles coarsened the wrap's alpha and offset (1: not coarsened, or
        /// the wrap did not run; can overflow to positive infinity even when AlphaWrap.UsedAlpha and AlphaWrap.UsedOffset are finite);
        /// AlphaWrap.EstimatedTriangles is the estimate it was judged on
        /// </summary>
        public double AlphaWrapCoarsening = 1;
        /// <summary> alpha wrap fallback: the target triangle count that was asked for (WrapTargetTriangles or WrapTargetFactor; 0 = none) </summary>
        public int AlphaWrapTarget;
        /// <summary> alpha wrap fallback with a target: the triangle count of the result (0 without a target or the wrap) </summary>
        public int AlphaWrapTargetReached;
        /// <summary>
        /// alpha wrap fallback with a target: "" if the result has at most AlphaWrapTarget triangles, otherwise what limits it:
        /// <see cref="TargetLimitDistance"/>, <see cref="TargetLimitNotSimplified"/>, <see cref="TargetLimitNotCertified"/> or
        /// <see cref="TargetLimitQualityPass"/>
        /// </summary>
        public string AlphaWrapTargetLimit = "";
        /// <summary> AlphaWrapTargetLimit: no further collapse keeps the guarantees within WrapTargetMaxDistance (raise it for fewer triangles) </summary>
        public const string TargetLimitDistance = "no collapse left within the certified distance";
        /// <summary> AlphaWrapTargetLimit: the wrap is not simplified (SimplifyAlphaWrap off, or the simplification not clean or certified), so there is no reduction to continue </summary>
        public const string TargetLimitNotSimplified = "the wrap is not simplified";
        /// <summary> AlphaWrapTargetLimit: the reduction to the target was not clean or not certified, the simplified wrap before it is the result </summary>
        public const string TargetLimitNotCertified = "the reduction to the target is not certified";
        /// <summary> AlphaWrapTargetLimit: the quality pass (AlphaWrapQualityPass) split caps and the result is above the target </summary>
        public const string TargetLimitQualityPass = "the quality pass added triangles";
        /// <summary> alpha wrap fallback: true if the result is the simplified wrap (SimplifyAlphaWrap) </summary>
        public bool AlphaWrapSimplified;
        /// <summary> alpha wrap fallback: true if the result is the improved wrap (AlphaWrapQualityPass) </summary>
        public bool AlphaWrapQualityImproved;
        /// <summary>
        /// alpha wrap fallback (UsedAlphaWrap): the triangle quality of the result, measured, not enforced: its
        /// smallest and largest triangle angle (degrees) and the share of its triangles with an angle above 170 degrees
        /// (0..1). NaN if the result is not the alpha wrap
        /// </summary>
        public double AlphaWrapMinAngleDegrees = double.NaN, AlphaWrapMaxAngleDegrees = double.NaN, AlphaWrapShareAbove170 = double.NaN;
        public bool UsedExactResolve;
        /// <summary> why the exact resolve was not used ("" if it was or was not tried) </summary>
        public string ExactResolveReason = "";
        /// <summary> resolves started by the exact stage (0 if not tried); one that ExactResolveMaxPieces stopped counts, too </summary>
        public int ExactResolveRoundsUsed;
        /// <summary> diagnostic for tests: number of meshes whose Round-0 self-pairs came from the ExactResolveMaxPairs gate list </summary>
        internal int ExactResolvePrecomputedSelfPairsUsed;
        /// <summary> per resolve round: self-intersecting triangle pairs of its result (diagnostics) </summary>
        public List<int> ExactResolveSelfIntersections = new List<int>();
        /// <summary>
        /// per resolve round with SafeRounding: edits (and triangles removed) of the repair after rounding the resolve,
        /// and of the repair after SeparateTouchingVertices (diagnostics)
        /// </summary>
        public List<Index2i> ExactRoundingEdits = new List<Index2i>();
        /// <summary>
        /// milliseconds per phase of the last Apply() (summed if a phase runs more than once): "repair", "check"
        /// (cleanness incl. self-intersections), "volume" (VolumeIoU), "exact" (exact resolve incl. its checks;
        /// parts of it in "exact.orient", "exact.closed", "exact.gate", "exact.resolve", "exact.check", "exact.volume"),
        /// "solidify", "solidify." + the phases of MeshWindingNumberSolidify, "solidify.check" (cleanness of
        /// its result), "wrap" (alpha wrap fallback), "wrap.simplify" (SimplifyAlphaWrap), "solidify.finish" (post-processing a solidify that was
        /// stopped on self-intersections, if the wrap failed) and "clusters" (per-cluster repair in apply_checked_whole, #1930, when it runs). After the stages (#2432): "rest" (from the stages' last phase to their end),
        /// "lost_parts" (the final lost-part check, MeshRobustRepairLostParts), "completion" (SolidifyResolved, LostPartsPutBack: the final checks once more with that step), "result_iou" (ResultVolumeIoU), "nesting" (the check of
        /// outward shells read as cavities, #1566), "lost_area" (MeasureLostArea), "lost_surface", "enclosed_space" and "thickened_surface" (MarkLostSurface) and "surface.share", ".wrap", ".simplify" and ".reports" (WrapInput) when they run, and "frame" (the result scaled back from the
        /// working frame). One timer runs through them all: every name without a dot, and "solidify.check", "solidify.finish" and the
        /// "wrap." names, follow each other, so with the time from Apply()'s start to its first phase counted in that phase they add up to
        /// the whole Apply(), up to a millisecond per phase (the "exact." and the solidify's own phases are parts of "exact" and "solidify";
        /// a fallback that starts the stages again, eg after the pass-through of clean parts, keeps the phases of the first attempt under the same
        /// names with the prefix "attempt1_", eg "attempt1_repair", "attempt1_exact.resolve", plus "attempt1_fallback_check" for the check that
        /// decided the fallback; the rule above holds for them without the prefix, and the unprefixed names are those of the second attempt).
        /// Where the stages ran with the limits of the part and of the scene (#3248), those of the pass whose outcome was not taken have the prefix "partlimits_" or "scenelimits_";
        /// "part_solid" is the comparison with the input's parts.
        /// Before the stages (#2427): "pre_input" (unused vertices, the diagonal, the working frame), "pre_cap_sheets" (CapCurvedSheets, #2011),
        /// "pre_parts" (the parts for the lost-part check), "pre_reference" (the welded, oriented copies of the input), "pre_nesting_refs" (the
        /// readings of nested shells, #1566), "pre_pass_through" (the clean check and the split of clean parts, PassThroughCleanParts) and
        /// "pre_core" (the input's copy and reference of the repair stage, once per attempt); they were part of "repair" before. The "pre_" names but "pre_core" are not prefixed
        /// </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();

        Stopwatch phase_timer = new Stopwatch();
        void end_phase(string name)
        {
            add_phase(name, phase_timer.ElapsedMilliseconds);
            phase_timer.Restart();
        }
        void add_phase(string name, long ms)
        {
            long cur;
            PhaseMilliseconds.TryGetValue(name, out cur);
            PhaseMilliseconds[name] = cur + ms;
        }

        /// <summary> the mesh is modified by the repair stage (see class comment) </summary>
        public MeshRobustRepair(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        /// <summary>
        /// Repair, check, and solidify if needed (see class comment). On success Mesh is the result.
        /// </summary>
        /// <returns>
        /// true only when ResultReason is "" and NotCleanReason(Mesh, CheckSelfIntersections) is "" (a clean repaired mesh in Mesh).
        /// false if cancelled, if the input is empty, if its diagonal is not finite (ResultReason ScaleNotFinite) or coordinates are out of range (OutsideRange), if no triangle has an area (NoArea), if
        /// both the solidify fallback (eg the grid would be too large) and the alpha wrap failed (Mesh is then not replaced), or if the fallback result stays unclean
        /// (an unclean solidify result when the alpha wrap is off, failed, or rejected, or an unclean alpha wrap: ResultReason names the defect, mesh kept in Mesh). Also false with
        /// LostFarPart, LostSeparatePart (a closed part), LostFarOpenPart (an open part) or LostHollowSpace, the result in Mesh, if a separable part of an input
        /// of two or more parts is not in the result (MeshRobustRepairLostParts: judged against the part's own size), or if the alpha wrap is a thin shell around an input that has a solid (ThinShellWrap, in Mesh), or if the solidify result does not keep a part its grid does not resolve and the wrap is not taken (SolidifyTooCoarse, in Mesh), or on NestingAmbiguous / ScaleDisparity.
        /// </returns>
        public bool Apply()
        {
            if (RefuseOpenSurfaces && !(MinSolidShare > 0 && MinSolidShare <= 1))
                throw new ArgumentOutOfRangeException(nameof(MinSolidShare), "MinSolidShare must be above 0 and at most 1");
            // (CheckInsideOut) an input that is inside out as a whole is reversed first, so that every stage, and the nonzero rule, see its mirror
            DMesh3 given = Mesh;
            bool reversed = CheckInsideOut && given != null && given.TriangleCount > 0 && WindingContouring.InsideOutAsAWhole(given);
            if (reversed)
                given.ReverseOrientation(false);
            bool ok;
            try {
                ok = apply_unreversed();
            } catch {
                if (reversed && ReferenceEquals(Mesh, given))
                    given.ReverseOrientation(false);
                throw;
            } finally {
                // (an instance that its caller keeps holds no tree and no copy of the input)
                inputSolid = rawReferenceSolid = null;
                inputSolidOf = coreReference = null;
                resultTree = null;
                readCopy = readCopyOf = null;
            }
            // (a refused or failed Apply() that left the input in Mesh leaves it as given)
            if (reversed && ReferenceEquals(Mesh, given) && ok == false) {
                given.ReverseOrientation(false);
                reversed = false;
            }
            InputReversedAsAWhole = reversed;
            return ok;
        }

        /// <summary>
        /// if true, an input that is inside out as a whole (its signed volume with every open boundary loop capped is negative: WindingContouring.OrientedCopy's
        /// rule, the same in every frame; a tie does not count) is reversed before any other stage, so that every shell is judged as in its mirror. Default false (#2609,
        /// #2628): the nonzero rule then reads the shells as given, and an outward cavity that dents the wall of an inside-out body is reversed with the body, so the
        /// scene differs from its mirror; with the option it is the repair of the mirror, a hollow body stays hollow. The result is outward. A failed Apply() that
        /// leaves the input in Mesh leaves it as given. See InputReversedAsAWhole
        /// </summary>
        public bool CheckInsideOut = false;

        /// <summary> true if the last Apply() reversed its input as a whole (CheckInsideOut and the input was inside out); false for a failed Apply() that left the input in Mesh </summary>
        public bool InputReversedAsAWhole { get; private set; }

        bool apply_unreversed()
        {
            reset_apply_state();
            frameScale = 1;
            LastFrameScale = 1;
            phase_timer.Restart();
            // unused vertices are no part of the solid, but far away they would make every threshold relative to the
            // diagonal (degenerate area, solidify cell size, wrap alpha) meaningless
            MeshEditor.RemoveUnusedVertices(Mesh);
            // a diagonal that is not finite (an extent above about 1e154, or coordinates that are not finite): every
            // threshold relative to it would be infinite (the repair collapsed whole components); not repaired, Mesh not
            // replaced
            if (Mesh.TriangleCount > 0 && !(MeshRepairMetrics.TriangleBounds(Mesh).DiagonalLength < double.PositiveInfinity)) {
                ResultReason = ScaleNotFinite;
                return false;
            }
            if (Mesh.TriangleCount > 0 && !CoordinatesInRange(Mesh)) {
                ResultReason = OutsideRange;
                return false;
            }
            if (Mesh.TriangleCount > 0 && HasNoArea(Mesh)) {
                ResultReason = NoArea;
                return false;
            }
            // One working frame for the whole Apply(): the mesh scaled by a power of two (exact) to an extent in [1, 2), the result scaled back. Every
            // stage, tolerance, float cast and power then sees the same numbers for a scene and its 2^k scaled copy, so the result is the same
            // up to the scale, by construction (the windows of scales where single stages were not, F3 to F5 of RepairCampaignFindings, are
            // gone with it). Not with RepairF (a user function on user coordinates), and for a mesh that cannot be scaled exactly
            // (a tiny extent far from the origin).
            double s = RepairF == null && NoWorkingFrame == false && Mesh.TriangleCount > 0 && repair_settings_allow_frame() ? MeshRepairMetrics.unit_scale_for_mesh(Mesh, false, 0, 0) : 1;
            if (s == 1)
                return apply_or_complete();
            frameScale = s;
            double roundingAbsolute = RoundingAbsoluteTolerance;
            DMesh3 callersMesh = Mesh;
            MeshRepairMetrics.ScaleVertices(Mesh, s);
            RoundingAbsoluteTolerance = roundingAbsolute * s;
            bool ok = false;
            try {
                ok = apply_or_complete();
            } finally {
                RoundingAbsoluteTolerance = roundingAbsolute;
                map_back(1 / s, callersMesh);
                frameScale = 1;
                end_phase("frame");
            }
            return ok;
        }

        /// <summary> (tests) disable the per-Apply reuse cache on this thread so outputs can be compared bit-for-bit against the uncached path </summary>
        [ThreadStatic] internal static bool DisableApplyCacheOnThisThread;

        /// <summary>
        /// Per-Apply reuse cache (never shared across Apply() calls or clusters), keyed weakly on (DMesh3 reference, ShapeTimestamp).
        /// Reuses FindInvertedComponents results, WindingContouring.OrientedCopy results across callers, and the most recent
        /// unoriented SolidReference tree across volume_check / lost_part / final checks.
        /// </summary>
        internal sealed class RepairApplyCache
        {
            sealed class OrientedEntry
            {
                public int SourceStamp;
                // null when IsSelf is true so the value never holds a strong reference back to its own key
                public DMesh3 Oriented;
                public int OrientedStamp;
                public bool IsSelf;
            }

            public readonly MeshPostRepairCleanup.InvertedComponentsCache Inverted = new MeshPostRepairCleanup.InvertedComponentsCache();
            System.Runtime.CompilerServices.ConditionalWeakTable<DMesh3, OrientedEntry> orientedCopies
                = new System.Runtime.CompilerServices.ConditionalWeakTable<DMesh3, OrientedEntry>();
            // Single-slot cache for the most recent unoriented SolidReference (volume_check -> lost_part -> final_volume_iou / nesting):
            // avoids retaining large AABB+FWN trees of earlier rejected attempts in Gen2 memory.
            DMesh3 lastUnorientedMesh;
            int lastUnorientedStamp;
            MeshRepairMetrics.SolidReference lastUnorientedSolid;
            public int OrientedCopyHits, OrientedCopyMisses;
            public int UnorientedSolidHits, UnorientedSolidMisses;

            /// <summary>
            /// Returns a shared read-only oriented copy of m; callers must copy before mutating.
            /// </summary>
            public DMesh3 GetOrientedCopy(DMesh3 m)
            {
                if (m == null)
                    return null;
                if (orientedCopies.TryGetValue(m, out OrientedEntry hit)) {
                    if (hit.SourceStamp == m.ShapeTimestamp) {
                        DMesh3 cached = hit.IsSelf ? m : hit.Oriented;
                        if (cached.ShapeTimestamp == hit.OrientedStamp) {
                            OrientedCopyHits++;
                            return cached;
                        }
                        if (MeshRoundingRepair.CheckOnThisThread)
                            throw new InvalidOperationException("RepairApplyCache: cached oriented copy was mutated after caching");
                    }
                    orientedCopies.Remove(m);
                }
                OrientedCopyMisses++;
                DMesh3 copy = WindingContouring.OrientedCopy(m, Inverted, out bool unchanged);
                orientedCopies.Remove(m);
                orientedCopies.Add(m, new OrientedEntry {
                    SourceStamp = m.ShapeTimestamp,
                    Oriented = copy,
                    OrientedStamp = copy.ShapeTimestamp,
                    IsSelf = false
                });
                // If neither FindInvertedComponents nor InsideOutAsAWhole reversed any triangle on the compacted copy,
                // then copy itself already satisfies FindInvertedComponents(copy) == empty and OrientedCopy(copy) == copy.
                if (unchanged) {
                    Inverted.SeedEmpty(copy);
                    orientedCopies.Remove(copy);
                    orientedCopies.Add(copy, new OrientedEntry {
                        SourceStamp = copy.ShapeTimestamp,
                        Oriented = null,
                        OrientedStamp = copy.ShapeTimestamp,
                        IsSelf = true
                    });
                }
                return copy;
            }

            public void StoreOrientedCopy(DMesh3 source, DMesh3 oriented)
            {
                if (source == null || oriented == null)
                    return;
                bool isSelf = ReferenceEquals(source, oriented);
                orientedCopies.Remove(source);
                orientedCopies.Add(source, new OrientedEntry {
                    SourceStamp = source.ShapeTimestamp,
                    Oriented = isSelf ? null : oriented,
                    OrientedStamp = oriented.ShapeTimestamp,
                    IsSelf = isSelf
                });
            }

            public MeshRepairMetrics.SolidReference GetUnorientedSolid(DMesh3 m)
            {
                if (m == null)
                    return null;
                if (ReferenceEquals(lastUnorientedMesh, m) && lastUnorientedStamp == m.ShapeTimestamp && lastUnorientedSolid != null) {
                    UnorientedSolidHits++;
                    return lastUnorientedSolid;
                }
                UnorientedSolidMisses++;
                var solid = MeshRepairMetrics.SolidReference.Unoriented(m);
                lastUnorientedMesh = m;
                lastUnorientedStamp = m.ShapeTimestamp;
                lastUnorientedSolid = solid;
                return solid;
            }

            /// <summary> the tree of the most recent unoriented solid if it is that of m as it is now, else null </summary>
            public DMeshAABBTree3 KeptTree(DMesh3 m)
            {
                return ReferenceEquals(lastUnorientedMesh, m) && lastUnorientedStamp == m.ShapeTimestamp ? lastUnorientedSolid?.Tree : null;
            }

            public void CopyMeshEntries(DMesh3 source, DMesh3 exactCopy)
            {
                if (source == null || exactCopy == null || ReferenceEquals(source, exactCopy))
                    return;
                Inverted.CopyEntry(source, exactCopy);
                if (orientedCopies.TryGetValue(source, out OrientedEntry oc)) {
                    if (oc.SourceStamp == source.ShapeTimestamp) {
                        if (oc.IsSelf) {
                            orientedCopies.Remove(exactCopy);
                            orientedCopies.Add(exactCopy, new OrientedEntry {
                                SourceStamp = exactCopy.ShapeTimestamp,
                                Oriented = null,
                                OrientedStamp = exactCopy.ShapeTimestamp,
                                IsSelf = true
                            });
                        } else if (oc.Oriented.ShapeTimestamp == oc.OrientedStamp) {
                            orientedCopies.Remove(exactCopy);
                            orientedCopies.Add(exactCopy, new OrientedEntry {
                                SourceStamp = exactCopy.ShapeTimestamp,
                                Oriented = oc.Oriented,
                                OrientedStamp = oc.OrientedStamp,
                                IsSelf = false
                            });
                        }
                    } else {
                        orientedCopies.Remove(source);
                    }
                }
            }

            public void Clear()
            {
                Inverted.Clear();
                orientedCopies = new System.Runtime.CompilerServices.ConditionalWeakTable<DMesh3, OrientedEntry>();
                lastUnorientedMesh = null;
                lastUnorientedSolid = null;
            }
        }

        RepairApplyCache applyCache;
        // (diagnostics for tests: per-Apply reuse counts from the last Apply())
        internal int ApplyCacheInvertedHits { get; private set; }
        internal int ApplyCacheOrientedCopyHits { get; private set; }
        internal int ApplyCacheUnorientedSolidHits { get; private set; }
        internal int ApplyCacheSkippedSecondLostPart { get; private set; }
        internal int ApplyCacheSeparatedLocalScans { get; private set; }
        internal int LostPartCallsRun { get; private set; }
        /// <summary> (tests) called with Mesh right after apply_core() succeeds, before the lostPartInput check in apply_checked_whole_once() </summary>
        internal Action<DMesh3> AfterApplyCoreTestHook;
        // the input and result mesh for which apply_core already verified lost_part(input, res) == false in this Apply()
        DMesh3 lostPartCheckedInput;
        DMesh3 lostPartCheckedMesh;
        int lostPartCheckedStamp;

        // Returns a shared read-only oriented copy when applyCache is active; callers must copy before mutating.
        DMesh3 oriented_copy(DMesh3 m)
        {
            return applyCache != null ? applyCache.GetOrientedCopy(m) : WindingContouring.OrientedCopy(m);
        }

        MeshRepairMetrics.SolidReference unoriented_solid(DMesh3 m)
        {
            return applyCache != null ? applyCache.GetUnorientedSolid(m) : MeshRepairMetrics.SolidReference.Unoriented(m);
        }

        string not_clean_reason(DMesh3 mesh, bool checkSelfIntersections)
        {
            return not_clean_reason_cached(mesh, checkSelfIntersections, applyCache?.Inverted);
        }

        // the state and outputs an Apply() starts from (also an instance that repairs a cluster)
        void reset_apply_state()
        {
            RepeatedTrianglesDropped = 0;
            UsedFullReading = false;
            CurvedSheetsCapped = CurvedSheetCapsRefused = 0;
            rawReferenceMesh = rawReferenceFor = null;
            lostPartInput = null;
            lostPartCheckedInput = null;
            lostPartCheckedMesh = null;
            lostPartCheckedStamp = 0;
            ApplyCacheInvertedHits = 0;
            ApplyCacheOrientedCopyHits = 0;
            ApplyCacheUnorientedSolidHits = 0;
            ApplyCacheSkippedSecondLostPart = 0;
            ApplyCacheSeparatedLocalScans = 0;
            LostPartCallsRun = 0;
            RetryCountedWork = 0;
            retryPriorWork = 0;
            coreReference = null;
            resultTree = null;
            FinalTreesReused = ReadCopiesMade = 0;
            FinalInputSolidReused = FinalVolumeIoUReused = false;
            wrapGuardInput = null;
            farParts = false;
            lostFarRejected = false;
            reset_outputs();
            ComponentsFlippedByNesting = 0;
            HollowSpacesFilled = ThinHollowSpacesFilled = UnclearShellsFilled = 0;
            HollowsAskedTwice = false;
            HollowSpacesPutBack = false;
            ResultVolumeIoU = MeasuredVolumeIoU = ResultVolumeMissing = ResultVolumeExtra = double.NaN;
            reset_lost_area();
            ResultPath = ResultPaths.None;
            PassedThroughTriangles = 0;
            LooseTrianglesLeftOut = 0;
            PassThroughFellBack = false;
            LostPartCheckSkipped = "not reached";
            PartGuardSkipped = "not reached";
            ClusterCount = 0;
            Clusters = NoClusters;
            ClusterStop = ClusterStops.None;
            ClusterWork = 0;
            ClusterCountedWork = 0;
            clusterStageTerm = 0;
        }

        /// <summary> (tests, benchmarks: an A/B in one build) Apply() works on the mesh as it is, without the working frame </summary>
        internal bool NoWorkingFrame;
        // ConfigureRepair is applied to a probe first: ToleranceMode.Absolute (the 1.0.324 values, also some constants inside MeshAutoRepair that cannot be scaled
        // from here) means the caller's units matter, so there is no frame; a callback that throws on the probe (it needs a mesh) is not framed either
        bool repair_settings_allow_frame()
        {
            if (ConfigureRepair == null)
                return true;
            try {
                var probe = new MeshAutoRepair(new DMesh3());
                ConfigureRepair(probe);
                return probe.ToleranceMode != MeshAutoRepair.ToleranceModes.Absolute;
            } catch (Exception) {
                return false;
            }
        }

        // the scale of the working frame of the running Apply() (1: none); lengths the caller set are multiplied by it
        double frameScale = 1;
        /// <summary> (tests) the power of two the last Apply() scaled the mesh by for its working frame (1: it worked on the mesh as it was) </summary>
        internal double LastFrameScale { get; private set; } = 1;

        // the meshes the last Apply() made in the frame, and the lengths it reports, back to the caller's frame (s = 1 / frame scale; exact)
        void map_back(double s, DMesh3 callersMesh)
        {
            LastFrameScale = 1 / s;
            UsedLostAreaTolerance *= s;
            LostArea *= s * s;
            LostOutsideArea *= s * s;
            LostAreaMaxDistance *= s;
            UsedSurfaceThickness *= s;
            var done = new HashSet<DMesh3>();
            Action<DMesh3> back = (m) => {
                if (m != null && done.Add(m))
                    MeshRepairMetrics.ScaleVertices(m, s);
            };
            foreach (LostPart part in LostParts)
                part.Bounds = new AxisAlignedBox3d(s * part.Bounds.Min, s * part.Bounds.Max);
            back(callersMesh);          // (the mesh the caller handed over, which Mesh may no longer be: it was scaled into the frame)
            back(Mesh);
            if (Solidify != null) {
                back(Solidify.Mesh);
                back(Solidify.Result);
                Solidify.UsedCellSize *= s;
            }
            if (AlphaWrap != null) {
                back(AlphaWrap.Mesh);
                back(AlphaWrap.Result);
                AlphaWrap.UsedAlpha *= s;
                AlphaWrap.UsedOffset *= s;
            }
            back(ExactResolveRounding?.Mesh);
            back(SeparatedRounding?.Mesh);
            // (a setting, not a diagnostic: what the caller set, in its units)
            if (ExactResolveRounding != null) ExactResolveRounding.AbsoluteTolerance *= s;
            if (SeparatedRounding != null && SeparatedRounding != ExactResolveRounding) SeparatedRounding.AbsoluteTolerance *= s;
        }

        /// <summary>
        /// Stage 0 of the part handling (docs/internal/design/ROBUST_REPAIR_SCALE_FREE.md, option B), on by default: a closed component of the input that is clean on its own
        /// (NotCleanReason of the component alone) and whose bounding box meets the box of no other component is passed through untouched, and only
        /// the other components go through the repair stages (at most 64 components; the result is the union). Where the repair result of the others
        /// reaches the box of a passed part, or the union is not clean by NotCleanReason (a part far away makes its degenerate area too large), the input is repaired as a whole
        /// (then, if that fails, the union is returned with ScaleDisparity). An input that is clean as a whole is returned as it is (the needle cleanup of the
        /// repair would move its corners, #1337), unless ConfigureRepair is set: then all parts go through the stages. Clean parts beside a broken one pass through
        /// with ConfigureRepair too. Off: the whole input goes through the stages, as before.
        /// </summary>
        public bool PassThroughCleanParts = true;
        /// <summary> triangles of the clean parts the last Apply() passed through untouched (PassThroughCleanParts; 0 if none) </summary>
        public int PassedThroughTriangles { get; private set; }
        /// <summary>
        /// loose triangles of the input that the last Apply() left out of the result (#3824): everything beside the clean parts was triangles that enclose nothing. 0 if none, and also where the repair stage
        /// removes loose triangles beside parts it repairs (their surface is then in LostSurfaceShare)
        /// </summary>
        public int LooseTrianglesLeftOut { get; private set; }
        /// <summary> (tests) the last Apply() split off clean parts, but the result of the others met one of them, so the input was repaired as a whole </summary>
        internal bool PassThroughFellBack { get; private set; }
        /// <summary> (tests) called with the result of the others before it is checked against the passed parts (the geometry of the solidify and the wrap grows by about a cell) </summary>
        internal Action<DMesh3> PassThroughTestHook;
        /// <summary> (tests) called with the wrapped mesh in apply_core right before the AlphaWrap clean check </summary>
        internal Action<DMesh3> AfterAlphaWrapTestHook;
        bool passThroughOff;

        /// <summary> (tests, benchmarks: an A/B in one build) Apply() without the final lost-part check (MeshRobustRepairLostParts) </summary>
        internal bool NoLostPartCheck;
        /// <summary>
        /// (tests) why the final lost-part check of the last Apply() judged no part: "" if it judged the parts, else one of "off" (NoLostPartCheck),
        /// "no volume checks" (MinVolumeIoU 0), "empty", "one part", "too many components" (above MeshRobustRepairLostParts.MaxComponents), "no
        /// part judged" (every part below MinTriangles or without extent), "not reached" (Apply() was false before the check)
        /// </summary>
        internal string LostPartCheckSkipped { get; private set; } = "";
        /// <summary>
        /// (tests) why the per-part guard of the solidify and the wrap (SolidifyTooCoarse, WrapPartNotKept) could judge no part in the last stage it ran
        /// for: "" if it had parts, else "no volume checks" (MinVolumeIoU 0), "one part", "too many components" (above 4096: a soup, not parts; the
        /// guard is off there), "not reached" (no solidify ran)
        /// </summary>
        internal string PartGuardSkipped { get; private set; } = "not reached";
        // apply_checked, then the final lost-part check (MeshRobustRepairLostParts, F1 of docs/design/ROBUST_REPAIR_SCALE_FREE_STUDY.md): a
        // separable part of the input that the result does not reach, judged against the part's own size, makes Apply() false. Reasons: an open
        // part LostFarOpenPart; a closed part LostFarPart where the input's components lie far apart compared to their size (the far-part
        // switch, global_scale_share > 0: the meaning of LostFarPart), else LostSeparatePart. The earlier cleanups and checks judge sizes against the scene or the largest component, so a small
        // part could be lost with true. The parts are taken before the repair, which changes the mesh in place
        //
        // Two readings of the input. Welded, an input with triangles stored twice or with three or more triangles at an edge is no mesh. The plain reading leaves out what does not fit, the full
        // one (FullReading) keeps every triangle and decides which belong together. The plain one runs first: its result stays, bit for bit, where it lacks nothing of the input
        // (MeshRobustRepairLoss). Only else the full reading runs, on a copy, and its result is taken if it is the better one
        bool apply_reported()
        {
            if (resolves != null)
                return apply_readings();
            if (DisableApplyCacheOnThisThread)
                return apply_readings_with_lost_parts();
            resolves = new MeshRobustRepairResolves() { KeepsPutBack = KeepExactOnLoss };
            try {
                return apply_readings_with_lost_parts();
            } finally {
                ResolvesAsked = resolves.Asked;
                ResolvesKept = resolves.Hits;
                RoundingsKept = resolves.RoundingHits;
                AsGivenRepeats = resolves.RepeatedResults;
                WallsAsked = resolves.WallsAsked;
                WallsKept = resolves.WallHits;
                PutBackKept = resolves.PutBackHits;
                resolves = null;
                replacedResult = null;
            }
        }

        // (inside apply_reported, so that ResolveLostParts finds the resolves of the first run; a cancel ends its attempt only: the first result is complete)
        bool apply_readings_with_lost_parts()
        {
            DMesh3 given = ResolveLostParts ? copy_to_read() : null;
            bool ok = apply_readings();
            if (ok && ResolveLostParts)
                resolve_lost_parts(given);
            return ok;
        }

        // An input whose only fault is triangles stored more than once is repaired without the copies (#3654): welded, they take the edges of their real neighbours, a square of the surface falls out
        // and comes back with its other diagonal. Dropped from a copy: where the input stays in Mesh, it stays as given
        bool apply_readings()
        {
            DMesh3 given = Mesh;
            if (FullReading || plainReadingOnly || KeepRepeatsForTests || MeshRobustRepairRepeats.HasRepeats(given) == false)
                return apply_two_readings();
            var reduced = new DMesh3(given);
            int dropped = MeshRobustRepairRepeats.DropMistakes(reduced);
            if (dropped == 0)
                return apply_two_readings();
            Mesh = reduced;
            int stamp = reduced.ShapeTimestamp;
            bool ok = apply_two_readings();
            if (ok == false && (CancelF() || (ReferenceEquals(Mesh, reduced) && reduced.ShapeTimestamp == stamp)))
                Mesh = given;
            RepeatedTrianglesDropped += dropped;
            return ok;
        }

        bool apply_two_readings()
        {
            SecondReadingSkipped = false;
            readings = null;
            if (FullReading || plainReadingOnly || MinVolumeIoU <= 0)
                return apply_one_reading();
            DMesh3 given = copy_to_read(), worked = Mesh;
            bool repeats = MeshRobustRepairRepeats.HasRepeats(given);
            var compared = readings = new Readings() { Differ = DisableApplyCacheOnThisThread };
            bool ok = apply_one_reading();
            readings = null;
            if ((repeats || inputTouching) == false)
                return ok;
            // (KeepExactOnLoss: which reading runs and stands is decided by the results of the fallbacks, as without it: an exact result that passed all checks in the other reading is the better one)
            double loss = ok ? loss_before(given, null) : double.PositiveInfinity;
            end_phase("loss");
            // (cancelled, the measure says 0)
            if (CancelF()) {
                Mesh = new DMesh3(given);
                return false;
            }
            if (loss <= MeshRobustRepairLoss.MaxShare)
                return ok;
            // (a file that is inside out as a whole is read as its mirror image in storage: the reading keeps the direction of the input, and one that runs inward throughout says less)
            bool inward = MeshRobustRepairLoss.RunsInward(given);
            // (the same mesh in both readings: the second repair would repeat the first one, and it is not better than itself. Only the check that is made in the full reading alone is left)
            if (compared.Differ == false && inward == false && Clusters.Count == 0 && (repeats == false || MeshRobustRepairRepeats.Drop(new DMesh3(given)) == 0)
                && (ok == false || inputTouching == false || lacks_inside_out(worked) == false)) {
                RetryCountedWork += counted_work();
                SecondReadingSkipped = true;
                return ok;
            }
            resultTree = null;          // (the second repair needs the memory)
            DMesh3 outward = new DMesh3(given);
            if (inward)
                outward.ReverseOrientation();
            MeshRobustRepair c = cluster_instance(outward);
            c.MeasureResultVolumeIoU = MeasureResultVolumeIoU;
            c.ResultVolumeSamples = ResultVolumeSamples;
            c.MeasureLostArea = MeasureLostArea;
            c.MarkLostSurface = marks_lost_surface;     // (the copy has no WrapInput, which asks for the mark too; apply_or_complete puts the caller's setting back)
            c.MeasureAddedSurface = MeasureAddedSurface;
            c.RepairLostSurface = RepairLostSurface;     // (its attempts run once, on the reading that is taken)
            c.ResolveLostParts = ResolveLostParts;
            c.FullReading = true;
            bool again = c.apply_one_reading();
            Func<Vector3d, bool> solidBefore = MeshRobustRepairLoss.HasToBeSolid(ok, replacedResult ?? Mesh);
            double lossAgain = again ? c.loss_before(given, solidBefore) : double.PositiveInfinity;
            if (CancelF()) {
                Mesh = new DMesh3(given);
                return false;
            }
            bool take = again ? MeshRobustRepairLoss.IsBetter(ok, loss, lossAgain)
                : ok && c.lacksInsideOut && MeshRobustRepairLoss.RefusalStands(MeshRobustRepairLoss.Solid(given, Mesh, true, false));
            // (only the second reading kept an exact result: is that one good enough?)
            if (take == false && again && c.replacedResult != null && replacedResult == null)
                take = MeshRobustRepairLoss.IsBetter(ok, loss, c.result_loss(given, solidBefore));
            // (only the first one did, and the second one is a fallback's: is it better than the kept one, not only than what that replaced?)
            // The loss does not see a hollow space that the kept one filled, where the first fallback's result was no better. Then much more of the input's surface lies inside of its solid, or it has solid
            // where the input decides nothing and the second result has none
            if (take && again && replacedResult != null && c.replacedResult == null && (c.UsedSolidify || c.UsedAlphaWrap)) {
                double tol = lost_area_tolerance(given, stage_term(c.UsedAlphaWrap ? ResultPaths.AlphaWrap : ResultPaths.Solidify));
                double open = 0;
                take = MeshRobustRepairLoss.IsBetter(ok, result_loss(given), lossAgain) || far_surface(given, Mesh, tol) > far_surface(given, c.Mesh, tol) + MeshRobustRepairLoss.MaxShare;
                if (take == false)
                    MeshRobustRepairLoss.OpenSpace(given, Mesh, c.Mesh, tol, out open);
                take |= open > MeshRobustRepairLoss.MaxOpen;
            }
            foreach (var kv in c.PhaseMilliseconds)
                add_phase("full_" + kv.Key, kv.Value);
            secondRefused = again ? null : c;
            if (take == false) {
                RetryCountedWork += c.counted_work();
                return ok;
            }
            // (refused because of what the second reading shows. In Mesh stays the better result of the two: the caller of a refused repair may use it, and it should not be worse than before)
            if (again == false && left_worse(c, given)) {
                if (CancelF()) {
                    Mesh = new DMesh3(given);
                    return false;
                }
                RetryCountedWork += c.counted_work();
                ResultReason = InsideOutPartLost;
                return false;
            }
            c.RetryCountedWork += counted_work();
            c.FullReading = false;
            take_over(c);
            UsedFullReading = true;
            return again;
        }

        // the exact resolves of the running Apply(), shared by its attempts, clusters and readings
        MeshRobustRepairResolves resolves;
        /// <summary> (tests, benchmarks) exact resolves the last Apply() asked for, and how many of them it had already computed </summary>
        internal int ResolvesAsked { get; private set; }
        internal int ResolvesKept { get; private set; }
        /// <summary> (tests) the roundings of a separated result that the last Apply() asked for and had run already </summary>
        internal int RoundingsKept { get; private set; }
        /// <summary> output, for the tests: walls and bodies of hollow spaces to be closed in the last Apply(), and those that had been closed before </summary>
        internal int WallsAsked { get; private set; }
        internal int WallsKept { get; private set; }
        /// <summary> output, for the tests: results that had their walls put back before (KeepExactOnLoss) </summary>
        internal int PutBackKept { get; private set; }
        /// <summary> (tests, benchmarks) refused results that accept_as_given() did not judge again, as it had judged the same mesh before </summary>
        internal int AsGivenRepeats { get; private set; }
        // would the full reading give another mesh anywhere in the running plain one? (one object for all the instances of an Apply(); null: not asked)
        sealed class Readings { public bool Differ; }
        Readings readings;
        /// <summary> (tests, benchmarks) the second reading was needed, but it is the same mesh as the first one, so its repair would have been too </summary>
        internal bool SecondReadingSkipped { get; private set; }

        // WeldedOriented by this instance's reading; compares it with the other reading
        DMesh3 welded_reading(DMesh3 input, Func<bool> cancelF, bool repeats, out bool touching)
        {
            DMesh3 m = WeldedOriented(input, cancelF, FullReading, repeats, out touching);
            if (touching && readings != null && readings.Differ == false) {
                DMesh3 full = WeldedOriented(input, cancelF, true, repeats, out _);
                readings.Differ = m == null || full == null ? m != full : same_mesh(m, full) == false;
            }
            return m;
        }

        // the same bit for bit, with its ids and edges
        static bool same_mesh(DMesh3 a, DMesh3 b)
        {
            return a.MaxVertexID == b.MaxVertexID && a.MaxTriangleID == b.MaxTriangleID && a.IsSameMesh(b, false, true, Epsilon: 0);
        }

        // the result, solid where the winding number is positive, lacks a body that is inside out and could not be turned. given: the input as given, which must lack something too, as the
        // reading can be the wrong one
        bool lacks_inside_out(DMesh3 given)
        {
            return givenWelded != null && MeshRobustRepairPatches.LacksInsideOut(oriented_copy(givenWelded), Mesh, 1 - MinVolumeIoU)
                && MeshRobustRepairLoss.Solid(given, Mesh, true, false) > MeshRobustRepairLoss.MaxShare;
        }

        /// <summary> (tests, and the second attempt of apply_reported) read the input with every triangle at once, without the plain reading before </summary>
        internal bool FullReading;
        /// <summary>
        /// true if the result of the last Apply() comes from the second reading of the input, which keeps every triangle where three or more meet at an edge or where triangles are stored twice
        /// (see RepeatedTrianglesDropped). It runs only for such inputs, and only if the result of the plain reading, which leaves triangles out, is refused or lacks more than 1 % of the
        /// input's surface or solid
        /// </summary>
        public bool UsedFullReading { get; private set; }
        // (a cluster of an attempt is read as that attempt reads the whole)
        internal bool plainReadingOnly;
        // the input of the last reading has an edge of three or more triangles after the weld; its result lacks a part that is inside out (InsideOutPartLost)
        bool inputTouching, lacksInsideOut;

        // lacks the result of c, refused, at least as much as the one in Mesh? (both measured whole: the loss that led here can be that of the surface alone)
        bool left_worse(MeshRobustRepair c, DMesh3 given)
        {
            Func<Vector3d, bool> solid = MeshRobustRepairLoss.HasToBeSolid(true, Mesh);
            return c.result_loss(given, solid) >= result_loss(given, solid);
        }

        // what is wrong with the result in Mesh against the input as given: the larger of the shares of its surface and of its solid
        double result_loss(DMesh3 given, Func<Vector3d, bool> nestedSolid = null)
        {
            return MeshRobustRepairLoss.Share(given, Mesh, lost_area_tolerance(given, stage_term()), CancelF, true, nestedSolid,
                LayersCountAsLost ? 0 : MeshRobustRepairLoss.Layer * MeshRepairMetrics.LargestPartDiagonal(given));
        }
        // result_loss of the fallback's result that keep_exact_on_loss replaced, if it did
        double loss_before(DMesh3 given, Func<Vector3d, bool> nestedSolid)
        {
            return replacedResult == null ? result_loss(given, nestedSolid)
                : MeshRobustRepairLoss.Share(given, replacedResult, lost_area_tolerance(given, replacedStage), CancelF, true, nestedSolid, near_layer(given));
        }
        // the fallback's result in whose place an exact one is, and its stage_term; null: none
        DMesh3 replacedResult;
        double replacedStage;
        // the kept exact result has more than OpenSpaceMarkShare of its solid in space that the input leaves open (Losses.OpenSpaceFilled)
        bool filledOpenSpace;
        /// <summary> (tests, benchmarks) result_loss without MeshRobustRepairLoss.Layer, as before </summary>
        internal bool LayersCountAsLost;

        /// <summary> (tests, benchmarks) the copies of repeated triangles stay for the readings, as before #3654 </summary>
        internal bool KeepRepeatsForTests;

        bool apply_one_reading()
        {
            applyCache = DisableApplyCacheOnThisThread ? null : new RepairApplyCache();
            inputTouching = lacksInsideOut = false;
            // (a triangle stored twice takes the edges of its real neighbours when the input is welded. Dropped from a copy: where the input stays in Mesh, it stays as given)
            DMesh3 given = Mesh, reduced = given;
            if (FullReading && MeshRobustRepairRepeats.HasRepeats(given)) {
                reduced = new DMesh3(given);
                RepeatedTrianglesDropped = MeshRobustRepairRepeats.Drop(reduced);
                if (RepeatedTrianglesDropped > 0)
                    Mesh = reduced;
            }
            bool ok = false;
            try {
                return ok = apply_reported_inner(given);
            } finally {
                if (ok == false && ReferenceEquals(Mesh, reduced) && reduced.ShapeTimestamp == inputStamp)
                    Mesh = given;
                if (applyCache != null) {
                    ApplyCacheInvertedHits = applyCache.Inverted.Hits;
                    ApplyCacheOrientedCopyHits = applyCache.OrientedCopyHits;
                    ApplyCacheUnorientedSolidHits = applyCache.UnorientedSolidHits;
                    // (the measure of the filled space, after the readings, asks the same tree)
                    resultTree = ok && MeasureFilledSpace ? applyCache.KeptTree(Mesh) : null;
                    applyCache.Clear();
                    applyCache = null;
                }
            }
        }

        // The repair changes Mesh in place, so its steps keep copies of the input to compare with. One copy serves all that only read it, as long as Mesh is the same mesh in the same state
        DMesh3 readCopy, readCopyOf;
        int readCopyStamp, readCopyOfStamp;
        /// <summary> (tests) copies of the input that the last Apply() made for steps that only read them </summary>
        internal int ReadCopiesMade { get; private set; }
        // a copy of Mesh as it is now. Never to be changed, nor to be put into Mesh
        DMesh3 copy_to_read()
        {
            if (DisableApplyCacheOnThisThread)
                return new DMesh3(Mesh);
            check_read_copy();
            if (readCopy == null || ReferenceEquals(readCopyOf, Mesh) == false || readCopyOfStamp != Mesh.Timestamp) {
                ReadCopiesMade++;
                readCopy = new DMesh3(Mesh);
                readCopyStamp = readCopy.Timestamp;
                readCopyOf = Mesh;
                readCopyOfStamp = Mesh.Timestamp;
            }
            return readCopy;
        }
        void check_read_copy()
        {
            if (readCopy != null && readCopy.Timestamp != readCopyStamp)
                throw new InvalidOperationException("MeshRobustRepair: the copy of the input that the checks share was changed");
        }

        // the tree of the result that the last reading left in Mesh, for the measures after it; null: none. Let go before anything that needs much memory of its own
        DMeshAABBTree3 resultTree;
        // t if it is the tree of m as it is now, else null
        static DMeshAABBTree3 tree_of(DMeshAABBTree3 t, DMesh3 m)
        {
            return t != null && ReferenceEquals(t.Mesh, m) && t.IsValid ? t : null;
        }
        /// <summary> (tests) trees and answers of the volume checks that the last Apply() took for its final measures instead of computing them again </summary>
        internal int FinalTreesReused { get; private set; }
        internal bool FinalInputSolidReused { get; private set; }
        internal bool FinalVolumeIoUReused { get; private set; }
        /// <summary> (tests) this instance still holds a tree that only the Apply() before needed </summary>
        internal bool HoldsTrees { get { return inputSolid != null || rawReferenceSolid != null || resultTree != null || applyCache != null || readCopy != null; } }

        // the state of the mesh that the stages got: unchanged where Mesh still is the input
        int inputStamp;

        // given: the caller's mesh (Mesh can be a copy of it without repeated triangles)
        bool apply_reported_inner(DMesh3 given)
        {
            inputStamp = Mesh.ShapeTimestamp;
            end_phase("pre_input");
            // (#2011) the qualifying curved open sheets capped first; the lost-area report compares with the input as given
            DMesh3 lostAreaInput = MeasureLostArea || marks_lost_surface ? (ReferenceEquals(given, Mesh) ? copy_to_read() : new DMesh3(given)) : null;
            // (the repair changes the mesh in place: the lost parts are described as they are in the input, before the caps; a copy without repeated triangles has the same ids)
            DMesh3 partsInput = lostAreaInput ?? (NoLostPartCheck || MinVolumeIoU <= 0 ? null : ReferenceEquals(given, Mesh) ? copy_to_read() : new DMesh3(given));
            var partKind = new MeshRobustRepairLostPartKind(partsInput);
            // (not with RepairF or ConfigureRepair: the caller's repair stage, or its settings, own the hole filling)
            int refusedCaps = 0;
            CurvedSheetsCapped = RepairF == null && ConfigureRepair == null ? CapCurvedSheets(Mesh, out refusedCaps) : 0;
            CurvedSheetCapsRefused = refusedCaps;
            inputStamp = Mesh.ShapeTimestamp;
            end_phase("pre_cap_sheets");
            string skipped;
            List<MeshRobustRepairLostParts.Part> parts = null;
            if (NoLostPartCheck)
                skipped = "off";
            else if (MinVolumeIoU <= 0)
                skipped = "no volume checks";
            else
                parts = MeshRobustRepairLostParts.Parts(Mesh, out skipped);
            bool far = parts != null && global_scale_share(Mesh) > 0;
            end_phase("pre_parts");
            // (the capped input: the volume checks and ResultVolumeIoU read the solid the repair works on, its caps included)
            DMesh3 givenInput = measures_volume ? copy_to_read() : null;
            // (the solid the volume checks used, for ResultVolumeIoU: see OrientedReference)
            // the welded, oriented copy of the input, once for the whole Apply() (apply_core, the volume IoU and the nesting reading take it)
            givenWelded = welded_reading(Mesh, CancelF, RepeatedTrianglesDropped > 0, out inputTouching);

            givenFor = Mesh;
            givenStamp = Mesh.ShapeTimestamp;
            DMesh3 givenSolid = measures_volume ? (givenWelded != null ? oriented_copy(givenWelded) : givenInput) : null;
            end_phase("pre_reference");
            // (HollowSpacesFilled: a copy, apply_checked() may change the input in place; null without a shell that may lie inside another, the common case)
            DMesh3 hollowGiven = MeshRobustRepairHollows.HasInnerShell(givenWelded ?? Mesh) ? new DMesh3(Mesh) : null;
            DMesh3 hollowReading = hollowGiven == null ? null : givenWelded ?? hollowGiven;
            DMesh3 nestedReading, nestedUnion;
            int nested, nestedOutward;
            MeshPostRepairCleanup.NestingReadingsOutwardCached(givenWelded ?? Mesh, out nestedReading, out nestedUnion, out nested, out nestedOutward, applyCache?.Inverted);
            // (the oriented copy is the nonzero reading: the union of the shells)
            if (nested > 0 && nestedUnion != null)
                applyCache?.StoreOrientedCopy(givenWelded ?? Mesh, nestedUnion);
            end_phase("pre_nesting_refs");
            if (completing != null)
                ResultLosses = Losses.None;         // (those of the refused result: the completed one is measured again)
            bool ok = completing != null ? take_refused() : apply_checked();
            // (#2432) the time after the stages' last phase, then the final checks, each a phase of its own when it runs
            end_phase("rest");
            if (ok == false && parts != null)
                skipped = "not reached";
            LostPartCheckSkipped = skipped;
            // (#3513) bodies that the grid is too coarse for are put back, before the hollow spaces: a body that is back can have one of its own that was gone with it
            if (ok && (UsedSolidify || UsedAlphaWrap) && MinVolumeIoU > 0 && NoBodiesPutBack == false && (givenWelded ?? partsInput) != null) {
                Mesh = MeshRobustRepairLostBodies.PutBack(oriented_copy(givenWelded ?? partsInput), Mesh, CancelF, out int back, out int missing) ?? Mesh;
                BodiesPutBack += back;          // (with those of the clusters: the union is measured again, and finds them there)
                BodiesLost = missing;
                ok = CancelF() == false;
                end_phase("bodies");
            }
            MeshRobustRepairHollows.Counts? hollowCounts = null;
            // (#3248) the walls of the hollow spaces that the result fills are put back, before the check for lost parts, which asks for pieces of them too
            if (ok && hollowReading != null && NoHollowsPutBack == false) {
                DMesh3 withWalls = MeshRobustRepairHollows.WithWalls(hollowReading, hollowGiven, Mesh, CheckSelfIntersections, CancelF, out MeshRobustRepairHollows.Counts before, RepairsAWall, resolves);
                if (withWalls == null)
                    hollowCounts = before;      // (the same result: not asked again)
                HollowSpacesPutBack = withWalls != null;
                Mesh = withWalls ?? Mesh;
                // (a cancel during the step is a cancel: false, as in every stage; the result stays in Mesh)
                ok = CancelF() == false;
                end_phase("hollows");
            }
            if (ok && completing != null) {
                if (parts != null)
                    put_back_lost_parts(parts, partsInput, partKind);
                ok = CancelF() == false && (farPartInput == null || final_lost_part(farPartInput, Mesh) == false);
            }
            MeshRobustRepairLostParts.Part lost = ok ? MeshRobustRepairLostParts.FirstLost(parts, Mesh) : null;
            // (the wall of a gap at rounding level is no lost part: such a gap is counted, not refused. The reading does not have it where the weld has joined its two sides)
            var thinWalls = new List<AxisAlignedBox3d>();
            if (lost != null) {
                var gaps = new MeshRobustRepairHollows.ThinGaps(Mesh);
                DMeshAABBTree3 partsTree = null;
                lost = MeshRobustRepairLostParts.FirstLost(parts, Mesh, part => {
                    if (gaps.Contains(partsInput, part.Triangles.FindAll(partsInput.IsTriangle), out Vector3d inside) == false || Math.Abs((partsTree = partsTree ?? new DMeshAABBTree3(partsInput, true)).FastWindingNumber(inside)) > 0.5)
                        return false;
                    thinWalls.Add(part.Bounds);
                    return true;
                });
            }
            if (ok && parts != null)
                end_phase("lost_parts");
            if (lost != null) {
                MeshRobustRepairLostPartKind.Kind kind = partKind.Of(lost.Triangles, lost.Diagonal);
                string reason = kind == MeshRobustRepairLostPartKind.Kind.Open ? LostFarOpenPart : kind == MeshRobustRepairLostPartKind.Kind.Hollow ? LostHollowSpace
                    : far ? LostFarPart : LostSeparatePart;
                ResultReason = ResultReason == "" ? reason : reason + "; " + ResultReason;
                ok = false;
            }
            if (ok || ResultReason != "not repaired") {
                // (a stage flag: the pass-through of every part sets none)
                ResultPath = UsedAlphaWrap ? ResultPaths.AlphaWrap : UsedSolidify ? ResultPaths.Solidify : UsedExactResolve ? ResultPaths.ExactResolve
                    : ok && PassedThroughTriangles > 0 && wholePassedThrough ? ResultPaths.PassThrough : ResultPaths.Repair;
            }
            // (what could not be put back is refused, owner 2026-12-22)
            if (hollowReading != null && ResultPath != ResultPaths.None && Mesh.TriangleCount > 0) {
                MeshRobustRepairHollows.Counts counts = hollowCounts ?? MeshRobustRepairHollows.Count(hollowReading, hollowGiven, Mesh);
                HollowsAskedTwice = NoHollowsPutBack == false && hollowCounts == null;
                thinWalls.RemoveAll(counts.HasThin);
                HollowSpacesFilled = counts.Filled;
                ThinHollowSpacesFilled = counts.Thin;
                UnclearShellsFilled = counts.Unclear;
                if (counts.Filled > counts.Thin && RefuseFilledHollows) {
                    ResultReason = ResultReason == "" ? HollowFilled : HollowFilled + "; " + ResultReason;
                    ok = false;
                }
                end_phase("hollows_check");
            }
            HollowSpacesFilled += thinWalls.Count;
            ThinHollowSpacesFilled += thinWalls.Count;
            // (such an input with a body inside out that could not be turned: the result, solid where the winding number is positive, does not have it)
            if (ok && FullReading && givenWelded != null && (inputTouching || RepeatedTrianglesDropped > 0) && MinVolumeIoU > 0 && CancelF() == false) {
                if (lacks_inside_out(given)) {
                    lacksInsideOut = true;
                    ResultReason = ResultReason == "" ? InsideOutPartLost : InsideOutPartLost + "; " + ResultReason;
                    ok = false;
                }
                end_phase("inside_out");
            }
            if (ok && givenInput != null && measures_volume) {
                measure_result_volume(givenSolid, Mesh);
                end_phase("result_iou");
            }
            ComponentsFlippedByNesting = nested;
            // (#1566) outward shells inside others, taken for cavities: the solid differs from the union of the shells, which no reference derived the
            // same way can see
            bool nestingToCheck = ok && nestedOutward > 0 && MinVolumeIoU > 0;
            if (nestingToCheck && CancelF()) {
                ok = false;         // (a check of the result that did not run is no success)
            } else if (nestingToCheck) {
                double nestingIoU;
                var readingSolid = solid_of(nestedReading);
                var unionSolid = unoriented_solid(nestedUnion);
                // (the repair follows the nonzero rule, so the union stays: only an input whose two readings differ by more than half of the solid, a
                // hollow body whose inner wall has the wrong orientation or an insert that fills its housing, is refused, #2609)
                if (MeshRepairMetrics.VolumeIoUAtLeast(readingSolid, unionSolid, MeshRepairMetrics.NestingBound(MinVolumeIoU), out nestingIoU, useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget) == false) {
                    ResultReason = ResultReason == "" ? NestingAmbiguous : NestingAmbiguous + "; " + ResultReason;
                    ok = false;
                }
                end_phase("nesting");
            }
            // (no check after this one asks the input's solid)
            inputSolid = rawReferenceSolid = null;
            inputSolidOf = null;
            // (a cancel during the report is a cancel: false, as in every stage; the result stays in Mesh)
            if (MeasureLostArea && lostAreaInput != null && (ok || ResultPath != ResultPaths.None)) {
                if (measure_lost_area(lostAreaInput, Mesh) == false)
                    ok = false;
                end_phase("lost_area");
            }
            if (marks_lost_surface && lostAreaInput != null && (ok || ResultPath != ResultPaths.None)) {
                mark_lost_surface(lostAreaInput, Mesh);      // (a cancel ends the mark only: the result is complete, and its success does not depend on the note)
                end_phase("lost_surface");
            }
            unchangedPair = null;
            if (BodiesLost > 0)
                ResultLosses |= Losses.Body;
            if (ok == false && parts != null && ResultPath != ResultPaths.None && CancelF() == false) {
                name_lost_parts(parts, partsInput, partKind);
                end_phase("lost_parts");
            }
            return ok;
        }

        // (after a refusal only: the check itself stops at the first lost part)
        void name_lost_parts(List<MeshRobustRepairLostParts.Part> parts, DMesh3 given, MeshRobustRepairLostPartKind partKind)
        {
            var named = new List<LostPart>();
            double area = MeshMeasurements.AreaT(given, given.TriangleIndices());
            foreach (MeshRobustRepairLostParts.Part part in MeshRobustRepairLostParts.AllLost(parts, Mesh)) {
                List<int> ids = part.Triangles.FindAll(given.IsTriangle);       // (without the caps)
                MeshRobustRepairLostPartKind.Kind kind = partKind.Of(ids, part.Diagonal);
                named.Add(new LostPart() {
                    TriangleIds = ids, Open = kind == MeshRobustRepairLostPartKind.Kind.Open, Hollow = kind == MeshRobustRepairLostPartKind.Kind.Hollow,
                    AreaShare = area > 0 ? MeshMeasurements.AreaT(given, ids) / area : 0, Bounds = part.Bounds
                });
            }
            LostParts = named;
            LostPartsSearched = true;
        }

        void reset_lost_area()
        {
            UsedLostAreaTolerance = LostArea = LostAreaShare = LostAreaMaxDistance = LostOutsideArea = LostOutsideShare = double.NaN;
            if (LostTriangleIds == null || LostTriangleIds.Count > 0)
                LostTriangleIds = new List<int>();
            ThickenedSurfaceShare = double.NaN;
            LostSurfaceShare = LostOpenSurfaceShare = AddedSurfaceShare = FilledSpaceShare = double.NaN;
            LostSurfaceAttempt = LostSurfaceAttempts.None;
            SurfaceInputSolidShare = double.NaN;
            UsedSurfaceThickness = 0;
            InputWrapReason = "";
            ResultLosses = Losses.None;
            BodiesPutBack = BodiesLost = 0;
            LostParts = new LostPart[0];
            LostPartsSearched = false;
        }

        // the triangles that a repair in place left as they were (most of a large scan), for the measures of lost and added surface; null: a new surface, of which nothing is shared
        MeshRobustRepairLostArea.Unchanged unchangedPair;
        MeshRobustRepairLostArea.Unchanged unchanged_of(DMesh3 input, DMesh3 result)
        {
            if (DisableApplyCacheOnThisThread || ResultPath == ResultPaths.Solidify || ResultPath == ResultPaths.AlphaWrap)
                return null;
            if (unchangedPair == null || ReferenceEquals(unchangedPair.Input, input) == false || ReferenceEquals(unchangedPair.Result, result) == false || unchangedPair.Of(input) == null)
                unchangedPair = new MeshRobustRepairLostArea.Unchanged(input, result);
            return unchangedPair;
        }

        // MarkLostSurface, in the working frame (a share does not depend on it). Cancelled: not measured
        void mark_lost_surface(DMesh3 input, DMesh3 result)
        {
            double tol = LostSurfaceMarkTolerance * MeshRepairMetrics.LargestPartDiagonal(input);
            // (nothing to measure, or coordinates that are not finite: not marked, and LostSurfaceShare says that it was not measured)
            if (input.TriangleCount == 0 || !(tol > 0 && tol < double.PositiveInfinity))
                return;
            MeshRobustRepairLostArea.Report rep = MeshRobustRepairLostArea.Measure(input, result, tol, true, CancelF, true, Math.Max(tol, stage_term()), farthest: false, resultTree: kept_tree(result), unchanged: unchanged_of(input, result));
            if (rep == null || !(rep.InputArea > 0 && rep.InputArea < double.PositiveInfinity))
                return;
            LostSurfaceShare = (rep.LostOutsideArea - rep.MovedArea) / rep.InputArea;
            LostOpenSurfaceShare = rep.LostOpenArea / rep.InputArea;
            double solid = LostSurfaceShare - LostOpenSurfaceShare;
            if (solid > LostSurfaceMarkShare)
                ResultLosses |= Losses.OuterSurface;
            if (LostOpenSurfaceShare > LostSurfaceMarkShare)
                ResultLosses |= Losses.OpenSurface;
            // (both small, together above the limit: the larger one)
            if (LostSurfaceShare > LostSurfaceMarkShare && ResultLosses == Losses.None)
                ResultLosses |= solid >= LostOpenSurfaceShare ? Losses.OuterSurface : Losses.OpenSurface;
        }

        // MeasureLostArea (MeshRobustRepairLostArea), in the working frame: the tolerance from the stage of the result, the lengths back to the caller's
        // frame in map_back. Also for a false Apply() that leaves a result in Mesh (a lost part): there the report is the most useful. false if cancelled
        bool measure_lost_area(DMesh3 input, DMesh3 result)
        {
            if (input.TriangleCount == 0)
                return true;
            double tol = LostAreaTolerance > 0 && LostAreaTolerance < double.PositiveInfinity ? LostAreaTolerance * frameScale : 0;
            if (!(tol > 0)) {
                // the stage's term: what the stage that made the result may move the surface by
                tol = lost_area_tolerance(input, stage_term());
                // (nothing valid to derive it from, eg coordinates that are not finite: not measured, never "0 lost")
                if (!(tol > 0))
                    return true;
            }
            MeshRobustRepairLostArea.Report rep = MeshRobustRepairLostArea.Measure(input, result, tol, true, CancelF, resultTree: kept_tree(result), unchanged: unchanged_of(input, result));
            if (rep == null)
                return false;
            UsedLostAreaTolerance = tol;
            LostArea = rep.LostArea;
            LostAreaShare = rep.InputArea > 0 && rep.InputArea < double.PositiveInfinity ? rep.LostArea / rep.InputArea : double.NaN;
            LostOutsideArea = rep.LostOutsideArea;
            LostOutsideShare = rep.InputArea > 0 && rep.InputArea < double.PositiveInfinity ? rep.LostOutsideArea / rep.InputArea : double.NaN;
            LostTriangleIds = rep.LostTriangles;
            LostAreaMaxDistance = rep.MaxDistance;
            return true;
        }

        // the derived tolerance of measure_lost_area for a stage that may move the surface by stage; 0: nothing valid to derive it from. A term that is not a finite
        // number of at least 0 (NaN, infinity, negative: an invalid setting, or a diagnostic that is not set) counts as 0 and the others stand: the repair itself
        // passes such a setting on (MeshRoundingRepair rejects every edit for a bound that is not finite), and a NaN here would make every comparison "not
        // farther" and read 0 lost where walls were removed
        double lost_area_tolerance(DMesh3 input, double stage)
        {
            // the rounding bound (MeshRoundingRepair: the largest of the three terms), and the query's own error
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(input);
            double ulp = MeshRobustRepairLostArea.Ulp(Math.Max(box.Min.MaxAbs, box.Max.MaxAbs));
            double rounding = Math.Max(LostAreaTerm(RoundingMaxDisplacement * MeshRepairMetrics.LargestComponentDiagonal(input)),
                Math.Max(LostAreaTerm(RoundingUlpFactor * ulp), LostAreaTerm(RoundingAbsoluteTolerance)));
            double tol = Math.Max(stage, rounding) + LostAreaQueryUlps * LostAreaTerm(ulp);
            return tol > 0 && tol < double.PositiveInfinity ? tol : 0;
        }

        // what the stage that made the result may move the surface by (measure_lost_area): the solidify's coarse cells, or the wrap's offset
        double stage_term() { return stage_term(ResultPath); }
        double stage_term(ResultPaths path)
        {
            // (with clusters, the largest term over them, N2 of #2007: the stage objects of this instance are those of the attempt as a whole)
            if (ClusterCount > 0)
                return clusterStageTerm;
            double stage = 0;
            if (path == ResultPaths.Solidify && Solidify != null)
                stage = LostAreaTerm(2 * Solidify.UsedCellSize * Solidify.RefineFactor);
            else if (path == ResultPaths.AlphaWrap && AlphaWrap != null)
                stage = LostAreaTerm(Math.Max(2, 1 + (AlphaWrapTarget > 0 ? (WrapTargetMaxDistance >= 0.5 ? WrapTargetMaxDistance : 0.5) : 0.5)) * AlphaWrap.UsedOffset);
            return stage;
        }

        /// <summary> the query's own error in the derived tolerance of MeasureLostArea, in units in the last place of the input's largest coordinate (see LostAreaTolerance) </summary>
        internal const double LostAreaQueryUlps = 64;

        static double LostAreaTerm(double x) { return x >= 0 && x < double.PositiveInfinity ? x : 0; }

        // the volume of the final result against the input as the repair works on it (ResultVolumeIoU, ResultVolumeSamples): as given, but for the caps of
        // curved open sheets that cross a solid (CapCurvedSheets, #2011)
        void measure_result_volume(DMesh3 input, DMesh3 result)
        {
            ResultVolumeIoU = MeasuredVolumeIoU = ResultVolumeMissing = ResultVolumeExtra = double.NaN;
            if (input.TriangleCount == 0)
                return;
            // the solid that the volume checks of the last apply_core() used, if its reference was input or an exact copy of it (coreReference), as every step of building it is deterministic
            // (not that of RawInputReference)
            bool same = applyCache != null && inputSolid != null && coreReference != null && ReferenceEquals(inputSolidOf, coreReference) && coreReference.ShapeTimestamp == coreReferenceStamp
                && ReferenceEquals(inputSolid, rawReferenceSolid) == false;
            MeshRepairMetrics.SolidReference reference;
            if (same)
                reference = inputSolid;
            else {
                inputSolid = null;      // (nothing asks it again, and two of them would be in memory)
                inputSolidOf = null;
                reference = solid_of(WithoutFlatSheets(input));
            }
            FinalInputSolidReused = same;
            var resultSolid = unoriented_solid(result);
            if (MeasureResultVolumeIoU)
                ResultVolumeIoU = final_volume_iou(reference, resultSolid, same);
            if (ResultVolumeSamples > 0) {
                MeasuredVolumeIoU = MeshRepairMetrics.VolumeIoU(reference, resultSolid, out double missing, out double extra, ResultVolumeSamples, 1);
                // (no point met the solid: nothing was measured, whatever the share reads)
                if (double.IsNaN(missing))
                    MeasuredVolumeIoU = double.NaN;
                ResultVolumeMissing = double.IsNaN(MeasuredVolumeIoU) ? double.NaN : missing;
                ResultVolumeExtra = double.IsNaN(MeasuredVolumeIoU) ? double.NaN : extra;
            }
        }

        double final_volume_iou(MeshRepairMetrics.SolidReference reference, MeshRepairMetrics.SolidReference resultSolid, bool same)
        {
            double iou, atLeast = MinVolumeIoU > 0 ? MinVolumeIoU : 0.99;
            // (the same two solids, bound and seed: the last volume check has the answer)
            if (same && resultSolid.Checked != null && resultSolid.Checked.Answers(reference, atLeast, SampleCellsInVolumeCheck, SampleCellsChildBudget)) {
                FinalVolumeIoUReused = true;
                return resultSolid.Checked.IoU;
            }
            MeshRepairMetrics.VolumeIoUAtLeast(reference, resultSolid, atLeast, out iou, useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget);
            return iou;
        }

        // the tree of the result that the checks before have built, or null
        DMeshAABBTree3 kept_tree(DMesh3 result)
        {
            DMeshAABBTree3 t = tree_of(applyCache != null ? applyCache.KeptTree(result) : resultTree, result);
            if (t != null)
                FinalTreesReused++;
            return t;
        }

        bool wholePassedThrough;

        bool apply_checked()
        {
            if (passThroughOff == false)
                PassThroughFellBack = false;
            PassedThroughTriangles = 0;
            LooseTrianglesLeftOut = 0;
            wholePassedThrough = false;
            DMesh3 passed = null, rest = null;
            List<AxisAlignedBox3d> passedBoxes = null;
            // a clean input is returned as it is, whatever its parts (their boxes may meet: a cavity), unless ConfigureRepair asks for a change of a clean
            // mesh (eg MinEdgeLengthTol) or RepairF is set: #1337
            if (PassThroughCleanParts && passThroughOff == false && RepairF == null && ConfigureRepair == null && Mesh.TriangleCount > 0
                && not_clean_reason(Mesh, CheckSelfIntersections) == "") {
                PassedThroughTriangles = Mesh.TriangleCount;
                wholePassedThrough = true;
                Mesh = new DMesh3(Mesh);
                ResultReason = "";
                end_phase("pre_pass_through");
                return true;
            }
            bool split = PassThroughCleanParts && passThroughOff == false && RepairF == null && Mesh.TriangleCount > 0
                && MeshRobustRepairPassThrough.Split(Mesh, MaxFarParts, CheckSelfIntersections, out passed, out rest, out passedBoxes);
            // (every part is clean, one with a hollow too, whose two boxes meet, but ConfigureRepair asks for a change: as for one part)
            if (split && ConfigureRepair != null && (rest.TriangleCount == 0 || not_clean_reason(rest, CheckSelfIntersections) == ""))
                split = false;
            end_phase("pre_pass_through");
            if (split)
                return apply_passing_through(passed, rest, passedBoxes);
            return apply_checked_whole();
        }

        // the running attempt repairs what is left beside parts that pass through; it ended because these are loose triangles that the repair stage removed
        bool besidePassed, looseTrianglesDropped;

        // the parts that pass through are put back into the result of the others
        bool apply_passing_through(DMesh3 passed, DMesh3 rest, List<AxisAlignedBox3d> passedBoxes)
        {
            DMesh3 original = Mesh;
            int passedTriangles = passed.TriangleCount, restTriangles = rest.TriangleCount;
            bool ok;
            if (rest.TriangleCount == 0) {
                // every part is clean: nothing to repair
                wholePassedThrough = true;
                Mesh = passed;
                ok = true;
                ResultReason = "";
            } else {
                Mesh = rest;
                bool done = false;
                besidePassed = true;
                try {
                    ok = apply_checked_whole();
                    done = true;
                } finally {
                    besidePassed = false;
                    if (done == false)
                        Mesh = original;        // (an exception: the instance keeps the mesh it was given)
                }
                if (looseTrianglesDropped) {
                    // (#3824) the repair stage removed all of the others, as it does in an input repaired as a whole: the clean parts are the result
                    looseTrianglesDropped = false;
                    LooseTrianglesLeftOut = restTriangles;
                    Mesh = new DMesh3();
                    ResultReason = FallbackReason = "";
                    ok = true;
                }
                if (ok && PassThroughTestHook != null)
                    PassThroughTestHook(Mesh);
                if (MeshRobustRepairPassThrough.MeetsAny(Mesh, passedBoxes) && ok) {
                    // the result of the others grew into a passed part (the solidify and the wrap change the geometry by about a cell): as a whole
                    Mesh = original;
                    reset_outputs_keeping_attempt();
                    passThroughOff = true;
                    LooseTrianglesLeftOut = 0;
                    PassThroughFellBack = true;
                    try { return apply_checked_whole(); } finally { passThroughOff = false; }
                }
                if (ok == false && Mesh == rest)
                    Mesh = original;        // (not repaired: Mesh is not replaced)
                else {
                    // (a new mesh: the result of the others may be the Result of the solidify or the wrap, which stay as they were)
                    var union = new DMesh3(Mesh);
                    MeshEditor.Append(union, passed);
                    Mesh = union;
                }
            }
            if (rest.TriangleCount == 0 || Mesh != original) {
                PassedThroughTriangles = passedTriangles;
                if (ok) {
                    // the union is judged as a whole: the degenerate area of NotCleanReason is relative to all triangles, which a part far
                    // away from the rest can make too large (the parts are unchanged, but the union is not clean by that criterion). Then the
                    // input is repaired as a whole as before; only if that fails too, the union is returned, reported as ScaleDisparity (or
                    // the defect reason itself if the union failed a non-degenerate check)
                    string unionReason = not_clean_reason(Mesh, CheckSelfIntersections);
                    if (unionReason != "") {
                        DMesh3 union = Mesh;
                        Mesh = original;
                        reset_outputs_keeping_attempt();
                        passThroughOff = true;
                        int leftOut = LooseTrianglesLeftOut;
                        LooseTrianglesLeftOut = 0;
                        PassThroughFellBack = true;
                        bool wholeOk;
                        try { wholeOk = apply_checked_whole(); } finally { passThroughOff = false; }
                        if (wholeOk) {
                            PassedThroughTriangles = 0;
                            return true;
                        }
                        Mesh = union;       // (the diagnostics are those of the failed repair as a whole)
                        PassedThroughTriangles = passedTriangles;
                        LooseTrianglesLeftOut = leftOut;
                        ResultReason = unionReason == "degenerate triangles" ? ScaleDisparity : unionReason;
                        return false;
                    }
                }
            }
            return ok;
        }

        bool apply_checked_whole()
        {
            // (a repair as a whole after a per-cluster one, eg the fallback of the pass-through: its reports are not those of this attempt)
            ClusterCount = 0;
            Clusters = NoClusters;
            ClusterStop = ClusterStops.None;
            ClusterWork = 0;
            clusterStageTerm = 0;
            BodiesPutBack = 0;
            // (ClusterCountedWork is kept: it bounds the clusters of the whole Apply(), also across the pass-through's fallback; reset per Apply())
            coreInput = null;
            bool ok = apply_checked_whole_once();
            DMesh3 input = coreInput;
            coreInput = null;
            if (ok || looseTrianglesDropped || NoClusterRepair || input == null || CancelF())
                return ok;
            // (#1930) refused or failed as a whole: the clusters one by one
            List<DMesh3> clusters = MeshRobustRepairClusters.Split(input);
            if (clusters == null)
                return ok;
            end_phase("rest");
            ok = apply_clusters(clusters, input);
            end_phase("clusters");
            return ok;
        }

        /// <summary>
        /// What a cluster of the per-cluster repair gave (#1930; see Clusters): its stage, reasons and size. Read only
        /// </summary>
        public sealed class ClusterReport
        {
            /// <summary> the repair of the cluster returned true (as Apply() of the cluster alone, in the working frame of the whole input) </summary>
            public bool Repaired { get; internal set; }
            /// <summary> the stage that made the cluster's result (MeshRobustRepair.ResultPath of its repair) </summary>
            public ResultPaths ResultPath { get; internal set; }
            /// <summary> MeshRobustRepair.ResultReason of the cluster's repair ("" if repaired clean) </summary>
            public string ResultReason { get; internal set; } = "";
            /// <summary> MeshRobustRepair.SolidifyReason of the cluster's repair ("" if no solidify ran or its result was clean) </summary>
            public string SolidifyReason { get; internal set; } = "";
            /// <summary> MeshRobustRepair.WrapReason of the cluster's repair ("" if no wrap was refused or failed) </summary>
            public string WrapReason { get; internal set; } = "";
            /// <summary> triangles of the cluster in the input </summary>
            public int InputTriangles { get; internal set; }
            /// <summary> triangles of the cluster's result </summary>
            public int ResultTriangles { get; internal set; }
        }

        static readonly IReadOnlyList<ClusterReport> NoClusters = new ClusterReport[0];
        /// <summary>
        /// Per-cluster repair (#1930, see the class comment): ClusterCount is the number of clusters whose union is the result (0: the input was
        /// repaired as a whole, every member means what it always meant, or the per-cluster attempt stopped: ClusterStop). Clusters reports each
        /// cluster tried (also those of an attempt that stopped). With clusters, ResultPath is the most demanding stage over them and
        /// UsedExactResolve / UsedSolidify / UsedAlphaWrap / UsedInput are set if a cluster used it, while Solidify, AlphaWrap, SolidifyReason,
        /// WrapReason, FallbackReason and the other diagnostics stay those of the attempt as a whole (why it was split): Solidify.Result is then not
        /// the result (Mesh is). MeasureLostArea takes the largest stage term over the clusters. Cost: the attempt as a whole plus the clusters'
        /// repairs, each as Apply() of the cluster alone; a cluster can be split again (where its pass-through takes the parts that linked it, so
        /// with fewer components at each level), and each level can run the stages as a whole up to 3 times (the attempt, the pass-through's
        /// fallback, the clusters'), so the cap bounds the work of the clusters of one level
        /// </summary>
        public int ClusterCount { get; private set; }
        /// <summary> the clusters of the last per-cluster repair (see ClusterCount); empty if none was tried </summary>
        public IReadOnlyList<ClusterReport> Clusters { get; private set; } = NoClusters;

        /// <summary> why the last per-cluster repair did not give the result (see ClusterStop) </summary>
        public enum ClusterStops
        {
            /// <summary> none tried, or the clusters' union is the result </summary>
            None,
            /// <summary> a cluster was not repaired (the last of Clusters) </summary>
            ClusterNotRepaired,
            /// <summary> a cluster's result reaches the box of another cluster's input or result (the union would overlap) </summary>
            Overlap,
            /// <summary> a cluster's result has triangles below the degenerate area of NotCleanReason relative to the whole input (clean by its own) </summary>
            DegenerateInScene,
            /// <summary> the union is not clean by NotCleanReason </summary>
            UnionNotClean,
            /// <summary>
            /// the work of the clusters is above its bound: the predicted work above MaxClusterWork (not tried), or the work counted after a cluster
            /// above MaxClusterCountedWork (stopped there), or the wrap of a cluster stopped because its result would be above it (the points of the
            /// wrap are capped by what is left of the bound, see MaxClusterCountedWork)
            /// </summary>
            WorkCap,
            /// <summary> cancelled (CancelF) during the clusters </summary>
            Cancelled
        }
        /// <summary>
        /// Why the last per-cluster repair (#1930) did not give the result: None if none was tried or it did. On every other value the outcome of
        /// the repair as a whole stays (Mesh, ResultReason, the stage flags), ClusterCount is 0, and Clusters lists the clusters repaired so far
        /// </summary>
        public ClusterStops ClusterStop { get; private set; }
        /// <summary>
        /// (tests) the predicted work of the last per-cluster repair: the clusters' surface cells at SolidifyResolution, sum over the clusters of
        /// SolidifyResolution^2 times area / diagonal^2 (deterministic; 0 if none was tried)
        /// </summary>
        internal double ClusterWork { get; private set; }
        /// <summary>
        /// the pre-check of the per-cluster repair (#1930, decided by the coordinator from the numbers of PR #2007): clusters whose predicted work
        /// (ClusterWork) is above this are not tried (the bound during the clusters is MaxClusterCountedWork). About 30 to 55 microseconds per cell for solid parts (open boxes and spheres at resolution 32
        /// to 128), so about 8 to 14 s; thin parts cost far more per predicted cell (plates 20 to 35 times), which the counted work bounds
        /// </summary>
        internal const double MaxClusterWork = 262144;
        /// <summary>
        /// The bound of the per-cluster repair on counted work, not on time (#1930): after each cluster, its solidify's winding number octree nodes
        /// (each evaluated or copied: independent of the thread schedule, unlike WindingEvaluations, which they otherwise track) plus 10 per
        /// triangle of its result (100 if the result is the exact resolve's or the repair stage's) and the counted work of its own clusters are
        /// added, deterministic integer counts in cluster order, summed over the Apply() (also across the fallback of the pass-through);
        /// above this the attempt stops after that cluster (WorkCap; the overshoot is at most that one cluster's repair, the cost of repairing the
        /// part alone). Measured 2.1 to 10.1 microseconds per unit across open boxes, spheres, thin plates and mixes (PR #2007), so about 1.3 to 6 s
        /// plus that one cluster. The wrap of a cluster does not run to the end above it: it stops at the Steiner points that its result needs to
        /// be above what is left (at least 1.8 result triangles per point, 10 units each: 18 per point), so the overshoot of a wrap is small and its simplification is
        /// not run; a raw wrap above the bound that the simplification would have brought under it is stopped too (WrapWorkCap)
        /// </summary>
        internal const long MaxClusterCountedWork = 600000;
        /// <summary> (tests) MaxClusterCountedWork, lowered by a test to reach it with few clusters </summary>
        internal long MaxClusterCountedWorkForTests = MaxClusterCountedWork;
        /// <summary> (tests) the work counted by the last per-cluster repair (see MaxClusterCountedWork; 0 if none was tried) </summary>
        internal long ClusterCountedWork { get; private set; }
        // The counted work this instance may spend, as a cluster of a per-cluster repair: what is left of the bound when the cluster starts
        // (long.MaxValue: no bound, an Apply() on its own). The wrap of the cluster stops once its result must be above it (wrap_point_cap)
        long wrapWorkBudget = long.MaxValue;
        // the wrap of the last attempt stopped at the Steiner point cap that wrapWorkBudget gives (WrapWorkCap); the instance is no repair
        bool wrapWorkStopped;
        /// <summary> (tests) the wrap of the last attempt stopped on the cluster's counted work budget (see MaxClusterCountedWork) </summary>
        internal bool WrapWorkStopped { get { return wrapWorkStopped; } }
        /// <summary> (tests) a limit on the wrap's Steiner points as MeshAlphaWrap.MaxSteinerPoints (not a work stop) </summary>
        internal int MaxWrapSteinerPointsForTests = int.MaxValue;
        /// <summary> ResultReason and WrapReason of a cluster whose wrap stopped because its result would be above the counted work bound </summary>
        internal const string WrapWorkCap = "wrap stopped: its result is above the counted work bound of the per-cluster repair";
        // Result triangles of a wrap are about 2 per Steiner point (the points are its vertices: 1.95 to 2.0 measured on spheres, open spheres and
        // plates at several alphas), counted at 10 each (counted_work). The cap on Steiner points that keeps a wrap within the budget left after
        // the solidify's nodes, at 18 units per point (a ratio of 1.8 triangles per point, below every measured one) so that a wrap whose raw
        // result fits the budget is never stopped; the wrap that needs more is stopped at it (MaxSteinerPoints, status PointLimitReached)
        // instead of run to the end, simplified and then discarded by the bound (a raw result above the budget that the simplification would
        // bring under it is stopped too). int.MaxValue: no cap
        const long UnitsPerCappedPoint = 18;
        // the counted work the attempts before this retry spent (the refused run and the earlier retries): the retry has only what is left of the budget
        long retryPriorWork;
        /// <summary> (tests) the budget of the counted work as a cluster of a per-cluster repair gets it (long.MaxValue: none) </summary>
        internal long WrapWorkBudgetForTests { get { return wrapWorkBudget; } set { wrapWorkBudget = value; } }
        internal int wrap_point_cap()
        {
            if (wrapWorkBudget == long.MaxValue)
                return int.MaxValue;
            long left = wrapWorkBudget - ClusterCountedWork - retryPriorWork - (Solidify != null ? Solidify.WindingNodes : 0);
            return (int)Math.Max(0, Math.Min(int.MaxValue, left / UnitsPerCappedPoint));
        }

        // the work this instance counted in its last Apply() (see MaxClusterCountedWork): its solidify's winding octree nodes, per triangle of its
        // result 10 (100 where the result is the exact resolve's or the repair stage's: measured 87 to 150 ms for 110 to 220 result triangles of a
        // #1930 plate part, 40 to 124 microseconds per unit at 10, 4 to 12 at 100, in the range of the solidify's), and the work of its own clusters
        internal long counted_work()
        {
            long perTriangle = ResultPath == ResultPaths.ExactResolve || ResultPath == ResultPaths.Repair ? 100 : 10;
            return (Solidify != null ? Solidify.WindingNodes : 0) + perTriangle * Mesh.TriangleCount + ClusterCountedWork + RetryCountedWork;
        }
        /// <summary> (tests) the pass-through is off for the current attempt (the fallback as a whole of apply_passing_through) </summary>
        internal bool PassThroughOffForTests { get { return passThroughOff; } set { passThroughOff = value; } }
        /// <summary> (tests) the stages as a whole (with the per-cluster repair), as the pass-through's fallback runs them </summary>
        internal bool ApplyCheckedWholeForTests() { return apply_checked_whole(); }
        /// <summary> (tests) called with each cluster's instance after its repair </summary>
        internal Action<MeshRobustRepair> ClusterInstanceTestHook;
        // the largest stage term (see measure_lost_area) over the clusters of a per-cluster result
        double clusterStageTerm;
        /// <summary> (tests: the stages and guards of the repair as a whole) Apply() without the per-cluster repair </summary>
        internal bool NoClusterRepair;
        // the input of the last apply_core (its copy before the repair stage changed Mesh)
        internal DMesh3 coreInput;

        // a copy of this instance for a cluster: the same settings and working frame, fresh outputs (no list or timer shared with this one). Its own
        // per-cluster repair stays on, as for the cluster alone: a cluster is one cluster, it splits again only where the pass-through of its clean
        // parts takes the parts that linked it, so each level has fewer components and the recursion ends
        internal MeshRobustRepair cluster_instance(DMesh3 cluster)
        {
            var c = (MeshRobustRepair)MemberwiseClone();
            c.Mesh = cluster;
            c.passThroughOff = false;
            c.besidePassed = c.looseTrianglesDropped = false;
            c.MeasureResultVolumeIoU = false;       // (measured on the union by this instance)
            c.ResultVolumeSamples = 0;
            c.MeasureLostArea = false;
            c.MarkLostSurface = false;
            c.RepairLostSurface = false;
            c.ResolveLostParts = false;
            c.MeasureAddedSurface = false;
            c.MeasureFilledSpace = false;
            c.WrapInput = InputWraps.None;
            c.LostTriangleIds = new List<int>();
            c.ExactResolveSelfIntersections = new List<int>();
            c.ExactRoundingEdits = new List<Index2i>();
            c.PhaseMilliseconds = new Dictionary<string, long>();
            c.VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>();
            c.asGivenCandidates = new List<AsGivenCandidate>();
            c.phase_timer = new Stopwatch();
            c.inputSolid = null;
            c.inputSolidOf = null;
            c.coreReference = null;
            c.resultTree = null;
            c.applyCache = null;
            c.reset_apply_state();
            return c;
        }

        // each cluster repaired as Apply() would repair it alone (apply_reported, in this working frame); true with the union in Mesh if every one is
        bool apply_clusters(List<DMesh3> clusters, DMesh3 input)
        {
            ClusterStop = ClusterStops.None;
            // the predicted work, deterministic: the clusters' surface cells at SolidifyResolution (see MaxClusterWork)
            ClusterWork = MeshRobustRepairClusters.PredictedWork(clusters, SolidifyResolution);
            if (!(ClusterWork <= MaxClusterWork)) {
                ClusterStop = ClusterStops.WorkCap;
                return false;
            }
            AxisAlignedBox3d scene = MeshRepairMetrics.TriangleBounds(input);
            var inputBoxes = new List<AxisAlignedBox3d>(clusters.Count);
            foreach (DMesh3 cluster in clusters)
                inputBoxes.Add(MeshRepairMetrics.TriangleBounds(cluster));
            var reports = new List<ClusterReport>(clusters.Count);
            var results = new List<MeshRobustRepair>(clusters.Count);
            var resultBoxes = new List<AxisAlignedBox3d>();
            double stageTerm = 0, stageBefore = 0;
            for (int i = 0; i < clusters.Count; ++i) {
                int tris = clusters[i].TriangleCount;
                MeshRobustRepair c = cluster_instance(clusters[i]);
                c.wrapWorkBudget = MaxClusterCountedWorkForTests - ClusterCountedWork;
                c.plainReadingOnly = FullReading == false;
                bool ok = c.apply_reported();
                ClusterInstanceTestHook?.Invoke(c);
                reports.Add(new ClusterReport() { Repaired = ok, ResultPath = c.ResultPath, ResultReason = c.ResultReason, SolidifyReason = c.SolidifyReason,
                    WrapReason = c.WrapReason, InputTriangles = tris, ResultTriangles = c.Mesh.TriangleCount });
                Clusters = reports;
                // a cluster that is not repaired, a result that reaches another cluster (its input or result: the union would overlap, which no
                // check of the union sees with CheckSelfIntersections off), or one with triangles degenerate by the scene's diagonal (the union
                // would not be clean by NotCleanReason): the outcome of the whole stays, at the cost of the clusters so far
                ClusterStops stop = CancelF() ? ClusterStops.Cancelled : c.wrapWorkStopped ? ClusterStops.WorkCap : ok == false ? ClusterStops.ClusterNotRepaired : ClusterStops.None;
                // the counted work (deterministic integer counts, in cluster order): above the cap, the attempt stops after this cluster
                // (a cluster whose wrap stopped at the cap counts its input's triangles: its result was not made)
                ClusterCountedWork += c.counted_work();
                if (stop == ClusterStops.None && ClusterCountedWork > MaxClusterCountedWorkForTests)
                    stop = ClusterStops.WorkCap;
                if (stop == ClusterStops.None) {
                    var others = new List<AxisAlignedBox3d>(resultBoxes);
                    for (int j = 0; j < inputBoxes.Count; ++j)
                        if (j != i) others.Add(inputBoxes[j]);
                    if (MeshRobustRepairPassThrough.MeetsAny(c.Mesh, others))
                        stop = ClusterStops.Overlap;
                    else if (has_degenerate_triangles(c.Mesh, scene))
                        stop = ClusterStops.DegenerateInScene;
                }
                if (stop != ClusterStops.None) {
                    ClusterStop = stop;
                    return false;       // (the outcome of the whole stays: Mesh, reasons, flags)
                }
                int[] componentOf;
                resultBoxes.AddRange(MeshRepairMetrics.ComponentBoxes(c.Mesh, out componentOf));
                stageTerm = Math.Max(stageTerm, c.stage_term());
                stageBefore = Math.Max(stageBefore, c.replacedResult == null ? c.stage_term() : c.replacedStage);
                results.Add(c);
            }
            var union = new DMesh3();
            foreach (MeshRobustRepair c in results)
                MeshEditor.Append(union, c.Mesh);
            // the union is judged as a whole (eg the degenerate area of NotCleanReason, relative to all triangles); not clean: the outcome of the whole
            if (NotCleanReason(union, CheckSelfIntersections) != "") {
                ClusterStop = ClusterStops.UnionNotClean;
                return false;
            }
            Mesh = union;
            ClusterCount = clusters.Count;
            clusterStageTerm = stageTerm;
            replacedResult = null;
            if (results.Exists(c => c.replacedResult != null)) {
                replacedResult = new DMesh3();
                foreach (MeshRobustRepair c in results)
                    MeshEditor.Append(replacedResult, c.replacedResult ?? c.Mesh);
                replacedStage = stageBefore;
            }
            UsedExactResolve = UsedSolidify = UsedAlphaWrap = UsedInput = AcceptedAsGiven = ExactKeptOnLoss = filledOpenSpace = ResolvedOpenInput = false;
            double worstShare = double.NaN;       // (of the clusters alone: the attempt as a whole is replaced)
            foreach (MeshRobustRepair c in results) {
                UsedExactResolve |= c.UsedExactResolve;
                UsedSolidify |= c.UsedSolidify;
                UsedAlphaWrap |= c.UsedAlphaWrap;
                UsedInput |= c.UsedInput;
                AcceptedAsGiven |= c.AcceptedAsGiven;
                ExactKeptOnLoss |= c.ExactKeptOnLoss;
                filledOpenSpace |= c.filledOpenSpace;
                ResolvedOpenInput |= c.ResolvedOpenInput;
                BodiesPutBack += c.BodiesPutBack;
                if (c.WrapMissingVolumeShare > worstShare || double.IsNaN(worstShare))
                    worstShare = c.WrapMissingVolumeShare;
            }
            WrapMissingVolumeShare = worstShare;
            ResultReason = "";
            return true;
        }

        bool apply_checked_whole_once()
        {
            bool ok;
            sceneLimits = false;
            raisedResult = null;
            lostPartCheckedInput = null;
            lostPartCheckedMesh = null;
            lostPartCheckedStamp = 0;
            try {
                ok = keep_exact_on_loss(apply_core());
                if (ok && AfterApplyCoreTestHook != null)
                    AfterApplyCoreTestHook(Mesh);
                // components far apart compared to their size: a closed part of the input that is not in the result is not repaired
                // (never a silent loss with true: the owner's rule for far parts, #425). The result stays in Mesh.
                // Skips repeating the check when apply_core already verified lost_part on this exact (lostPartInput, Mesh, ShapeTimestamp).
                if (ok && lostPartInput != null) {
                    if (applyCache != null && ReferenceEquals(lostPartCheckedInput, lostPartInput)
                        && ReferenceEquals(lostPartCheckedMesh, Mesh) && lostPartCheckedStamp == Mesh.ShapeTimestamp) {
                        ApplyCacheSkippedSecondLostPart++;
                    } else if (final_lost_part(lostPartInput, Mesh)) {
                        ResultReason = LostFarPart;
                        ok = false;
                        if (WrapLostPartRetry && UsedAlphaWrap && retry_wrap_coarser())
                            ok = true;
                    }
                }
                else if (ok == false && UsedAlphaWrap && ResultReason == WrapMissingVolume && retry_wrap_coarser())
                    ok = true;
            } finally {
                asGivenCandidates.Clear();
                lostPartInput = null;
                raisedResult = null;
                lostPartCheckedInput = null;
                lostPartCheckedMesh = null;
                lostPartCheckedStamp = 0;
                wrapGuardInput = null;
                wrapEntry = null;
            }
            return ok;
        }

        // WrapLostPartRetry: the wrap stage again (the stages before it are carried over, #3104) with alpha and offset x2, then x4, after the final lost-part check refused an alpha wrap. True with
        // the first retry whose result passes the check (ResultReason empty, WrapAlphaEscalation the factor), taken over by adopt_retry; otherwise false and
        // this instance is untouched (the retries ran on copies)
        // (tests: ForceLostPartForTests(UsedAlpha of the wrap, 0 for another result) true makes the final check refuse that result, whatever its solid)
        internal Func<double, bool> ForceLostPartForTests;
        bool final_lost_part(DMesh3 input, DMesh3 res)
        {
            bool lost = lost_part(input, res);
            if (ForceLostPartForTests != null && ForceLostPartForTests(AlphaWrap != null && UsedAlphaWrap ? AlphaWrap.UsedAlpha : 0))
                lost = true;
            return lost;
        }

        // a copy of this instance for one retry (the settings, the given reference and the working frame of this one; fresh outputs, lists, timer and
        // cached state): the retries run on copies, so that a retry that does not pass, or is cancelled, leaves this instance exactly as the final
        // check refused it (the outcome without the option)
        MeshRobustRepair retry_instance(DMesh3 original, bool wasGiven, int factor)
        {
            var c = (MeshRobustRepair)MemberwiseClone();
            c.Mesh = new DMesh3(original);
            c.applyCache = applyCache == null ? null : new RepairApplyCache();
            c.applyCache?.CopyMeshEntries(original, c.Mesh);
            if (wasGiven) {
                c.givenFor = c.Mesh;
                c.givenStamp = c.Mesh.ShapeTimestamp;
            }
            c.LostTriangleIds = new List<int>();
            c.ExactResolveSelfIntersections = new List<int>();
            c.ExactRoundingEdits = new List<Index2i>();
            c.PhaseMilliseconds = new Dictionary<string, long>();
            c.VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>();
            c.asGivenCandidates = new List<AsGivenCandidate>();
            c.phase_timer = new Stopwatch();
            c.inputSolid = null;
            c.inputSolidOf = null;
            c.coreReference = null;
            c.lostFarRejected = false;
            c.lostPartInput = null;
            c.raisedResult = null;
            c.lostPartCheckedInput = null;
            c.lostPartCheckedMesh = null;
            c.lostPartCheckedStamp = 0;
            c.rawReferenceMesh = c.rawReferenceFor = null;
            c.LostPartCallsRun = 0;
            c.RetryCountedWork = 0;
            c.retryPriorWork = retryPriorWork + counted_work() - ClusterCountedWork;
            c.reset_outputs();
            c.wrapAlphaScale = factor;
            return c;
        }

        /// <summary> (tests) a retry of WrapLostPartRetry runs all stages again, as before the carry-over of #3104 (the oracle of the carry-over's tests) </summary>
        internal bool RetryRerunStagesForTests;

        // a copy of this instance for one retry that runs the wrap stage alone: the outputs of the stages before it (repair, exact resolve, solidify and
        // their checks, which do not depend on alpha) are those of the first attempt, which a rerun reproduces (deterministic); the outputs of the wrap
        // stage and of the checks after it are fresh. Isolation as retry_instance: the copy has its own mesh, lists, timer and phases
        MeshRobustRepair carried_instance(DMesh3 original, bool wasGiven, int factor)
        {
            var c = (MeshRobustRepair)MemberwiseClone();
            c.Mesh = new DMesh3(original);
            c.applyCache = applyCache == null ? null : new RepairApplyCache();
            c.applyCache?.CopyMeshEntries(original, c.Mesh);
            if (wasGiven) {
                c.givenFor = c.Mesh;
                c.givenStamp = c.Mesh.ShapeTimestamp;
            }
            c.LostTriangleIds = new List<int>(LostTriangleIds);
            c.ExactResolveSelfIntersections = new List<int>(ExactResolveSelfIntersections);
            c.ExactRoundingEdits = new List<Index2i>(ExactRoundingEdits);
            c.VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>(VolumeCheckStats);
            c.asGivenCandidates = new List<AsGivenCandidate>();
            c.PhaseMilliseconds = new Dictionary<string, long>();
            c.phase_timer = Stopwatch.StartNew();      // (the wrap stage's first end_phase reads it)
            c.lostPartInput = wrapEntry.LostPartInput;
            c.lostPartCheckedInput = null;
            c.lostPartCheckedMesh = null;
            c.lostPartCheckedStamp = 0;
            c.LostPartCallsRun = 0;
            c.RetryCountedWork = 0;
            // (the first attempt's solidify nodes are in counted_work() and in the Solidify the copy holds, which the cap subtracts again: counted once, as the solidify ran once)
            c.retryPriorWork = retryPriorWork + counted_work() - ClusterCountedWork - (Solidify != null ? Solidify.WindingNodes : 0);
            c.UsedAlphaWrap = false;
            c.WrapFilledLoops = c.WrapFillCandidateLoops = 0;
            c.AlphaWrapTriangles = 0;
            c.AlphaWrapCoarsening = 1;
            c.AlphaWrapSimplified = false;
            c.AlphaWrapTarget = c.AlphaWrapTargetReached = 0;
            c.AlphaWrapTargetLimit = "";
            c.AlphaWrapSharpFeaturesApplied = false;
            c.AlphaWrapQualityImproved = false;
            c.AlphaWrapMinAngleDegrees = c.AlphaWrapMaxAngleDegrees = c.AlphaWrapShareAbove170 = double.NaN;
            c.AlphaWrap = null;
            c.WrapReason = "";
            c.wrapWorkStopped = false;
            c.WrapAlphaEscalation = 1;
            c.WrapMissingVolumeShare = double.NaN;
            c.ResultReason = "not repaired";
            c.wrapAlphaScale = factor;
            return c;
        }

        // this instance takes the outputs and state of a retry that passed (every field of the copy but the ones that belong to the run as a whole)
        // phasePrefix: before the names of the retry's phases
        void adopt_retry(MeshRobustRepair c, string phasePrefix)
        {
            var phases = PhaseMilliseconds;
            var timer = phase_timer;
            var cache = applyCache;
            var givenF = givenFor;
            var givenS = givenStamp;
            var givenW = givenWelded;
            int calls = LostPartCallsRun + c.LostPartCallsRun;
            long work = RetryCountedWork;
            long prior = retryPriorWork;
            foreach (var kv in c.PhaseMilliseconds)
                add_phase(phasePrefix + kv.Key, kv.Value);
            c.PhaseMilliseconds = phases;
            c.phase_timer = timer;
            c.applyCache = cache;
            c.givenFor = givenF;
            c.givenStamp = givenS;
            c.givenWelded = givenW;
            c.LostPartCallsRun = calls;
            c.RetryCountedWork = work;
            c.retryPriorWork = prior;
            c.wrapAlphaScale = 1;
            copy_fields(c);
        }

        // this instance takes the outputs and state of c, a copy that ran on its own (apply_reported); the phases are those of both
        void take_over(MeshRobustRepair c)
        {
            var phases = PhaseMilliseconds;
            var timer = phase_timer;
            c.PhaseMilliseconds = phases;
            c.phase_timer = timer;
            copy_fields(c);
        }

        void copy_fields(MeshRobustRepair c)
        {
            foreach (System.Reflection.FieldInfo f in typeof(MeshRobustRepair).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public))
                f.SetValue(this, f.GetValue(c));
        }

        /// <summary> (tests) called with each retry's instance before it runs </summary>
        internal Action<MeshRobustRepair> RetryInstanceTestHook;

        // the work the retries counted (counted_work of each run, kept or not: the cluster budget pays for them)
        internal long RetryCountedWork { get; private set; }

        bool retry_wrap_coarser()
        {
            bool wasGiven = coreInputWasGiven;
            DMesh3 original = coreInput;       // (apply_core's copy of its input: every attempt starts from it, as the first one did)
            if (original == null)
                return false;
            foreach (int factor in new[] { 2, 4 }) {
                if (CancelF())
                    return false;
                // (the alpha-independent stages are carried over: only the wrap stage runs again; RetryRerunStagesForTests runs all of them, as before #3104)
                bool carry = wrapEntry != null && RetryRerunStagesForTests == false;
                MeshRobustRepair c = carry ? carried_instance(original, wasGiven, factor) : retry_instance(original, wasGiven, factor);
                RetryInstanceTestHook?.Invoke(c);
                bool again = carry ? c.wrap_stage(wrapEntry.Input, wrapEntry.SolidifyFrom, wrapEntry.Reference, wrapEntry.SolidifyParts) == true : c.apply_core();
                bool passed = again && c.UsedAlphaWrap && c.CancelF() == false && (c.lostPartInput == null || c.final_lost_part(c.lostPartInput, c.Mesh) == false);
                if (passed) {
                    c.WrapAlphaEscalation = factor;
                    c.ResultReason = "";
                    adopt_retry(c, "retry" + factor + "_");
                    return true;
                }
                // (a retry that is kept counts as the result; a carried one did not run the solidify again: its nodes are counted once, with the first attempt)
                RetryCountedWork += c.counted_work() - ClusterCountedWork - (carry && c.Solidify != null ? c.Solidify.WindingNodes : 0);
            }
            return false;
        }

        // the outputs for the stages to run again on the whole input: the phases of the attempt before are kept as "attempt1_" + name (#2427), the
        // time since their last phase (the check that decided the fallback) as "attempt1_fallback_check"; the pre_ steps before the split stay
        void reset_outputs_keeping_attempt()
        {
            end_phase("fallback_check");
            var before = new Dictionary<string, long>(PhaseMilliseconds);
            reset_outputs();
            foreach (var kv in before) {
                // (the steps before the pass-through run once: they keep their names)
                bool once = kv.Key == "pre_input" || kv.Key == "pre_cap_sheets" || kv.Key == "pre_parts" || kv.Key == "pre_reference"
                    || kv.Key == "pre_nesting_refs" || kv.Key == "pre_pass_through";
                add_phase(once ? kv.Key : "attempt1_" + kv.Key, kv.Value);
            }
        }

        void reset_outputs()
        {
            WrapAlphaEscalation = 1;
            UsedSolidify = SolidifyResolved = stoppedBeforeNewSurface = false;
            LostPartsPutBack = 0;
            WrapMissingVolumeShare = double.NaN;
            ResultReason = "not repaired";
            UsedInput = false;
            AcceptedAsGiven = false;
            ExactKeptOnLoss = filledOpenSpace = false;
            replacedResult = null;
            replacedStage = 0;
            ResolvedOpenInput = false;
            UsedAlphaWrap = false;
            WrapFilledLoops = WrapFillCandidateLoops = 0;
            AlphaWrapTriangles = 0;
            AlphaWrapCoarsening = 1;
            AlphaWrapSimplified = false;
            AlphaWrapTarget = AlphaWrapTargetReached = 0;
            AlphaWrapTargetLimit = "";
            AlphaWrapSharpFeaturesApplied = false;
            AlphaWrapQualityImproved = false;
            AlphaWrapMinAngleDegrees = AlphaWrapMaxAngleDegrees = AlphaWrapShareAbove170 = double.NaN;
            SolidifyReason = "";
            Solidify = null;
            AlphaWrap = null;
            WrapReason = "";
            UsedExactResolve = false;
            wrapWorkStopped = false;
            ExactResolveReason = "";
            scaleOnly = null;
            MaxScaleErosionShare = 0;
            ScaleRetry = false;
            notClosedFrom = null;
            TopologyChanged = false;
            GenusBefore = GenusAfter = double.NaN;
            ExactResolveRoundsUsed = 0;
            ExactResolvePrecomputedSelfPairsUsed = 0;
            ThinComponentsRemoved = 0;
            ThinComponentsArea = 0;
            provenance = null;
            provenanceOf = null;
            ExactResolveSelfIntersections.Clear();
            ExactRoundingEdits.Clear();
            ExactResolveRounding = SeparatedRounding = null;
            FallbackReason = "";
            RepairVolumeIoU = double.NaN;
            VolumeChecksRun = 0;
            VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>();
            PhaseMilliseconds.Clear();
        }

        // the input of apply_core (the rest that goes through the stages, with PassThroughCleanParts) if its components lie so far apart that a triangle of one is below the degenerate
        // area of all triangles (global_scale_share > 0), null otherwise: only then are parts checked for loss
        DMesh3 lostPartInput;
        // the welded, oriented copy of the input of apply_core (reference; the input itself if it needs no welding; with PassThroughCleanParts the
        // rest that goes through the stages) if MinVolumeIoU > 0, whatever its scale disparity: the alpha wrap of such an input of 2 to
        // MaxFarParts components that lie far apart (far_apart_parts) is checked against the largest component (wrap_too_coarse, #1813).
        // Counted on the copy the wrap is built from, not on a raw soup (every triangle on its own vertices, hundreds of components). Only the wrap guard reads it
        DMesh3 wrapGuardInput;
        // the input of the last Apply() has far parts (see lostPartInput; independent of MinVolumeIoU): the cleanups are relative to the largest component
        bool farParts;
        // the diagonal of the largest part (MeshRepairMetrics.LargestPartDiagonal) relative to that of all triangles, of the last attempt's input
        double partShare = 1;
        internal const double MinPartShare = 1e-4;
        /// <summary> (tests) partShare of the last Apply(); NaN while the exact step runs with the limits of the scene </summary>
        internal double PartShare { get { return partShareRaised ? double.NaN : partShare; } }
        /// <summary> (tests) the last Apply() treated the input as having far parts (relative cleanups and tolerances) </summary>
        internal bool FarPartsHandled { get { return farParts; } }
        const int MaxFarParts = 64;
        static bool few_parts(DMesh3 mesh)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            return comps.Count <= MaxFarParts;
        }
        // 2 to MaxFarParts connected components: a scene of parts (one component has no other part to be far from, more is a soup)
        internal static bool several_parts(DMesh3 mesh)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            return comps.Count >= 2 && comps.Count <= MaxFarParts;
        }
        // the ratio of the diagonal of all triangles to the largest component's diagonal above which the parts of an input lie far apart for the wrap
        // guard (#1813): the default wrap (alpha 1/300 + offset 1/3000 of the full diagonal) exceeds WrapMaxResolutionShare (5 %) of the largest part
        // from a ratio of about 13.6 (0.05 / 0.00367); 13 as in the comment of WrapMaxResolutionShare. The boxes' diagonals change under rotation by up to
        // sqrt(3), so a decision near this ratio can depend on the frame
        const double FarPartsDiagonalRatio = 13;
        // the parts of the input lie far apart: 2 to MaxFarParts components and the ratio above FarPartsDiagonalRatio. Written as !(ratio <= limit), so
        // that a NaN or infinite diagonal counts as far apart (the guard then runs, and refuses a wrap it cannot judge): the safe side
        internal static bool far_apart_parts(DMesh3 mesh)
        {
            if (several_parts(mesh) == false)
                return false;
            double largest = MeshRepairMetrics.LargestComponentDiagonal(mesh);
            double all = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            return !(all <= FarPartsDiagonalRatio * largest);
        }
        // a resolve was rejected for a lost part in the last Apply(): the repair stage collapsed it (its cleanups are relative to the
        // diagonal of all triangles), so the retry relative to the largest component starts from the input
        internal bool lostFarRejected;
        /// <summary> (tests) the repair as before the far part handling: no cleanups relative to the largest component, no early lost part checks, so that the final one is reached </summary>
        internal bool BypassEarlyLostPartChecks;

        // does the (welded) input have a closed component that is inward (negative volume) next to at least one other component: a cavity of the input
        // (a body that encloses it, closed or not, is not required), which the repair stage turns outward
        static bool has_inward_closed_part(DMesh3 reference)
        {
            var cc = new MeshConnectedComponents(reference);
            cc.FindConnectedT();
            if (cc.Count < 2)
                return false;
            foreach (var comp in cc.Components) {
                bool closed = true;
                foreach (int t in comp.Indices) {
                    Index3i te = reference.GetTriEdges(t);
                    if (reference.IsBoundaryEdge(te.a) || reference.IsBoundaryEdge(te.b) || reference.IsBoundaryEdge(te.c)) { closed = false; break; }
                }
                if (closed && MeshMeasurements.VolumeArea(reference, comp.Indices, reference.GetVertex).x < 0)
                    return true;
            }
            return false;
        }

        // the limits of apply_core relative to the diagonal of the scene, as for one part (partShare stays 1)
        bool sceneLimits;
        // No exact result with the limits relative to the largest part: all stages again from the same input with the limits relative to the scene, before the
        // approximate stages (a crack that only the longer lengths close would otherwise go to them, or be refused). So a result that is not exact is
        // the one of the scene's limits. On a copy, as the retries of the wrap; true if it succeeded, its outputs are taken over either way
        bool apply_core_with_scene_limits(DMesh3 input)
        {
            MeshRobustRepair c = retry_instance(input, coreInputWasGiven, 1);
            c.sceneLimits = true;
            List<AsGivenCandidate> refused = asGivenCandidates;
            bool ok = c.apply_core();
            take_over_scene_limits(c);
            asGivenCandidates.InsertRange(0, refused);     // (for keep_exact_on_loss, which asks each the same questions: those with the finer limits may lack less)
            return ok;
        }

        void take_over_scene_limits(MeshRobustRepair c)
        {
            // (the phases of the attempt before become "partlimits_" + name; the pre_ steps before the stages stay)
            foreach (string name in new List<string>(PhaseMilliseconds.Keys)) {
                if (name.StartsWith("pre_", StringComparison.Ordinal) || name.StartsWith("attempt1_", StringComparison.Ordinal))
                    continue;
                add_phase("partlimits_" + name, PhaseMilliseconds[name]);
                PhaseMilliseconds.Remove(name);
            }
            adopt_retry(c, "");
            phase_timer.Restart();     // (the time of the copy is in its phases)
        }

        // a separate part of the input is not in res: what the checks at the end of Apply() refuse
        bool misses_a_part(DMesh3 input, DMesh3 res)
        {
            return (lostPartInput != null && lost_part(lostPartInput, res))
                || (NoLostPartCheck == false && MeshRobustRepairLostParts.FirstLost(MeshRobustRepairLostParts.Parts(input), res) != null);
        }

        // A clean result res of the limits of the part. They remove less than those of the scene, but what follows (the resolve, hole fills) can still lose a thin
        // part that the longer collapses would have kept. So where a part of the input lost some of its solid (MeshRobustRepairPartSamples) or is missing, the same
        // stages also run with every length relative to the scene. res stands only where they succeed too and keep no part better; otherwise their outcome is taken
        // (true; ok: what apply_core returns), so what they refuse is not accepted damaged. always: also where nothing was seen to be lost (the second exact run,
        // partShareRaised, which removes small triangles by the limit of the scene). True with ok false if cancelled
        bool scene_limits_decide(DMesh3 input, DMesh3 res, bool always, out bool ok)
        {
            ok = false;
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(input, CancelF);
            int[] kept = samples?.Kept(res, CancelF);
            if (kept == null)
                return true;
            // (or a part that the checks at the end of Apply() would refuse)
            bool missing = misses_a_part(input, res);
            end_phase("part_solid");
            if (always == false && missing == false && samples.FirstWorse(kept, samples.Count) < 0)
                return false;
            MeshRobustRepair c = retry_instance(input, coreInputWasGiven, 1);
            c.sceneLimits = true;
            bool sceneOk = c.apply_core();
            if (CancelF())
                return true;
            bool stands = missing == false && sceneOk && c.misses_a_part(input, c.Mesh) == false;
            if (stands) {
                int[] keptThere = samples.Kept(c.Mesh, CancelF);
                if (keptThere == null)
                    return true;
                stands = samples.FirstWorse(kept, keptThere) < 0;
            }
            if (stands == false) {
                take_over_scene_limits(c);
                ok = sceneOk;
                return true;
            }
            foreach (var kv in c.PhaseMilliseconds)
                add_phase("scenelimits_" + kv.Key, kv.Value);
            LostPartCallsRun += c.LostPartCallsRun;
            RetryCountedWork += c.counted_work() - ClusterCountedWork;
            phase_timer.Restart();
            return false;
        }

        bool apply_core()
        {
            DMesh3 input = copy_to_read();
            applyCache?.CopyMeshEntries(Mesh, input);
            wrapEntry = null;
            coreInput = input;
            coreInputWasGiven = givenFor == Mesh && givenStamp == Mesh.ShapeTimestamp;
            // the input's solid for the volume checks and the fallbacks: an oriented, welded copy if the input is unwelded or its triangles
            // disagree in orientation (#1548), else the input itself
            // (the welded copy of apply_reported, if Mesh is still the mesh it took it from; a pass-through of parts repairs another mesh)
            DMesh3 reference = (givenFor == Mesh && givenStamp == Mesh.ShapeTimestamp)
                ? (givenWelded != null ? oriented_copy(givenWelded) : input) : oriented_reading(input) ?? input;
            // (final_volume_iou takes the solid of this reference, if it is that of the input as given)
            coreReference = coreInputWasGiven ? reference : null;
            coreReferenceStamp = reference.ShapeTimestamp;
            // (RawInputReference: the checks against this attempt's reference judge against this attempt's own input copy; a pass-through of parts
            // repairs another mesh, the repaired rest, which is judged against its own copy, not the whole input)
            rawReferenceSolid = null;
            rawReferenceMesh = RawInputReference && MinVolumeIoU > 0 ? input : null;
            rawReferenceFor = reference;
            bool disparity = global_scale_share(input) > 0;
            // far parts for the repair stage and the first resolve: few closed components (a cracked or unwelded surface, a soup, has many
            // open pieces that are no separate parts: its tolerances stay relative to the whole)
            farParts = disparity && BypassEarlyLostPartChecks == false && input.IsClosed() && few_parts(input);
            if (MinVolumeIoU > 0 && disparity)
                farPartInput = lostPartInput = input;
            // the share of the scene's diagonal that its largest part has (1: one part): the lengths by which the cleanups may move or remove surface
            // are fractions of the part, not of the empty space between parts
            double wholeDiagonal = MeshRepairMetrics.TriangleBounds(input).DiagonalLength, partDiagonal = MeshRepairMetrics.LargestPartDiagonal(input);
            // (beyond MinPartShare the degenerate area of NotCleanReason, relative to all triangles, covers the triangles of the parts themselves: no repair of
            // them can be clean, and the retry relative to the largest component, ScaleDisparity and the lost part checks decide as before)
            // (sceneLimits: every length relative to the scene, the last attempt)
            partShare = sceneLimits == false && partDiagonal < wholeDiagonal && partDiagonal >= MinPartShare * wholeDiagonal ? partDiagonal / wholeDiagonal : 1;
            if (MinVolumeIoU > 0)
                wrapGuardInput = reference;
            end_phase("pre_core");
            DMesh3 result;
            if (RepairF != null) {
                result = RepairF(Mesh);
            } else {
                var repair = new MeshAutoRepair(Mesh) { PostRepairCleanup = true, KeepIntersectingFills = true, InvertedCache = applyCache?.Inverted };
                ConfigureRepair?.Invoke(repair);
                if (frameScale != 1) {
                    // lengths the caller set are in its units: into the frame (a default value stays the default, which is relative)
                    if (repair.ToleranceMode == MeshAutoRepair.ToleranceModes.Absolute || repair.RepairTolerance != MathUtil.ZeroTolerancef)
                        repair.RepairTolerance *= frameScale;
                    if (repair.ToleranceMode == MeshAutoRepair.ToleranceModes.Absolute || repair.MinEdgeLengthTol != 0.0001)
                        repair.MinEdgeLengthTol *= frameScale;
                    if (!double.IsNaN(repair.CleanupReferenceDiagonal) && !double.IsInfinity(repair.CleanupReferenceDiagonal))
                        repair.CleanupReferenceDiagonal *= frameScale;
                }
                if (farParts) {
                    // the tolerances of the repair are fractions of the diagonal of all triangles (capped by the median edge): with parts far
                    // apart that is far larger than the parts, whose edges are then collapsed as short. Relative to the largest component
                    // (after ConfigureRepair: the final fractions are scaled; an absolute tolerance or ToleranceModes.Absolute stays as set)
                    double largest = MeshRepairMetrics.LargestComponentDiagonal(Mesh), all = MeshRepairMetrics.TriangleBounds(Mesh).DiagonalLength;
                    if (double.IsNaN(repair.CleanupReferenceDiagonal))
                        repair.CleanupReferenceDiagonal = largest;
                    if (largest > 0 && all > largest) {
                        repair.RelativeRepairTolerance *= largest / all;
                        repair.RelativeMinEdgeLength *= largest / all;
                    }
                } else if (partShare < 1) {
                    // (not the merge distance: it closes the cracks of a part, and 1e-8 of the scene moves no wall by more than that)
                    repair.RelativeMinEdgeLength *= partShare;
                    repair.CleanupDisplacementDiagonal = partDiagonal;
                }
                repair.Apply();
                result = repair.Mesh;
            }
            end_phase("repair");
            if (CancelF())
                return false;
            // (#2609) the repair stage orients every closed component outward, which turns a cavity of the input (an inward shell inside an outward one) into an
            // outward shell inside another, and the nonzero rule merges those: the orientation evidence is the input's. A result whose components do not
            // follow the input's solid is oriented by it (only for an input with an inward closed component next to another part, whatever encloses
            // it, an open body too; and only if a component is reversed by it)
            if (result != null && result.TriangleCount > 0 && reference.TriangleCount > 0
                && has_inward_closed_part((givenFor == Mesh && givenStamp == Mesh.ShapeTimestamp ? givenWelded : null) ?? input)) {
                DMesh3 byInput = oriented_by_reference_cached(result, reference, out int reversedByInput);
                if (reversedByInput > 0)
                    result = byInput;
                end_phase("repair_orient");
            }
            FallbackReason = not_clean_reason(result, CheckSelfIntersections);
            end_phase("check");
            DMesh3 solidifyFrom = result;
            bool uncleanVolumePending = false;
            if (FallbackReason == "") {
                // (NaN: the input has no solid to compare with, accepted)
                string differs = volume_check(reference, result, out RepairVolumeIoU);
                if (differs != "")
                    refused_by_reading(null, result, 0, 0);
                // components far apart: the repair stage's cleanups (relative to all triangles) may have collapsed a part, which the
                // volume check does not see; the input is resolved instead
                if (differs == "" && lostPartInput != null && BypassEarlyLostPartChecks == false) {
                    if (lost_part(reference, result)) {
                        differs = PartsLostFarReason;
                    } else {
                        lostPartCheckedInput = reference;
                        lostPartCheckedMesh = result;
                        lostPartCheckedStamp = result.ShapeTimestamp;
                    }
                }
                if (differs != "") {
                    FallbackReason = differs;
                    solidifyFrom = reference;
                }
                end_phase("volume");
            } else if (result.TriangleCount == 0) {
                // (#3824) the fallbacks would make a body of a loose triangle
                if (besidePassed && MeshRobustRepairPassThrough.AreLooseTriangles(input)) {
                    looseTrianglesDropped = true;
                    return false;
                }
                solidifyFrom = reference;
            } else if (ExactResolve == false || input.TriangleCount == 0) {
                // (an empty input: the check sends the fallbacks to it, and Apply() stops below, as before)
                unclean_result_volume(reference, result, ref solidifyFrom);
            } else {
                // with ExactResolve, the volume of an unclean result is checked only if its exact resolve fails: a
                // successful one replaces UsedInput and RepairVolumeIoU, and solidifyFrom is not used. The check, and
                // so its outputs, are the same as if it had run here
                uncleanVolumePending = true;
            }
            UsedInput = solidifyFrom == reference;
            if (FallbackReason == "") {
                if (partShare < 1 && scene_limits_decide(input, result, false, out bool sceneOk))
                    return sceneOk;
                Mesh = result;
                ResultReason = "";
                return true;
            }
            if (solidifyFrom.TriangleCount == 0)
                return false;
            if (ExactResolve) {
                // the repair result first, also when it lost volume (UsedInput): its resolve is checked against the
                // input's volume, and resolving keeps the repaired geometry
                DMesh3 exact = null;
                if (result.TriangleCount > 0) {
                    // a clean result whose volume differs resolves to its own solid again: skip to the next try
                    bool cleanButDiffers = FallbackReason == VolumeDiffers || FallbackReason == PartsLost || FallbackReason == PartsLostFarReason;
                    if (cleanButDiffers == false)
                        exact = resolve_exactly(result, reference, false);
                    // its volume may differ (or a part be lost) only because components are oriented differently from
                    // the input (eg a nested part taken for a cavity): then resolve it again, oriented by the input's
                    // solid, if that orientation differs at all
                    if (exact == null && (cleanButDiffers || ExactResolveReason == VolumeDiffers || ExactResolveReason == PartsLost || ExactResolveReason == PartsLostFarReason) && CancelF() == false)
                        exact = resolve_exactly(result, reference, true);
                }
                bool fromResult = exact != null;
                if (exact == null && uncleanVolumePending) {
                    end_phase("exact");
                    unclean_result_volume(reference, result, ref solidifyFrom);
                    UsedInput = solidifyFrom == reference;
                }
                // then the input itself (a clean result whose volume differs, or an unclean one that lost volume)
                if (exact == null && solidifyFrom != result && CancelF() == false) {
                    string reason = ExactResolveReason;
                    exact = resolve_exactly(solidifyFrom, reference, false);
                    if (exact == null && reason != "")
                        ExactResolveReason = reason + "; input: " + ExactResolveReason;
                }
                // components far apart compared to their size: the degenerate area of NotCleanReason (relative to the
                // diagonal of all triangles) also covers real triangles, and the cleanups above collapse them. Once
                // more, with the cleanups relative to the largest component (only where the resolves above failed, so a
                // result they accept is unchanged)
                if (exact == null && CancelF() == false) {
                    DMesh3 from = solidifyFrom != result || result.TriangleCount == 0 ? solidifyFrom : result;
                    if (lostFarRejected)
                        from = reference;
                    MaxScaleErosionShare = global_scale_share(from);
                    if (MaxScaleErosionShare > 0 && from != notClosedFrom) {
                        ScaleRetry = true;
                        string reason = ExactResolveReason;
                        exact = resolve_exactly(from, reference, false, true);
                        if (exact == null)
                            ExactResolveReason = reason + "; relative to the largest component: " + ExactResolveReason;
                        else
                            fromResult = from == result;
                    }
                }
                end_phase("exact");
                if (CancelF())
                    return false;
                if (exact != null) {
                    if (partShare < 1 && scene_limits_decide(input, exact, ReferenceEquals(exact, raisedResult), out bool sceneOk))
                        return sceneOk;
                    if ((ResolveOpenInputs || resolvesLostParts) && MinVolumeIoU > 0) {
                        DMesh3 fuller = resolve_with_more_surface(input, fromResult ? result : solidifyFrom, reference, exact);
                        end_phase("open");
                        if (CancelF())
                            return false;
                        ResolvedOpenInput = fuller != null;
                        exact = fuller ?? exact;
                    }
                    Mesh = exact;
                    UsedExactResolve = true;
                    UsedInput = !fromResult;
                    ResultReason = "";
                    return true;
                }
                if (partShare < 1)
                    return apply_core_with_scene_limits(input);
                // resolved, and clean but for the degenerate area of NotCleanReason, which components far apart make
                // too large: not repaired (NotCleanReason rejects it), but the resolved mesh is returned, not the
                // solidify's or the wrap's, which cannot keep the parts at that scale
                if (scaleOnly != null) {
                    Mesh = scaleOnly;
                    UsedExactResolve = true;
                    UsedInput = scaleOnlyFromInput;
                    ThinComponentsRemoved = scaleOnlyThin;
                    ThinComponentsArea = scaleOnlyThinArea;
                    ResultReason = ScaleDisparity;
                    TopologyChanged = false;
                    GenusBefore = GenusAfter = double.NaN;
                    return false;
                }
                // the topology outputs describe the returned mesh only (a rejection stays in ExactResolveReason)
                TopologyChanged = false;
                GenusBefore = GenusAfter = double.NaN;
            }
            if (partShare < 1 && CancelF() == false)
                return apply_core_with_scene_limits(input);
            if (accept_as_given(input, reference))
                return true;
            if (CancelF())
                return false;
            if (ResolveOpenInputs && ExactResolve && MinVolumeIoU > 0 && resolve_open_input(input, result, reference))
                return true;
            if (CancelF())
                return false;
            if (stopBeforeSolidify || NewSurfaceFallback == false) {
                stoppedBeforeNewSurface = NewSurfaceFallback == false;
                return false;
            }
            bool solidified = false;
            if (SkipSolidifyForTests) {
                Solidify = null;
                SolidifyReason = "solidify skipped (tests)";
                end_phase("solidify");
                if (CancelF())
                    return false;
            } else {
                // a self-intersecting contour is discarded for the alpha wrap: stop the solidify before its
                // post-processing (which rarely removes them), finish it only if the wrap fails
                bool wrapOnSelfIntersections = CheckSelfIntersections && AlphaWrapFallback;
                Solidify = new MeshWindingNumberSolidify(solidifyFrom) {
                    GridResolution = SolidifyResolution, Adaptive = true, CancelF = CancelF, StopIfSelfIntersecting = wrapOnSelfIntersections,
                    NestingCheck = false,       // (the repair judges the nesting itself, ComponentsFlippedByNesting)
                    RetryOnSelfIntersections = false,   // (#2665: the repair judges the contour itself and reads its own unclean reasons; unchanged here)
                    SkipFinalGapCheck = true    // (the repair does not read HiddenGapEdges / HiddenWallEdges)
                };
                solidified = Solidify.Compute() && Solidify.Result != null && Solidify.Result.TriangleCount > 0;
                end_phase("solidify");
                foreach (var kv in Solidify.PhaseMilliseconds) PhaseMilliseconds["solidify." + kv.Key] = kv.Value;
                if (CancelF())
                    return false;
                if (solidified == false)
                    SolidifyReason = "solidify failed";
                else if (Solidify.StoppedOnSelfIntersections)
                    SolidifyReason = "self-intersections";
                else
                    SolidifyReason = NotCleanReason(Solidify.Result, CheckSelfIntersections);
            }
            // (#1882) a part of the input that the grid does not resolve (the grid is sized from the box of all triangles), replaced by a blob or a speck
            string guardSkipped = "no volume checks";
            MeshRobustRepairSolidifyGuard.Input solidifyParts = MinVolumeIoU > 0 ? MeshRobustRepairSolidifyGuard.Parts(solidifyFrom, out guardSkipped) : null;
            PartGuardSkipped = guardSkipped;
            guardParts = solidifyParts;
            bool solidifyCoarse = solidified && solidify_too_coarse(solidifyParts);
            end_phase("solidify.check");
            if (SolidifyReason != "" && AlphaWrapFallback) {
                // (the state the wrap stage needs, kept for the retries of WrapLostPartRetry: they run this stage alone, with the alpha-independent stages above carried over)
                if (WrapLostPartRetry || RefuseWrapMissingVolume)
                    wrapEntry = new WrapEntry() { Input = input, SolidifyFrom = solidifyFrom, Reference = reference, SolidifyParts = solidifyParts, LostPartInput = lostPartInput };
                bool? wrapped = wrap_stage(input, solidifyFrom, reference, solidifyParts);
                if (wrapped.HasValue)
                    return wrapped.Value;
            }
            if (solidified == false || CancelF())
                return false;
            if (Solidify.StoppedOnSelfIntersections) {
                // the wrap failed: the solidify result after all, post-processed as usual
                Solidify.FinishPostProcess();
                foreach (var kv in Solidify.PhaseMilliseconds) PhaseMilliseconds["solidify." + kv.Key] = kv.Value;
                end_phase("solidify.finish");
                if (CancelF() || Solidify.Result == null || Solidify.Result.TriangleCount == 0)
                    return false;
                SolidifyReason = NotCleanReason(Solidify.Result, CheckSelfIntersections);
                solidifyCoarse = solidify_too_coarse(solidifyParts);
            }
            Mesh = Solidify.Result;
            UsedSolidify = true;
            ResultReason = SolidifyReason;
            // a part replaced by a blob or a speck, or an unclean solidify result (eg self-intersections when the wrap is off, failed, or
            // rejected), is not a clean repair (#2733): return false, keeping the result in Mesh and the reason in ResultReason
            return solidifyCoarse == false && ResultReason == "";
        }

        // what the alpha wrap stage reads from the stages before it (input of apply_core, the solid the fallbacks start from, the reference, the per-part guard's parts)
        // (the meshes are shared by the retries and the first attempt: the wrap stage must treat them as read-only; a test hashes them across the retries)
        sealed class WrapEntry
        {
            public DMesh3 Input, SolidifyFrom, Reference, LostPartInput;
            public MeshRobustRepairSolidifyGuard.Input SolidifyParts;
        }
        WrapEntry wrapEntry;

        // (tests: how often the per-part guard judged a wrap; a carried retry must run it with the first attempt's parts, as a rerun does)
        internal int SolidifyGuardRunsForTests;
        bool solidify_guard_refuses(MeshRobustRepairSolidifyGuard.Input parts)
        {
            ++SolidifyGuardRunsForTests;
            return MeshRobustRepairSolidifyGuard.TooCoarse(parts, AlphaWrap.Result, AlphaWrap.UsedAlpha);
        }

        // the alpha wrap stage of apply_core (fill, wrap, guards, simplify, checks): true or false when it decides the result (Mesh and the reasons set as
        // before), null when the wrap is not taken and the solidify result decides
        bool? wrap_stage(DMesh3 input, DMesh3 solidifyFrom, DMesh3 reference, MeshRobustRepairSolidifyGuard.Input solidifyParts)
        {
            double smallAlpha = 0, smallOffset = 0;
            if (SmallInputWrapTriangles > 0 && input.TriangleCount < SmallInputWrapTriangles && solidifyFrom.TriangleCount < SmallInputWrapTriangles && lostPartInput == null)
                small_input_wrap(solidifyFrom, out smallAlpha, out smallOffset);
            if (wrapAlphaScale != 1) { smallAlpha *= wrapAlphaScale; smallOffset *= wrapAlphaScale; }
            double relativeAlpha = WrapRelativeAlpha / wrapAlphaScale, relativeOffset = WrapRelativeOffset / wrapAlphaScale;
            // the short boundary loops of the welded input are holes of a surface meant to be closed: filled, so that the alpha ball does not
            // pass them and wrap both sides of the sheet (#1542, #1575). Not copied if there is none
            DMesh3 wrapFrom = solidifyFrom;
            WrapFilledLoops = WrapFillCandidateLoops = 0;
            if (WrapFillLoopAlphas > 0) {
                double nominalAlpha = smallAlpha > 0 ? smallAlpha : WrapRelativeAlpha > 0 ? MeshRepairMetrics.TriangleBounds(solidifyFrom).DiagonalLength / relativeAlpha : 0;
                DMesh3 filledCopy = RobustRepairWrapHoleFill.Fill(solidifyFrom, nominalAlpha, WrapFillLoopAlphas, CancelF, out WrapFilledLoops, out WrapFillCandidateLoops);
                end_phase("wrap.fill");
                if (CancelF())
                    return false;
                if (filledCopy != null)
                    wrapFrom = filledCopy;
            }
            AlphaWrap = new MeshAlphaWrap(wrapFrom) { RelativeAlpha = relativeAlpha, RelativeOffset = relativeOffset, Alpha = smallAlpha, Offset = smallOffset, CancelF = CancelF,
                MaxEstimatedTriangles = WrapMaxEstimatedTriangles, MaxAlphaCoarsening = WrapMaxAlphaCoarsening, TwoPassBudget = WrapTwoPassBudget, GuardNarrowPassages = WrapGuardNarrowPassages,
                MaxThreads = WrapMaxThreads };
            int pointCap = wrap_point_cap();
            AlphaWrap.MaxSteinerPoints = Math.Min(AlphaWrap.MaxSteinerPoints, MaxWrapSteinerPointsForTests);
            bool capped = pointCap < AlphaWrap.MaxSteinerPoints;
            if (capped)
                AlphaWrap.MaxSteinerPoints = pointCap;
            AlphaWrap.Compute();
            AlphaWrapCoarsening = AlphaWrap.AlphaCoarsening;
            end_phase("wrap");
            if (capped && AlphaWrap.Status == MeshAlphaWrap.WrapStatus.PointLimitReached) {
                // (the wrap needs more points than the bound allows: its result is above the bound, whatever the simplification does)
                wrapWorkStopped = true;
                WrapReason = ResultReason = WrapWorkCap;
                return false;
            }
            // (PointLimitReached: less detail, same guarantees)
            if ((AlphaWrap.Status == MeshAlphaWrap.WrapStatus.Success || AlphaWrap.Status == MeshAlphaWrap.WrapStatus.PointLimitReached)
                && AlphaWrap.Result != null && AlphaWrap.Result.TriangleCount > 0) {
                // components far apart compared to their size: the wrap is one global alpha, and a result with surface far from the input (one
                // blob over the separated parts, which encloses the parts: the lost-part check cannot see it) is not a repair of it. The
                // solidify result is taken instead, and judged as always
                // (#1813: also for an input of 2 or more parts below the disparity of lostPartInput: the wrap's alpha is a share of the diagonal of
                // all triangles, which is far above a part where the parts lie far apart, also if no triangle is below the degenerate area)
                DMesh3 guardInput = lostPartInput ?? wrapGuardInput;
                if (guardInput != null && (lostPartInput != null ? few_parts(guardInput) : far_apart_parts(guardInput))
                    && wrap_too_coarse(guardInput, AlphaWrap.UsedAlpha + AlphaWrap.UsedOffset))
                    WrapReason = WrapTooCoarse;
                // (#1882, #1930) the same per-part guard as for the solidify, with alpha for the cell: a part below about 16 alpha that the wrap
                // replaces by a blob (also for more than MaxFarParts components, where the guard above does not run)
                else if (solidifyParts != null && solidify_guard_refuses(solidifyParts))
                    WrapReason = WrapPartNotKept;
                else {
                AlphaWrapTriangles = AlphaWrap.Result.TriangleCount;
                DMesh3 raw = AlphaWrap.Result;
                if (RefuseWrapMissingVolume) {
                    // (before the simplification, the longest step: a refused wrap does not pay for it)
                    WrapMissingVolumeShare = MeshRobustRepairWrapVolume.MissingShare(input, reference, raw);
                    end_phase("wrap.volume");
                    if (CancelF())
                        return false;
                    if (WrapMissingVolumeShare > MeshRobustRepairWrapVolume.MaxMissingShare) {
                        Mesh = raw;
                        UsedAlphaWrap = true;
                        WrapReason = ResultReason = WrapMissingVolume;
                        return false;
                    }
                }
                if (AlphaWrapSharpFeatures) {
                    var features = new AlphaWrapFeaturePass(new DMesh3(raw, true), wrapFrom, AlphaWrap.UsedAlpha, AlphaWrap.UsedOffset) {
                        CancelF = CancelF, VarifoldCreases = AlphaWrapSharpFeaturesOnSoups, MaxThreads = WrapMaxThreads };
                    ConfigureWrapFeatures?.Invoke(features);
                    bool computed = features.Compute();
                    end_phase("wrap.features");
                    if (!computed || CancelF())
                        return false;
                    if (features.TotalChanges > 0) {
                        raw = new DMesh3(features.Mesh, true);
                        AlphaWrapSharpFeaturesApplied = true;
                    }
                }
                DMesh3 wrapped = raw;
                int target = WrapTargetTriangles > 0 ? WrapTargetTriangles
                    : WrapTargetFactor > 0 ? (int)Math.Min(int.MaxValue, Math.Max(1.0, Math.Ceiling(WrapTargetFactor * input.TriangleCount))) : 0;
                if (SimplifyAlphaWrap) {
                    wrapped = simplify_wrap(raw, AlphaWrap.UsedOffset, wrapFrom) ?? raw;
                    end_phase("wrap.simplify");
                    if (CancelF())
                        return false;
                }
                string targetLimit = "";
                if (target > 0) {
                    AlphaWrapTarget = target;
                    if (wrapped == raw) {
                        if (raw.TriangleCount > target)
                            targetLimit = TargetLimitNotSimplified;
                    }
                    else if (wrapped.TriangleCount > target) {
                        DMesh3 reduced = ReduceToTarget(wrapped, raw, target, (WrapTargetMaxDistance >= 0.5 ? WrapTargetMaxDistance : 0.5) * AlphaWrap.UsedOffset, CheckSelfIntersections, CancelF, wrapFrom);
                        end_phase("wrap.target");
                        if (CancelF())
                            return false;
                        if (reduced == null)
                            targetLimit = TargetLimitNotCertified;
                        else {
                            wrapped = reduced;
                            if (wrapped.TriangleCount > target)
                                targetLimit = TargetLimitDistance;
                        }
                    }
                }
                if (AlphaWrapQualityPass && wrapped != raw) {
                    DMesh3 improved = ImproveWrapQuality(wrapped, raw, 0.5 * AlphaWrap.UsedOffset, CheckSelfIntersections, CancelF,
                        (p) => { DefaultWrapQuality(p); p.KeepClearOf = new DMeshAABBTree3(wrapFrom, true); ConfigureWrapQuality?.Invoke(p); });
                    end_phase("wrap.quality");
                    if (CancelF())
                        return false;
                    if (improved != null) {
                        wrapped = improved;
                        AlphaWrapQualityImproved = true;
                    }
                }
                AlphaWrapSimplified = wrapped != raw;
                if (target > 0) {
                    AlphaWrapTargetReached = wrapped.TriangleCount;
                    AlphaWrapTargetLimit = targetLimit == "" && wrapped.TriangleCount > target ? TargetLimitQualityPass : targetLimit;
                }
                Mesh = wrapped;
                UsedAlphaWrap = true;
                angle_stats(wrapped, out AlphaWrapMinAngleDegrees, out AlphaWrapMaxAngleDegrees, out AlphaWrapShareAbove170);
                AfterAlphaWrapTestHook?.Invoke(wrapped);
                // (#2733) Apply() returns true only when NotCleanReason(Mesh, CheckSelfIntersections) is empty
                string wrapClean = not_clean_reason(wrapped, CheckSelfIntersections);
                if (wrapClean != "") {
                    WrapReason = wrapClean;
                    ResultReason = wrapClean;
                    return false;
                }
                // a wrap of both sides of a surface that is no solid (an open sheet, holes the fill did not close) is a thin shell around it: a
                // clean mesh, but no repair of the input (#1575). Detected, not repaired: the shell stays in Mesh
                if (is_thin_shell(wrapped, AlphaWrap.UsedOffset, wrapFrom, reference)) {
                    ResultReason = ThinShellWrap;
                    return false;
                }
                ResultReason = "";
                return true;
                }
            } else
                WrapReason = AlphaWrap.Status + (AlphaWrap.Error != null ? ": " + AlphaWrap.Error : "");
            return null;
        }


        // the cell the per-part guard judges a solidify result with: the coarse cell (with local refinement only the cells around thin walls and gaps
        // have UsedCellSize, the rest RefineFactor times it; as the stage term of measure_lost_area)
        internal static double guard_cell(MeshWindingNumberSolidify solidify)
        {
            return solidify.UsedCellSize * solidify.RefineFactor;
        }

        // the solidify result does not keep a part of its input that its grid does not resolve (MeshRobustRepairSolidifyGuard); SolidifyReason then
        // starts with SolidifyTooCoarse, so the wrap runs (AlphaWrapFallback)
        bool solidify_too_coarse(MeshRobustRepairSolidifyGuard.Input parts)
        {
            if (parts == null || MeshRobustRepairSolidifyGuard.TooCoarse(parts, Solidify.Result, guard_cell(Solidify)) == false)
                return false;
            if (SolidifyReason.StartsWith(SolidifyTooCoarse, StringComparison.Ordinal) == false)
                SolidifyReason = SolidifyReason == "" ? SolidifyTooCoarse : SolidifyTooCoarse + "; " + SolidifyReason;
            return true;
        }

        /// <summary>
        /// WrapReason when the alpha wrap is not taken because it does not keep a part of the input that is small against alpha (#1882, #1930): the
        /// guard of SolidifyTooCoarse with alpha for the cell size (a part whose diagonal spans fewer than 16 alpha: its volume in the wrap differs from
        /// its own by more than 25 %, or the wrap merges it with another part). Then the solidify result is judged as when the wrap fails (Apply() is
        /// true only if the finished solidify is clean and not coarse; otherwise false with ResultReason = SolidifyReason). Only with MinVolumeIoU &gt; 0; for 2 parts or more and up to 4096 components (the WrapTooCoarse guard stops at 64, and runs only above
        /// the ratio 13)
        /// </summary>
        public const string WrapPartNotKept = "wrap rejected: a part of the input that is small against alpha is merged with another part or its volume is not kept";
        /// <summary>
        /// SolidifyReason (and ResultReason, if neither the wrap is taken) when the solidify result does not keep a part of the input that its grid
        /// does not resolve (#1882): the grid is sized from the box of all triangles, so where parts lie far apart a cell can be as large as a small
        /// part, which the solidify replaces by a blob or a speck. Judged per separable part whose diagonal spans fewer than 16 coarse cells (UsedCellSize
        /// times RefineFactor): its volume in the result differs from its own by more than 25 % (plus, for an open part, how far the closure of its
        /// openings can move its volume), or a component of the result has surface at it and at another part (merged). Up to 4096 components. The alpha wrap runs then, as for an unclean solidify
        /// result (its own guard, WrapTooCoarse, may refuse it); if it is not taken, Apply() is false with the solidify result in Mesh. Any unclean
        /// reason of the solidify result follows after "; ". Only with MinVolumeIoU &gt; 0
        /// </summary>
        public const string SolidifyTooCoarse = "solidify rejected: a part of the input is not resolved by the grid (parts far apart compared to their size) and its volume is not kept";

        const string VolumeDiffers = "volume differs from the input", PartsLost = "parts of the input lost";
        /// <summary> WrapReason when the alpha wrap of an input with far parts is too coarse for its largest component and is not taken </summary>
        public const string WrapTooCoarse = "wrap rejected: alpha and offset are not small against the largest component (components far apart compared to their size)";
        // The wrap's alpha and offset are fractions of the diagonal of ALL triangles. With components far apart that is far larger than a component:
        // every part below alpha is replaced by an alpha-sized blob (a sphere of radius 1 next to a part at 4e6 became an octahedron of radius
        // 1400), and the result is "closed and encloses the input" but not a repair, which no check sees (the parts are inside their blobs). In that
        // mode a wrap is taken only if alpha + offset is at most this share of the largest component's diagonal (a single part at the defaults:
        // 0.0037, so a scene is accepted up to a disparity of about 13). The check runs for an input of 2 to MaxFarParts components with
        // MinVolumeIoU > 0 whose parts lie far apart (FarPartsDiagonalRatio, #1813), and in the lost-part mode (a disparity of about 1e5 and up) for up to MaxFarParts, also one
        const double WrapMaxResolutionShare = 0.05;

        internal static bool wrap_too_coarse(DMesh3 input, double alphaPlusOffset)
        {
            double largest = MeshRepairMetrics.LargestComponentDiagonal(input);
            return !(alphaPlusOffset <= WrapMaxResolutionShare * largest);
        }

        /// <summary>
        /// ResultReason of an Apply() that is false because a body of the input that is inside out is not in the result: in an input where three or more triangles meet at an edge, or that stores
        /// triangles twice, and whose parts could not all be turned outward. The result stays in Mesh (of the two readings, see UsedFullReading, the better one)
        /// </summary>
        public const string InsideOutPartLost = "a part of the input that is inside out is lost";

        const string PartsLostFarReason = "a part of the input lost (components far apart compared to their size)";
        /// <summary> ResultReason of an Apply() that is false because a closed part of the input is not in the result, where components lie far apart compared to their size </summary>
        public const string LostFarPart = "scale disparity: a part of the input is lost (components far apart compared to their size)";
        /// <summary>
        /// ResultReason of an Apply() that is false because an open part of the input is not in the result, where parts lie apart (a
        /// separable part: components whose bounding boxes, padded by 1e-3 of their own diagonals, meet no other part's; the result does
        /// not reach it within a quarter of the part's own diagonal, see MeshRobustRepairLostParts). The result stays in Mesh
        /// </summary>
        public const string LostFarOpenPart = "scale disparity: an open part of the input is lost (parts apart compared to their size)";
        /// <summary>
        /// ResultReason of an Apply() that is false because a closed separable part of the input (see LostFarOpenPart) is not in the result,
        /// where the components do not lie far apart in the sense of LostFarPart (which is reported there). "Far apart" is the far-part
        /// switch of LostFarPart: two or more components and a triangle below the degenerate area of NotCleanReason, relative to all
        /// triangles (also a sliver of the large part sets it), not a distance. The result stays in Mesh
        /// </summary>
        public const string LostSeparatePart = "a separate part of the input is lost (the result does not reach it)";
        /// <summary> ResultReason of an Apply() that is false because the wall of a hollow space of the input is not in the result (the space is filled, or gone with the solid around it), where that wall is a separable part (see LostFarOpenPart). The result stays in Mesh </summary>
        public const string LostHollowSpace = "a hollow space of the input is lost (the result has no wall there)";
        /// <summary>
        /// ResultReason when Apply() returns false because the input's diagonal is not finite: an extent above about
        /// 1e154 (eg finite coordinates near +-1e308), or infinite coordinates (and NaN ones where they show in the
        /// bounds); Mesh is not replaced (only its unused vertices are removed, as always)
        /// </summary>
        public const string ScaleNotFinite = "scale not finite: the diagonal of the input's bounds is not a finite double (coordinates that are not finite, or an extent above about 1e154); not repaired";
        /// <summary>
        /// ResultReason when Apply() returns false because the input is outside the supported range (class comment,
        /// docs/internal/QA.md 2.5a): a nonzero coordinate with a magnitude outside [2^-200, 2^400] (subnormal numbers
        /// included), or an extent below 2^-40 of the largest coordinate magnitude (a scene far from the origin compared
        /// to its size). Mesh is not replaced. (Such inputs did not terminate beyond about 1e100 from the origin, or
        /// reported a clean result that was not, with subnormal coordinates.)
        /// </summary>
        public const string OutsideRange = "outside the supported range: a nonzero coordinate has a magnitude outside [2^-200, 2^400], or the extent is below 2^-40 of the largest magnitude (or a coordinate is not finite); not repaired";
        const double RangeMin = 6.2230152778611417e-61, RangeMax = 2.5822498780869086e120;   // 2^-200, 2^400

        /// <summary>
        /// ResultReason when Apply() returns false because every triangle of the input has zero area: all its corners lie on one line, up to the rounding of the coordinates (#3838). There is no surface to
        /// repair, so any body would be invented (before, the alpha wrap made a thin rod around the lines, a success). Mesh is not replaced. Triangles without area beside others do not matter here
        /// </summary>
        public const string NoArea = "no surface: every triangle of the input has zero area; not repaired";

        // a triangle counts as without area where its height is within a few rounding steps of its coordinates, as a triangle on a slanted line that was turned or moved has it. The first real triangle ends the search
        static bool HasNoArea(DMesh3 m)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref a, ref b, ref c);
                double size = Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)), longest = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                // (divided first: the square of the product overflows from about 2^280. Three equal corners give NaN: no area)
                if (((b - a) / longest).Cross(c - a).Length > NoAreaUlps * MathUtil.Epsilon * size)
                    return false;
            }
            return true;
        }
        const double NoAreaUlps = 8;

        /// <summary> the supported range of the class comment, for the used vertices </summary>
        static bool CoordinatesInRange(DMesh3 m)
        {
            Vector3d lo = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue), hi = -lo;
            double biggest = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(t[k]);
                    for (int c = 0; c < 3; ++c) {
                        double a = Math.Abs(p[c]);
                        if (!(a == 0 || (a >= RangeMin && a <= RangeMax)))
                            return false;
                        biggest = Math.Max(biggest, a);
                        lo[c] = Math.Min(lo[c], p[c]);
                        hi[c] = Math.Max(hi[c], p[c]);
                    }
                }
            }
            double extent = Math.Max(hi.x - lo.x, Math.Max(hi.y - lo.y, hi.z - lo.z));
            return extent >= biggest * 9.094947017729282e-13;      // 2^-40
        }

        /// <summary>
        /// ResultReason (and ExactResolveReason) when the exact resolve is clean but for the degenerate area of
        /// NotCleanReason, relative to the bounds of all triangles: components far apart compared to their size make it
        /// larger than their triangles. Apply() returns false with the resolved mesh, not the solidify's or the wrap's
        /// </summary>
        public const string ScaleDisparity = "scale disparity: degenerate triangles only by the diagonal of all triangles (components far apart compared to their size); clean by the diagonal of the largest component";
        // the exact resolve that is clean but for that (null: none), and whether it came from the input
        DMesh3 scaleOnly;
        bool scaleOnlyFromInput;
        // tests: if set, every resolve appends the thickness of each closed component of its input in ulps (DropThinComponents)
        internal List<double> ZeroVolumeUlpsLog;
        // tests: false drops every numerically zero closed component of the resolve's input, also one that comes from a closed component of
        // the input (to reach the counts of the ScaleDisparity result, whose input must be closed)
        internal bool ZeroVolumeProvenance = true;
        // ProvenancePositions of the input the resolves of this Apply() take (the same welded reference in each), computed once on first use
        HashSet<Vector3d> provenance;
        DMesh3 provenanceOf;
        HashSet<Vector3d> provenance_positions(DMesh3 input)
        {
            if (provenance == null || provenanceOf != input) {
                provenance = ProvenancePositions(input);
                provenanceOf = input;
            }
            return provenance;
        }
        // the counts of DropThinComponents for the scaleOnly result (ThinComponentsRemoved, ThinComponentsArea)
        int scaleOnlyThin;
        double scaleOnlyThinArea;

        /// <summary>
        /// the input's solid, for an input that is unwelded or whose triangles disagree in orientation (#1548), else null (the input itself is the
        /// reference). The winding number of such an input cancels at the flipped faces, so a volume reference taken from it is too small, a
        /// correct repair result fails the volume check, and the fallbacks would start from the raw soup. Here: the vertices on boundary edges
        /// welded within a hundredth of the median of the shortest edges (and of the shortest edge at either vertex), the welded mesh oriented consistently per connected component
        /// (MeshRepairOrientation.OrientComponents, the step of MeshAutoRepair), then the whole (WindingContouring.OrientedCopy). A
        /// welded, consistently oriented input gets null, and so the unchanged behaviour
        /// </summary>
        DMesh3 givenWelded;
        internal DMesh3 givenFor;
        internal bool coreInputWasGiven;      // (the first apply_core ran on the mesh that givenWelded was taken from: a retry must give its reference the same way)
        int givenStamp;

        // (full: every triangle is kept, see apply_reported)
        internal static DMesh3 OrientedReference(DMesh3 input, bool full = false)
        {
            DMesh3 welded = WeldedOriented(input, null, full, false, out _);
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        DMesh3 oriented_reading(DMesh3 input)
        {
            DMesh3 welded = welded_reading(input, null, false, out _);
            return welded == null ? null : WindingContouring.OrientedCopy(welded);
        }

        // the welded, per component consistently oriented mesh of OrientedReference (before the nesting and the global orientation), null for a welded,
        // consistently oriented input
        // touching: three or more triangles meet at an edge after the weld. repeats: triangles were stored twice; then open components that are inside out are turned too
        static DMesh3 WeldedOriented(DMesh3 input, Func<bool> cancelF, bool full, bool repeats, out bool touching)
        {
            touching = false;
            if (input.TriangleCount == 0)
                return null;
            int maxV = input.MaxVertexID;
            var onBoundary = new bool[maxV];
            bool conflict = false;
            foreach (int eid in input.EdgeIndices()) {
                Index2i et = input.GetEdgeT(eid);
                Index2i ev = input.GetEdgeV(eid);
                if (et.b == DMesh3.InvalidID) {
                    onBoundary[ev.a] = onBoundary[ev.b] = true;
                } else if (conflict == false) {
                    Index3i ta = input.GetTriangle(et.a), tb = input.GetTriangle(et.b);
                    conflict = (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                        == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID);
                }
            }
            // (a closed mesh has nothing to weld: the scan above is its gate)
            bool anyBoundary = false;
            foreach (bool b in onBoundary)
                anyBoundary |= b;
            if (anyBoundary == false && conflict == false)
                return null;
            // the shortest edge at each vertex: a vertex is welded to another only within a hundredth of it, and of the median of those (the weld
            // distance of MeshAutoRepair is 1e-8 of the diagonal, capped by a hundredth of the median edge; here the hundredth only, so that a soup with
            // noise on its corners is welded too, and local, so that a small part far from the others keeps its vertices)
            var shortest = new double[maxV];
            for (int i = 0; i < maxV; ++i)
                shortest[i] = double.PositiveInfinity;
            foreach (int eid in input.EdgeIndices()) {
                Index2i ev = input.GetEdgeV(eid);
                double len = input.GetVertex(ev.a).Distance(input.GetVertex(ev.b));
                if (len < shortest[ev.a]) shortest[ev.a] = len;
                if (len < shortest[ev.b]) shortest[ev.b] = len;
            }
            var finite = new List<double>();
            for (int i = 0; i < maxV; ++i)
                if (shortest[i] < double.PositiveInfinity)
                    finite.Add(shortest[i]);
            finite.Sort();
            double tol = finite.Count > 0 ? 0.01 * finite[finite.Count / 2] : 0;
            if (!(tol > 0 && tol < double.PositiveInfinity))
                return null;
            // the vertices on boundary edges, welded by the cells of the tolerance (the first one of a cell is the representative)
            var rep = new int[maxV];
            var cells = new Dictionary<Tuple<long, long, long>, List<int>>();
            bool welded = false;
            foreach (int vid in input.VertexIndices()) {
                rep[vid] = vid;
                if (onBoundary[vid] == false)
                    continue;
                Vector3d p = input.GetVertex(vid);
                if (!(Math.Abs(p.x) < double.PositiveInfinity && Math.Abs(p.y) < double.PositiveInfinity && Math.Abs(p.z) < double.PositiveInfinity))
                    return null;
                if (Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) / tol > 1e18)
                    return null;      // (cells that a long cannot index: no weld)
                long cx = (long)Math.Floor(p.x / tol), cy = (long)Math.Floor(p.y / tol), cz = (long)Math.Floor(p.z / tol);
                int found = -1;
                for (long dx = -1; dx <= 1 && found < 0; ++dx)
                    for (long dy = -1; dy <= 1 && found < 0; ++dy)
                        for (long dz = -1; dz <= 1 && found < 0; ++dz) {
                            List<int> list;
                            if (cells.TryGetValue(Tuple.Create(cx + dx, cy + dy, cz + dz), out list))
                                foreach (int r in list) {
                                    double d = input.GetVertex(r).Distance(p);
                                    if (d <= tol && d <= 0.01 * Math.Min(shortest[r], shortest[vid])) {
                                        found = r;
                                        break;
                                    }
                                }
                        }
                if (found >= 0) {
                    rep[vid] = found;
                    welded = true;
                } else {
                    List<int> list;
                    var key = Tuple.Create(cx, cy, cz);
                    if (cells.TryGetValue(key, out list) == false)
                        cells[key] = list = new List<int>();
                    list.Add(vid);
                }
            }
            if (welded == false && conflict == false)
                return null;
            var tris = new List<Index3i>(input.TriangleCount);
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                t = new Index3i(rep[t.a], rep[t.b], rep[t.c]);
                if (t.a != t.b && t.b != t.c && t.a != t.c)
                    tris.Add(t);
            }
            DMesh3 m = welded_copy(input, rep, tris, null);
            touching = m == null;
            if (touching && full == false)
                m = welded_copy(input, rep, tris, null, true);
            else if (touching) {
                // an edge of three or more triangles (eg solids that touch along a face or an edge): how many each edge has decides which of them share it.
                // (a copy of an earlier triangle, eg a rounding apart before the weld, adds nothing)
                var seen = new HashSet<Index3i>();
                tris.RemoveAll(t => seen.Add(t.a < t.b && t.a < t.c ? t : t.b < t.c ? new Index3i(t.b, t.c, t.a) : new Index3i(t.c, t.a, t.b)) == false);
                var count = new Dictionary<Index2i, int>();
                foreach (Index3i t in tris)
                    for (int j = 0; j < 3; ++j) {
                        Index2i e = MeshRobustRepairPatches.Edge(t, j);
                        count.TryGetValue(e, out int n);
                        count[e] = n + 1;
                    }
                MeshRobustRepairPatches.Orient(input, tris, count, cancelF);
                m = welded_copy(input, rep, tris, count);
            }
            if (m.TriangleCount == 0)
                return null;
            new MeshRepairOrientation(m).OrientComponents();
            if (repeats)
                MeshRobustRepairPatches.TurnOpenInsideOut(m, cancelF);
            return m;
        }

        // the mesh of tris, triangles of representatives (rep) of the input's vertices, for WeldedOriented. Without edgeCount: null if an edge would get
        // three triangles (leaveOut: such a triangle is left out). With it (the triangles per edge) every triangle is kept: at an edge of three or more only two that agree in orientation share
        // it, and a triangle that cannot be attached keeps corners of its own. Left out, the solid would have a hole there
        static DMesh3 welded_copy(DMesh3 input, int[] rep, List<Index3i> tris, Dictionary<Index2i, int> edgeCount, bool leaveOut = false)
        {
            var m = new DMesh3(false, false, false);
            var newId = new int[input.MaxVertexID];
            foreach (int vid in input.VertexIndices())
                if (rep[vid] == vid)
                    newId[vid] = m.AppendVertex(input.GetVertex(vid));
            foreach (Index3i t in tris) {
                int a = newId[t.a], b = newId[t.b], c = newId[t.c];
                bool attach = edgeCount == null
                    || (may_share(m, a, b) && may_share(m, b, c) && may_share(m, c, a));
                if (attach && m.AppendTriangle(a, b, c) >= 0)
                    continue;
                if (leaveOut)
                    continue;
                if (edgeCount == null)
                    return null;
                m.AppendTriangle(m.AppendVertex(m.GetVertex(a)), m.AppendVertex(m.GetVertex(b)), m.AppendVertex(m.GetVertex(c)));
            }
            return m;
        }

        // may a new triangle that runs from a to b share this edge: not with one that runs the same way
        static bool may_share(DMesh3 m, int a, int b)
        {
            int eid = m.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                return true;
            Index3i other = m.GetTriangle(m.GetEdgeT(eid).a);
            return IndexUtil.find_tri_ordered_edge(a, b, ref other) == DMesh3.InvalidID;
        }

        /// <summary>
        /// the triangles the last Apply() dropped from its input before it read it, because the file stores them more than once (the same three corner
        /// positions, bit for bit). Copies that face the same way are dropped to one; copies that face opposite ways only where the closed surface
        /// around them needs exactly one (a sheet without thickness and the face where two solids touch stay)
        /// </summary>
        public int RepeatedTrianglesDropped { get; private set; }

        /// <summary>
        /// the number of closed components of the last Apply()'s input that the nonzero rule (#2609, MeshPostRepairCleanup.OrientationFlips: the solid is
        /// where the winding number of the shells is not 0) and the parity reading (#1566, FindInvertedComponents: a closed shell inside an odd number of
        /// others is a cavity) treat differently: eg an outward shell inside another (an insert in a housing, a part modelled twice), which the repair
        /// merges and the parity reading would reverse into a cavity. 0 for an input without such a shell, and so for a real cavity (inward inside
        /// outward). The input as given to Apply(), counted on its welded, oriented copy if it is unwelded (#1548). If an outward shell inside an outward
        /// one is among them, MinVolumeIoU is above 0 and the two readings differ in volume by more than half (the bound is MeshRepairMetrics.NestingBound:
        /// at most 0.5, a MinVolumeIoU above 1 refuses every such input), Apply() is false with ResultReason NestingAmbiguous; otherwise it only
        /// reports the count. An inward shell inside an inward one (the same orientation) merges and is never refused
        /// </summary>
        public int ComponentsFlippedByNesting { get; private set; }
        /// <summary>
        /// Apply() is false (ResultReason HollowFilled) if its result fills a hollow space of the input: a shell inside the solid that runs against it, closed or with
        /// holes. The wall of such a space is put back first, as the input has it (HollowSpacesPutBack); refused is only what cannot be, eg a wall that crosses the
        /// result of a coarse fallback, and is thicker than 1 / 100,000 of the body around it somewhere (a thinner gap is rounding: only counted, ThinHollowSpacesFilled).
        /// false: reported only (HollowSpacesFilled), eg where only the outside counts
        /// </summary>
        public bool RefuseFilledHollows = true;
        /// <summary> the walls are not put back (the repair of a wall inside a wall; tests, benchmarks: an A/B in one build) </summary>
        internal bool NoHollowsPutBack;
        /// <summary> the input is the wall of a hollow space of another repair: the repairs of the walls in it put back none, so that the chain ends (#3248) </summary>
        internal bool RepairsAWall;
        /// <summary> (tests) the check of the hollow spaces, up to half of the time of a repair with 1000 inner shells, did not take over what the put back had found </summary>
        internal bool HollowsAskedTwice { get; private set; }
        /// <summary> ResultReason of an Apply() that is false because its result, left in Mesh, fills a hollow space of the input (RefuseFilledHollows) </summary>
        public const string HollowFilled = "a hollow space of the input is filled";
        /// <summary>
        /// closed bodies of the input that the last Apply()'s Solidify or wrap had lost or left with holes, eg one with walls thinner than a cell of the grid, and that were put back into its result as the
        /// input has them, with their hollow spaces (#3513)
        /// </summary>
        public int BodiesPutBack { get; private set; }
        /// <summary> such bodies that could not be put back, as they are not clean or cross the result, and of which more than half is missing in Mesh (Losses.Body) </summary>
        public int BodiesLost { get; private set; }
        /// <summary> (tests, benchmarks: an A/B in one build) damaged bodies are neither looked for nor put back </summary>
        internal bool NoBodiesPutBack;
        /// <summary> walls of hollow spaces of the input that the last Apply()'s repair had filled were put back into its result </summary>
        public bool HollowSpacesPutBack { get; private set; }
        /// <summary>
        /// the number of hollow spaces of the last Apply()'s input that the result in Mesh fills (#3248), also for a false Apply() that leaves one
        /// </summary>
        public int HollowSpacesFilled { get; private set; }
        /// <summary> how many of HollowSpacesFilled are nowhere thicker than 1 / 100,000 of the body of the result around them (0.001 mm in a body of 100 mm): they do not refuse the result </summary>
        public int ThinHollowSpacesFilled { get; private set; }
        /// <summary>
        /// the number of shells inside the solid of the last Apply()'s input that run the same way as it and that the result fills: the wall of a hollow space with the
        /// wrong orientation, or a body inside another; the input does not say which, and the repair takes it for solid (#2609). Unlike ComponentsFlippedByNesting it
        /// also sees shells and bodies with holes, and looks at the result. Only reported
        /// </summary>
        public int UnclearShellsFilled { get; private set; }

        /// <summary>
        /// ResultReason of an Apply() that is false because the input has an outward shell inside an outward one (#2609) whose volume is more than half
        /// of the shell around it, so that the solid with the inner shell as a cavity differs from the union by more than half: the input is
        /// ambiguous (a hollow body whose inner wall has the wrong orientation, or an insert that fills its housing), and the repair does not decide it
        /// silently. The result is the union and stays in Mesh
        /// </summary>
        public const string NestingAmbiguous = "nesting ambiguous: an outward inner shell fills more than half of the shell around it";

        // the solid of the input as the repair reads its nesting (reference) and as the plain union of its shells (a component outward by its own
        // volume is not reversed for lying inside another); count: the components that differ, 0 if the two are the same solid
        internal static void nesting_references(DMesh3 given, DMesh3 welded, out DMesh3 reading, out DMesh3 union, out int count)
        {
            MeshPostRepairCleanup.NestingReadings(welded ?? given, out reading, out union, out count);
        }

        // an unclean repair result can have lost parts of the input as well (eg erosion of an open region, which the
        // volume check of the exact stage rejects, but the solidify and the wrap do not check): then the fallbacks start
        // from the input, like for a clean result whose volume differs
        void unclean_result_volume(DMesh3 input, DMesh3 result, ref DMesh3 solidifyFrom)
        {
            if (volume_check(input, result, out RepairVolumeIoU) != "")
                solidifyFrom = input;
            end_phase("volume");
        }

        /// <summary> for tests: the volume checks (volume_check) the last Apply() ran </summary>
        internal int VolumeChecksRun;
        /// <summary>
        /// for tests and the benchmark (an A/B in one build): the volume IoU check samples only near the surfaces where
        /// the input and the result are winding-closed (VolumeSampleCells; default), false: in the region of
        /// MeshRepairMetrics.sample_region always
        /// </summary>
        internal bool SampleCellsInVolumeCheck = true;
        /// <summary> the volume check's samples in Morton order: null by MeshRepairMetrics.MortonMinTriangles (the default), true / false always / never (tests, benchmarks) </summary>
        internal bool? BenchmarkSortVolumeSamplesByMorton;
        /// <summary> for the benchmark: the child budget of those cells (VolumeSampleCells) </summary>
        internal int SampleCellsChildBudget = gs.VolumeSampleCells.DefaultChildBudget;
        /// <summary> for tests and the benchmark: what each volume IoU check of the last Apply() did </summary>
        internal List<MeshRepairMetrics.VolumeCheckStats> VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>();

        // true if a closed part of the input (at least MinComponentDiagonal of the largest connected component) is not in res: judged relative to the
        // largest connected component, not to all triangles (CheckLostComponents does that, and skips a small part next to a far one)
        bool lost_part(DMesh3 input, DMesh3 res)
        {
            LostPartCallsRun++;
            input_solid(input);
            var resultSolid = unoriented_solid(res);
            if (MeshRepairMetrics.LostComponents(inputSolid, resultSolid.Inside, relativeToLargest: true) == 0)
                return false;
            // where triangles of the input disagree in orientation, its winding number cancels inside the solid: the cavity of a body half inside out reads as a solid
            // of its own, which no right result has. A part is lost only if the reading with one orientation per component (#3132) says so too. That reading
            // has no say if it turned a shell because of the nesting alone: a hollow that the result fills would then be no loss
            DMesh3 withoutFlat = WithoutFlatSheets(input);
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(withoutFlat) == 0)
                return true;
            DMesh3 consistent = welded_reading(withoutFlat, null, false, out _);
            if (consistent == null)
                return true;
            WindingContouring.OrientedCopy(consistent, out int turnedByNesting);
            if (turnedByNesting > 0)
                return true;
            // (and only a result whose solid is that of the reading: a fallback on an open input can keep a piece of every part and lose a third of the solid)
            var reading = new MeshRepairMetrics.SolidReference(withoutFlat);
            return MeshRepairMetrics.LostComponents(reading, resultSolid.Inside, relativeToLargest: true) > 0
                || MeshRepairMetrics.VolumeIoUAtLeast(reading, resultSolid, MinVolumeIoU, out double _, useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget) == false;
        }

        // "" if the solid of res agrees with the input's (IoU at least MinVolumeIoU, no component lost), otherwise why not
        string volume_check(DMesh3 input, DMesh3 res, out double iou)
        {
            iou = double.NaN;
            VolumeChecksRun++;
            if (MinVolumeIoU <= 0)
                return "";      // (no volume checks at all)
            // (the input's solid once per Apply(), the result's once for both checks)
            return volume_check_against(checked_solid(input), unoriented_solid(res), out iou);
        }
        // the solid the volume checks compare a result with: the library's reading of the input, with RawInputReference the input as given
        MeshRepairMetrics.SolidReference checked_solid(DMesh3 input)
        {
            input_solid(input);
            if (rawReferenceMesh != null && ReferenceEquals(input, rawReferenceFor)) {
                if (rawReferenceSolid == null) {
                    rawReferenceSolid = solid_of(WithoutFlatSheets(rawReferenceMesh));
                }
                inputSolid = rawReferenceSolid;
                inputSolidOf = input;
            }
            return inputSolid;
        }
        // the volume check of ResolveOpenInputs: the nonzero rule for the input's solid, judged only where its winding number decides, and no connected part of it
        // lost or cavity filled
        internal string open_volume_check(DMesh3 input, DMesh3 res, out double iou)
        {
            VolumeChecksRun++;
            MeshRepairMetrics.SolidReference reference = checked_solid(input).Nonzero(), solid = unoriented_solid(res);
            if (MeshRepairMetrics.DecidedVolumeIoUAtLeast(reference, solid, MinVolumeIoU, out iou) == false)
                return VolumeDiffers;
            if (MeshRepairMetrics.CutsIntoTheSolid(reference, solid))
                return VolumeDiffers;
            return (CheckLostComponents && MeshRepairMetrics.LostComponents(reference, solid.Inside) > 0) || MeshRepairMetrics.LosesAPartOrCavity(reference, solid) ? PartsLost : "";
        }
        // the checks of volume_check against one reference
        string volume_check_against(MeshRepairMetrics.SolidReference reference, MeshRepairMetrics.SolidReference resultSolid, out double iou)
        {
            VolumeReferenceTriangles = reference.Mesh.TriangleCount;
            var stats = new MeshRepairMetrics.VolumeCheckStats { SortSamplesByMorton = BenchmarkSortVolumeSamplesByMorton };
            VolumeCheckStats.Add(stats);
            bool agrees = MeshRepairMetrics.VolumeIoUAtLeast(reference, resultSolid, MinVolumeIoU, out iou, stats: stats, useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget);
            resultSolid.Checked = new MeshRepairMetrics.VolumeAnswer(reference, MinVolumeIoU, SampleCellsInVolumeCheck, SampleCellsChildBudget, iou);
            if (agrees == false)
                return VolumeDiffers;
            if (CheckLostComponents && MeshRepairMetrics.LostComponents(reference, resultSolid.Inside) > 0)
                return PartsLost;
            return "";
        }
        // AcceptInputAsGiven: a clean result of this apply_core() that only the volume checks against the reading refused, in the order the attempts made
        // them (From: the mesh that was resolved, null for the repair stage's result)
        sealed class AsGivenCandidate
        {
            public DMesh3 From, Result;
            public int Thin;
            public double ThinArea;
            public MeshRoundingRepair Rounding, Separated;
        }
        List<AsGivenCandidate> asGivenCandidates = new List<AsGivenCandidate>();
        void refused_by_reading(DMesh3 from, DMesh3 result, int thin, double thinArea)
        {
            if (AcceptInputAsGiven && RawInputReference == false && MinVolumeIoU > 0)
                asGivenCandidates.Add(new AsGivenCandidate { From = from, Result = result, Thin = thin, ThinArea = thinArea,
                    Rounding = from == null ? null : ExactResolveRounding, Separated = from == null ? null : SeparatedRounding });
        }

        // the candidate with its closed components oriented by the input as given; null if none is reversed by it or the result is not clean
        AsGivenCandidate oriented_as_given(AsGivenCandidate c, DMesh3 given)
        {
            if (c.From == null) {
                DMesh3 byGiven = oriented_by_reference_cached(c.Result, given, out int reversed);
                return reversed > 0 && not_clean_reason(byGiven, CheckSelfIntersections) == "" ? new AsGivenCandidate { Result = byGiven } : null;
            }
            // (resolve_exactly compares with the mesh it is given; what it sets is put back, the caller takes the outputs from the candidate)
            var keep = (inputSolid, inputSolidOf, ExactResolveReason, ExactResolveRounding, SeparatedRounding, ThinComponentsRemoved, ThinComponentsArea, RepairVolumeIoU);
            refusedAsGiven = resolves == null || RejectTopologyChange ? null : MeshRobustRepairResolves.Key(given);     // (the topology is compared with From)
            DMesh3 res = resolve_exactly(c.From, given, true);
            refusedAsGiven = null;
            AsGivenCandidate oriented = res == null ? null : new AsGivenCandidate { From = c.From, Result = res, Thin = ThinComponentsRemoved, ThinArea = ThinComponentsArea / frameAreaBack(),
                Rounding = ExactResolveRounding, Separated = SeparatedRounding };
            (inputSolid, inputSolidOf, ExactResolveReason, ExactResolveRounding, SeparatedRounding, ThinComponentsRemoved, ThinComponentsArea, RepairVolumeIoU) = keep;
            return oriented;
        }

        // the refused results in turn, each first as the input as given orients it: the attempts were oriented by the reading, and a cavity wall that only the
        // input as given shows to be one was turned outward and the cavity filled. A part with holes can be turned the wrong way by it, so the result as it is
        // comes next (lazy: resolved again only if none before was accepted; a copy of the list, as oriented_as_given may add to it)
        IEnumerable<AsGivenCandidate> as_given_in_turn(DMesh3 given)
        {
            foreach (AsGivenCandidate c in asGivenCandidates.ToArray()) {
                AsGivenCandidate oriented = oriented_as_given(c, given);
                if (oriented != null)
                    yield return oriented;
                yield return c;
            }
        }

        // the first of the refused results that agrees with the input as given becomes the result (true); input: the input copy of this apply_core()
        bool accept_as_given(DMesh3 input, DMesh3 reference)
        {
            // (without a welded copy the two references are the same)
            if (asGivenCandidates.Count == 0 || ReferenceEquals(input, reference))
                return false;
            DMesh3 flatOut = WithoutFlatSheets(input);
            var asGiven = solid_of(flatOut);
            MeshRepairMetrics.SolidReference reading = input_solid(reference);
            List<MeshRobustRepairLostParts.Part> parts = NoLostPartCheck ? null : MeshRobustRepairLostParts.Parts(input);
            bool accepted = false;
            var judged = new List<DMesh3>();
            foreach (AsGivenCandidate c in as_given_in_turn(flatOut)) {
                if (CancelF())
                    break;
                // (refused above; the topology is compared with From, the only check that asks for more than the result)
                if (RejectTopologyChange == false && resolves != null && judged.Exists(m => same_mesh(m, c.Result))) {
                    ++resolves.RepeatedResults;
                    continue;
                }
                judged.Add(c.Result);
                MeshRepairMetrics.SolidReference solid = unoriented_solid(c.Result);
                double iou;
                if (volume_check_against(asGiven, solid, out iou) != "" || MeshRepairMetrics.LosesInsideOutParts(reading, asGiven, solid, 1 - MinVolumeIoU)
                    || MeshRepairMetrics.LosesAPartOrCavity(reading, solid))
                    continue;
                // (the checks Apply() makes of its result at the end, so that none of them refuses this one where a fallback would have passed)
                if (MeshRobustRepairLostParts.FirstLost(parts, c.Result) != null || (lostPartInput != null && lost_part(lostPartInput, c.Result)))
                    continue;
                if (c.From != null && topology_changed(c.From, c.Result) && RejectTopologyChange)
                    continue;
                Mesh = c.Result;
                RepairVolumeIoU = iou;
                ResultReason = "";
                AcceptedAsGiven = true;
                UsedExactResolve = c.From != null;
                UsedInput = ReferenceEquals(c.From, reference);
                if (c.From == null) {
                    FallbackReason = "";
                } else {
                    ExactResolveReason = "";
                    ExactResolveRounding = c.Rounding;
                    SeparatedRounding = c.Separated;
                    ThinComponentsRemoved = c.Thin;
                    ThinComponentsArea = c.ThinArea * frameAreaBack();
                }
                accepted = true;
                break;
            }
            if (accepted == false || UsedExactResolve == false) {
                TopologyChanged = false;
                GenusBefore = GenusAfter = double.NaN;
            }
            end_phase("as_given");
            return accepted;
        }
        // KeepExactOnLoss, after apply_core() returned ok: does one of the refused exact results take the place of the fallback's result in Mesh?
        // It may close the holes of the input as widely as the fallback did, and must lack nothing, or at most half as much
        bool keep_exact_on_loss(bool ok)
        {
            if (KeepExactOnLoss == false || ok == false || asGivenCandidates.Count == 0 || (UsedSolidify == false && UsedAlphaWrap == false) || CancelF())
                return ok;
            DMesh3 input = coreInput, fallback = Mesh;
            // (ResultPath is set at the end of Apply(). Both by the tolerance of the fallback, whose surface lies off the input by a cell)
            double stage = stage_term(UsedAlphaWrap ? ResultPaths.AlphaWrap : ResultPaths.Solidify), tol = lost_area_tolerance(input, stage);
            Func<Vector3d, bool> nested = MeshRobustRepairLoss.HasToBeSolid(true, fallback);
            // (a fallback without a part of the input is refused by Apply() at the end, and stays so: what the exact result lacks would pass there)
            if (CancelF() == false && misses_a_part(input, fallback) == false) {
                AsGivenCandidate best = best_refused(input, fallback, nested, far_surface(input, fallback, tol), Math.Max(MeshRobustRepairLoss.MaxShare, far_surface(fallback, input, tol)), tol);
                if (best != null) {
                    filledOpenSpace = MeshRobustRepairLoss.OpenSpace(input, best.Result, fallback, tol, out _) > OpenSpaceMarkShare;
                    put_refused(best);
                    replacedResult = fallback;
                    replacedStage = stage;
                }
            }
            end_phase("keep_exact");
            return CancelF() == false;
        }
        double near_layer(DMesh3 input)
        {
            return LayersCountAsLost ? 0 : MeshRobustRepairLoss.Layer * MeshRepairMetrics.LargestPartDiagonal(input);
        }
        // the refused result that lacks least of the input, at most MaxShare or half as much as the fallback; null if there is none. Farther than tolOff from the other mesh: at most the share mostNew of its surface, and of the
        // input's, inside of the solid too, inner + InnerShare
        AsGivenCandidate best_refused(DMesh3 input, DMesh3 fallback, Func<Vector3d, bool> nested, double inner, double mostNew, double tolOff)
        {
            double tol = lost_area_tolerance(input, 0), layer = near_layer(input), lossOfFallback = double.NaN;
            var close = new List<KeyValuePair<double, AsGivenCandidate>>();
            List<MeshRobustRepairLostParts.Part> parts = null;
            var judged = new List<DMesh3>();
            foreach (AsGivenCandidate c in asGivenCandidates) {
                if (CancelF())
                    return null;
                if (judged.Exists(m => same_mesh(m, c.Result)))
                    continue;
                judged.Add(c.Result);
                // (the fast questions first. The second: the wall of a hollow space with large holes: filled, all of its surface lies in the solid, and the winding number of the input does not decide in it)
                if (far_surface(c.Result, input, tolOff) > mostNew || far_surface(input, c.Result, tolOff) > inner + InnerShare)
                    continue;
                double loss = MeshRobustRepairLoss.Share(input, c.Result, tol, CancelF, true, nested, layer);
                // (the fallback's only where it is needed: its mesh is the largest one)
                if (loss > MeshRobustRepairLoss.MaxShare) {
                    if (double.IsNaN(lossOfFallback))
                        lossOfFallback = MeshRobustRepairLoss.Share(input, fallback, tolOff, CancelF, true, nested, layer);
                    if (loss > 0.5 * lossOfFallback)
                        continue;
                }
                close.Add(new KeyValuePair<double, AsGivenCandidate>(loss, c));
            }
            // (then those that take long, from the best one on, until one passes them all; OrderBy keeps the order of equal ones)
            foreach (AsGivenCandidate c in close.OrderBy(k => k.Key).Select(k => k.Value)) {
                if (CancelF())
                    return null;
                if (MeshRobustRepairLoss.FillsEmpty(input, c.Result, fallback, tolOff) || MeshRobustRepairLoss.EmptiesAPart(input, c.Result, fallback))
                    continue;
                if (c.From != null && RejectTopologyChange && topology_changed(c.From, c.Result))
                    continue;
                // (what Apply() refuses at the end, where the fallback's result may pass)
                parts = parts ?? (NoLostPartCheck ? new List<MeshRobustRepairLostParts.Part>() : MeshRobustRepairLostParts.Parts(input));
                if (MeshRobustRepairLostParts.FirstLost(parts, c.Result) != null || (lostPartInput != null && lost_part(lostPartInput, c.Result))
                    || fills_more_hollows(input, c.Result, fallback) || digs_a_hollow(input, c.Result, fallback))
                    continue;
                return CancelF() ? null : c;
            }
            return null;
        }
        void put_refused(AsGivenCandidate c)
        {
            Mesh = c.Result;
            ResultReason = "";
            ExactKeptOnLoss = true;
            UsedSolidify = UsedAlphaWrap = UsedInput = false;
            WrapMissingVolumeShare = double.NaN;
            UsedExactResolve = c.From != null;
            if (c.From == null)
                return;
            ExactResolveRounding = c.Rounding;
            SeparatedRounding = c.Separated;
            ThinComponentsRemoved = c.Thin;
            ThinComponentsArea = c.ThinArea * frameAreaBack();
        }
        // the check for hollow spaces at the end of Apply(), with the walls put back as there. Without RefuseFilledHollows the result may fill those that the fallback fills, too
        bool fills_more_hollows(DMesh3 input, DMesh3 result, DMesh3 fallback)
        {
            DMesh3 reading = (coreInputWasGiven ? givenWelded : null) ?? input;
            if (MeshRobustRepairHollows.HasInnerShell(reading) == false)
                return false;
            Func<DMesh3, DMesh3> withWalls = m => (NoHollowsPutBack ? null : MeshRobustRepairHollows.WithWalls(reading, input, m, CheckSelfIntersections, CancelF, resolves)) ?? m;
            DMesh3 walled = withWalls(result);
            MeshRobustRepairHollows.Counts counts = MeshRobustRepairHollows.Count(reading, input, walled);
            // (not by the number: one filled in exchange for another, smaller one is a loss)
            return counts.Filled > counts.Thin && (RefuseFilledHollows || MeshRobustRepairHollows.FillsAnother(reading, input, walled, withWalls(fallback)));
        }
        // is a loop of an open part that crosses itself empty in the result and solid in the fallback? (inside of a body, a loop that runs backwards)
        bool digs_a_hollow(DMesh3 input, DMesh3 result, DMesh3 fallback)
        {
            if (MeshRobustRepairHollows.HasInnerShell(result) == false)
                return false;
            MeshRobustRepairHollows.Counts dug = MeshRobustRepairHollows.Count(result, result, fallback);
            return dug.Filled > dug.Thin && MeshRobustRepairPartSigns.EmptiesALoop((coreInputWasGiven ? givenWelded : null) ?? input, result, fallback);
        }
        // the share of the surface of a that lies farther than tol from b, wherever (1: not measured)
        double far_surface(DMesh3 a, DMesh3 b, double tol)
        {
            MeshRobustRepairLostArea.Report rep = tol > 0 ? MeshRobustRepairLostArea.Measure(a, b, tol, true, CancelF, outsideArea: false, farthest: false) : null;
            return rep != null && rep.InputArea > 0 ? rep.LostArea / rep.InputArea : 1;
        }
        // KeepExactOnLoss: the share of the input's surface, inside of the solid too, that a refused result may lack more than the fallback's
        const double InnerShare = 1e-3;

        // ResolveOpenInputs: the exact resolve with the nonzero rule, of the repair stage's result and then of the mesh the fallbacks start from, is the result (true)
        bool resolve_open_input(DMesh3 input, DMesh3 repaired, DMesh3 reference)
        {
            // (only the repair stage's result: the input itself can be resolved only if it is closed, and then the attempts before accepted its resolve by the
            // winding number, unless a check failed that the nonzero rule does not change; resolve_with_more_surface sees to the rest)
            DMesh3 exact = repaired.TriangleCount > 0 ? resolve_nonzero(input, repaired, reference, null) : null;
            end_phase("open");
            if (exact == null)
                return false;
            Mesh = exact;
            UsedExactResolve = ResolvedOpenInput = true;
            UsedInput = false;
            ResultReason = "";
            return true;
        }
        /// <summary>
        /// ResolveOpenInputs: an accepted exact result that lacks more than this share of the input's surface (on the outside, MeshRobustRepairLostArea) is
        /// compared with the resolve by the nonzero rule, which replaces it where it lacks at most half of that
        /// </summary>
        internal const double OpenLostShare = 1e-3;
        // the resolve by the nonzero rule where the accepted result exact (of from) silently lost surface: the volume check judges by the same reading of the
        // input that dropped it, so it cannot see that. null: exact stays, with its outputs
        DMesh3 resolve_with_more_surface(DMesh3 input, DMesh3 from, DMesh3 reference, DMesh3 exact)
        {
            double tol = lost_area_tolerance(input, 0);
            if (!(tol > 0))
                return null;
            MeshRobustRepairLostArea.Report lost = MeshRobustRepairLostArea.Measure(input, exact, tol, true, CancelF, farthest: false);
            if (lost == null || !(lost.LostOutsideArea > OpenLostShare * lost.InputArea))
                return null;
            return resolve_nonzero(input, from, reference, (res) => {
                MeshRobustRepairLostArea.Report now = MeshRobustRepairLostArea.Measure(input, res, tol, true, CancelF, farthest: false);
                return now != null && now.LostOutsideArea <= 0.5 * lost.LostOutsideArea;
            });
        }
        // the exact resolve of from by the nonzero rule, if it passes its checks, those Apply() makes of its result at the end (as in accept_as_given: where they
        // refuse this one, another may pass) and accept; otherwise null, and the outputs of the attempts before stay
        DMesh3 resolve_nonzero(DMesh3 input, DMesh3 from, DMesh3 reference, Func<DMesh3, bool> accept)
        {
            string reason = ExactResolveReason;
            double iou = RepairVolumeIoU, thinArea = ThinComponentsArea, genusBefore = GenusBefore, genusAfter = GenusAfter;
            int thin = ThinComponentsRemoved;
            bool topology = TopologyChanged;
            MeshRoundingRepair rounding = ExactResolveRounding, separated = SeparatedRounding;
            // (resolve_exactly refuses a result without a far part itself)
            DMesh3 exact = resolve_exactly(from, reference, false, false, true);
            if (exact != null
                && (NoLostPartCheck || MeshRobustRepairLostParts.FirstLost(MeshRobustRepairLostParts.Parts(input), exact) == null)
                && (accept == null || accept(exact)))
                return exact;
            ExactResolveReason = reason;
            RepairVolumeIoU = iou;
            ThinComponentsRemoved = thin;
            ThinComponentsArea = thinArea;
            TopologyChanged = topology;
            GenusBefore = genusBefore;
            GenusAfter = genusAfter;
            ExactResolveRounding = rounding;
            SeparatedRounding = separated;
            return null;
        }
        MeshRepairMetrics.SolidReference inputSolid;
        DMesh3 inputSolidOf;
        // the reference of the last apply_core() that worked on the input as given, and its state; null: it worked on another mesh
        DMesh3 coreReference;
        int coreReferenceStamp;
        // RawInputReference: the input copy of the apply_core() attempt (after CapCurvedSheets) and its solid, and the reference it replaces in the checks
        DMesh3 rawReferenceMesh, rawReferenceFor;
        MeshRepairMetrics.SolidReference rawReferenceSolid;
        /// <summary> triangles of the reference mesh of the last volume check (for tests) </summary>
        internal int VolumeReferenceTriangles;
        // the solid of m, from its oriented copy, with and without the kept data. Not the reading of #3132 (SolidReference without a function: welded, every triangle turned to its neighbours), where
        // triangles of m disagree in orientation: m is that reading already, or it is the input as given (RawInputReference, AcceptInputAsGiven), which is asked because that reading says no
        MeshRepairMetrics.SolidReference solid_of(DMesh3 m) { return new MeshRepairMetrics.SolidReference(m, oriented_copy); }
        // the input's solid of the volume checks, once per Apply(): its flat open components left out (WithoutFlatSheets, #2010)
        MeshRepairMetrics.SolidReference input_solid(DMesh3 input)
        {
            if (inputSolid == null || inputSolidOf != input) {
                inputSolid = solid_of(WithoutFlatSheets(input));
                inputSolidOf = input;
            }
            return inputSolid;
        }

        // the wrap simplified within half the offset, without self-intersections; null if that is not clean or certified
        DMesh3 simplify_wrap(DMesh3 wrap, double offset, DMesh3 input)
        {
            if (CancelF())
                return null;
            int subdivisions;
            return SimplifyWithin(wrap, 0.5 * offset, 0.5 * offset, CheckSelfIntersections, CancelF, out subdivisions,
                WrapSimplifyMinQuality, true, WrapSimplifySlabs, 0, null, input);
        }

        /// <summary>
        /// the triangle quality (Reducer.MinCollapseTriangleQuality, 4 sqrt(3) area / sum of squared edge lengths) below
        /// which the simplification of the wrap creates no triangle, unless it replaces a worse one around the collapsed
        /// edge (CollapseQualityAgainstWorst). 0.3 is an isosceles cap of 150 degrees; the earlier 0.05 (about 175 degrees)
        /// left caps above 170 degrees on nearly every wrap (benchmarks/MeshRepairBenchmark README, "Simplification
        /// quality guard")
        /// </summary>
        internal const double WrapSimplifyMinQuality = 0.3;

        /// <summary>
        /// mesh reduced (quadric error up to quadricDistance^2, no collapse that creates a self-intersection), or null
        /// if the result is not clean or not certified within maxDistance of the mesh (one-sided Hausdorff upper
        /// bound, from the result to the mesh). The distance is checked afterwards rather than per collapse
        /// (Reducer.MaxDeviation): on alpha wraps that check took 10 to 30 times longer and changed nothing on most. A
        /// reduction that is not certified is done once more with MaxDeviation (issue #747; 5 of the 800 sample wraps).
        /// </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF)
        {
            int subdivisions;
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out subdivisions);
        }

        /// <summary> SimplifyWithin; hausdorffSubdivisions: the subdivisions of the distance check (for tests) </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, Dictionary<string, long> phases = null)
        {
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out hausdorffSubdivisions,
                WrapSimplifyMinQuality, true, WrapSimplifySlabs, 0, phases);
        }

        /// <summary> SimplifyWithin with the quality guard given, one serial Reducer run (tests: the earlier 0.05 per triangle
        /// leaves the caps that AlphaWrapQualityPass is tested on, the inputs those tests were chosen on) </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, double minQuality, bool qualityAgainstWorst, Dictionary<string, long> phases = null)
        {
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out hausdorffSubdivisions,
                minQuality, qualityAgainstWorst, 0, 0, phases);
        }

        /// <summary>
        /// the slabs of the wrap simplification (PartitionedReduction; Alpha Wrap 2.0 option A, owner decision 2026-11-08).
        /// Fixed, not the core count: the partition decides the result
        /// </summary>
        internal const int WrapSimplifySlabs = 8;

        /// <summary>
        /// SimplifyWithin on slabs (0: one serial Reducer run) with at most maxThreads threads (0: the platform default; the
        /// result does not depend on it)
        /// </summary>
        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, int slabs, int maxThreads)
        {
            return SimplifyWithin(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF, out hausdorffSubdivisions,
                WrapSimplifyMinQuality, true, slabs, maxThreads);
        }

        [ThreadStatic]
        static bool disableLocalizedReplay;

        /// <summary>
        /// (#2226 / #2429 / #2452) When true on the current thread (default), SimplifyWithin uses Reducer's localized
        /// replay (Pass 1 with KeepClearOf active and no si_grid, localized SI replay only around SI ancestors,
        /// plus localized deviation replay via LocalizedDeviationVertices on certification failure — zero seams).
        /// Set false on the current thread (tests and benchmarks only) to restore the per-collapse si_grid path;
        /// this opt-out is per thread and is not passed on to worker threads (no worker thread reads it —
        /// PartitionedReduction copies the value on the calling thread into an instance field).
        /// </summary>
        internal static bool UseLocalizedReplay {
            get { return !disableLocalizedReplay; }
            set { disableLocalizedReplay = !value; }
        }

        /// <summary> Diagnostics of the last SimplifyWithin localized-replay run on the current thread (benchmarks/tests). </summary>
        [ThreadStatic]
        internal static Reducer.LocalizedReplayStats LastWrapReplayStats;

        /// <summary> the retry of SimplifyWithin bounds every collapse to this fraction of maxDistance (Reducer.MaxDeviation) </summary>
        internal const double RetryDeviationFraction = 0.8;
        /// <summary> the first retry of SimplifyWithin keeps sample points of every new triangle within this fraction of maxDistance (Reducer.SampleDeviation) </summary>
        internal const double RetrySampleFraction = 0.5;

        internal static DMesh3 SimplifyWithin(DMesh3 mesh, double quadricDistance, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            out int hausdorffSubdivisions, double minQuality, bool qualityAgainstWorst, int slabs, int maxThreads,
            Dictionary<string, long> phases = null, DMesh3 keepClearOf = null, bool retryWithDeviation = true,
            bool retrySampled = true)
        {
            if (UseLocalizedReplay && slabs <= 0) {
                return simplify_within_localized_replay(mesh, quadricDistance, maxDistance, checkSelfIntersections, cancelF,
                    out hausdorffSubdivisions, minQuality, qualityAgainstWorst, maxThreads, phases, keepClearOf,
                    retryWithDeviation, retrySampled);
            }
            hausdorffSubdivisions = 0;
            Stopwatch timer = Stopwatch.StartNew();
            // (the wrap's input, read only: no collapse creates a triangle that touches it)
            DMeshAABBTree3 clearTree = keepClearOf != null ? new DMeshAABBTree3(keepClearOf, true) : null;
            Action<Reducer> configure = wrap_reducer(clearTree, cancelF, minQuality, qualityAgainstWorst);
            PartitionedReduction.Round0Snapshot round0, round1;
            DMesh3 m = reduce(mesh, quadricDistance, slabs, maxThreads, configure, cancelF, phases, "",
                retryWithDeviation && slabs > 0, out round0, out round1);
            lap(phases, "reduce", timer);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            lap(phases, "check", timer);
            // build the reference tree once over a compact mesh (matching PartitionedReduction's compact reference copy
            // even when mesh has vertex/triangle id gaps) and share it across certification and deviation-bounded retries (#2226 B1)
            DMesh3 rawCompact = mesh.IsCompact ? mesh : new DMesh3(mesh, true);
            var rawTree = new DMeshAABBTree3(rawCompact, true);
            bool within = certified_within(m, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
            lap(phases, "certify", timer);
            if (within || !retryWithDeviation || cancelF()) {
                round0 = null;
                round1 = null;
                return within ? m : null;
            }

            // Localized per-slab retry (#2226 B2): find which Round-0 slabs contain triangles exceeding maxDistance so
            // we only re-reduce failing slabs (with seam padding) rather than the entire mesh. Final certification
            // remains global over the whole result, and any uncovered or unclean case falls back to full-mesh retry.
            bool[] badSlabs = null;
            int badCount = 0;
            AxisAlignedBox3d badBox = AxisAlignedBox3d.Empty;
            double retryPad = 0;
            if (round0 != null) {
                retryPad = Math.Max(4.0 * round0.Gap, 4.0 * maxDistance);
                badSlabs = find_violating_slabs(m, rawCompact, rawTree, maxDistance, round0.Axis, round0.Cut, retryPad, maxThreads, cancelF, out badCount, out badBox);
                lap(phases, "retry/find_bad", timer);
                if (phases != null)
                    phases["retry/slabs"] = badCount;
                if (cancelF())
                    return null;
            }

            // Not certified: the quadric error bounds the distance of each vertex to the planes it absorbed, not of the
            // triangles to the mesh (on the Thingi10K 800 sample 5 of 800 wraps, 1.2 to 10.7 times maxDistance, at a fold of
            // the wrap and elsewhere; issue 747). First once more with Reducer.SampleDeviation (the new triangles' centroids
            // and edge midpoints within RetrySampleFraction of maxDistance of the mesh: a few nearest-point queries per
            // collapse, about 1.3 times the plain reduction; it certified all 5), then certified again as a whole
            if (retrySampled) {
                Action<Reducer> sampled = (r) => { configure(r); r.SampleDeviation = RetrySampleFraction * maxDistance; r.SampleReference = rawTree; };
                DMesh3 retryMesh = null;
                bool triedLocalized = false;
                if (round0 != null && badSlabs != null && badCount > 0 && badCount < round0.Boxes.Length) {
                    triedLocalized = true;
                    retryMesh = retry_slabs(round0, round1, badSlabs, badBox, retryPad, slabs, maxThreads, sampled, configure, cancelF, phases, "retry/", pinCleanInLastPass: false);
                }
                if (retryMesh == null && !cancelF())
                    retryMesh = reduce(mesh, quadricDistance, slabs, maxThreads, sampled, cancelF, phases, "retry/", false, out _, out _);
                lap(phases, "retry", timer);
                if (cancelF())
                    return null;
                if (retryMesh != null && NotCleanReason(retryMesh, checkSelfIntersections) == "") {
                    within = certified_within(retryMesh, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry/certify", timer);
                    if (within || cancelF())
                        return within ? retryMesh : null;
                    // Localized retrySampled succeeded cleanly but still failed global certification: union any newly
                    // violating slabs and bad box into badSlabs/badBox before proceeding to retry2.
                    if (triedLocalized && round0 != null) {
                        int newBadCount;
                        AxisAlignedBox3d newBadBox;
                        bool[] newBad = find_violating_slabs(retryMesh, rawCompact, rawTree, maxDistance, round0.Axis, round0.Cut, retryPad, maxThreads, cancelF, out newBadCount, out newBadBox);
                        if (cancelF())
                            return null;
                        if (newBad == null || newBadCount == 0) {
                            badSlabs = null;
                            badCount = 0;
                        } else {
                            badCount = 0;
                            for (int k = 0; k < badSlabs.Length; ++k) {
                                badSlabs[k] |= newBad[k];
                                if (badSlabs[k]) badCount++;
                            }
                            if (newBadBox.Min.x <= newBadBox.Max.x) badBox.Contain(newBadBox);
                        }
                    }
                } else if (triedLocalized) {
                    badSlabs = null;
                    badCount = 0;
                }
            }
            // Still not: with Reducer.MaxDeviation, which certifies every collapse against the mesh (10 to 30 times slower,
            // so only here), then certified again as a whole (the bound with a margin: the certification's own bound cannot
            // prove a distance right at maxDistance)
            // (PartitionedReduction measures every slab and its last pass from the mesh given)
            Action<Reducer> bounded = (r) => { configure(r); r.MaxDeviation = RetryDeviationFraction * maxDistance; r.SetDeviationReference(rawTree); };
            if (round0 != null && badSlabs != null && badCount > 0 && badCount < round0.Boxes.Length) {
                if (phases != null)
                    phases["retry2/slabs"] = badCount;
                DMesh3 loc2 = retry_slabs(round0, round1, badSlabs, badBox, retryPad, slabs, maxThreads, bounded, configure, cancelF, phases, "retry2/", pinCleanInLastPass: true);
                lap(phases, "retry2", timer);
                if (cancelF())
                    return null;
                if (loc2 != null && NotCleanReason(loc2, checkSelfIntersections) == "") {
                    within = certified_within(loc2, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry2/certify", timer);
                    if (within) {
                        if (phases != null) phases["retry2/localized"] = 1;
                        return loc2;
                    }
                    if (cancelF())
                        return null;
                }
            }
            if (phases != null)
                phases["retry2/localized"] = 0;
            round0 = null;
            round1 = null;
            m = reduce(mesh, quadricDistance, slabs, maxThreads, bounded, cancelF, phases, "retry2/", false, out _, out _);
            lap(phases, "retry2", timer);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            within = certified_within(m, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
            lap(phases, "retry2/certify", timer);
            return within ? m : null;
        }

        // the settings of every reduction of a wrap: no contact with keepClear's mesh, no self-intersection, the quality guard
        static Action<Reducer> wrap_reducer(DMeshAABBTree3 clearTree, Func<bool> cancelF, double minQuality, bool qualityAgainstWorst)
        {
            return (r) => {
                r.KeepClearOf = clearTree;
                r.PreventSelfIntersections = true; r.Progress = new ProgressCancel(cancelF);
                r.AreaWeightedQuadrics = false; r.MinCollapseTriangleQuality = minQuality; r.CollapseQualityAgainstWorst = qualityAgainstWorst;
                r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
            };
        }

        /// <summary>
        /// simplified (a certified reduction of wrap) reduced further until it has at most target triangles or no allowed collapse is
        /// left: one serial Reducer from simplified with MaxDeviation (RetryDeviationFraction of maxDistance, a certified bound on every
        /// collapse) measured from wrap, and the exact checks of SimplifyWithin (no self-intersection, no contact with keepClearOf).
        /// The result is checked clean and certified within maxDistance of wrap as a whole (one-sided Hausdorff upper bound); null
        /// if it is not, or on cancel (the caller keeps simplified). The count may stay above target
        /// </summary>
        internal static DMesh3 ReduceToTarget(DMesh3 simplified, DMesh3 wrap, int target, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF, DMesh3 keepClearOf)
        {
            DMesh3 m = new DMesh3(simplified);
            var reducer = new Reducer(m);
            wrap_reducer(keepClearOf != null ? new DMeshAABBTree3(keepClearOf, true) : null, cancelF, WrapSimplifyMinQuality, true)(reducer);
            reducer.MaxDeviation = RetryDeviationFraction * maxDistance;
            var wrapTree = new DMeshAABBTree3(wrap, true);
            reducer.SetDeviationReference(wrapTree);
            reducer.ReduceToTriangleCount(target);
            m = new DMesh3(m, true);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            int subdivisions = 0;
            return certified_within(m, wrap, maxDistance, cancelF, ref subdivisions, wrapTree) ? m : null;
        }

        // a copy of mesh reduced to the quadric error quadricDistance^2 (PartitionedReduction on slabs, or one Reducer)
        static DMesh3 reduce(DMesh3 mesh, double quadricDistance, int slabs, int maxThreads, Action<Reducer> configure, Func<bool> cancelF,
            Dictionary<string, long> phases, string prefix, bool captureRound0,
            out PartitionedReduction.Round0Snapshot round0, out PartitionedReduction.Round0Snapshot round1)
        {
            round0 = null;
            round1 = null;
            DMesh3 m = new DMesh3(mesh);
            if (slabs > 0) {
                var partitioned = new PartitionedReduction() {
                    Slabs = slabs, MaxThreads = maxThreads, Configure = configure, CancelF = cancelF,
                    CaptureRound0 = captureRound0, UseLocalizedReplay = UseLocalizedReplay
                };
                m = partitioned.Reduce(m, quadricDistance * quadricDistance);
                if (prefix == "")
                    LastWrapReplayStats = UseLocalizedReplay ? partitioned.LastReplayStats : null;
                round0 = partitioned.Round0;
                round1 = partitioned.Round1;
                // (benchmarks: the parts of the reduction; the rounds run the slabs in parallel, setup and the last pass are serial)
                if (phases != null) {
                    phases[prefix + "reduce/setup"] = partitioned.SetupMs;
                    phases[prefix + "reduce/rounds"] = partitioned.RegionMs;
                    phases[prefix + "reduce/last"] = partitioned.LastMs;
                }
            } else {
                if (prefix == "")
                    LastWrapReplayStats = null;
                Reducer reducer = new Reducer(m);
                configure(reducer);
                reducer.ReduceToMaxQuadricError(quadricDistance * quadricDistance);
                m = new DMesh3(m, true);
            }
            return m;
        }

        // localized per-slab retry using the Round-0/Round-1 snapshots of pass 1 (#2226 B2)
        static DMesh3 retry_slabs(PartitionedReduction.Round0Snapshot snap, PartitionedReduction.Round0Snapshot snap1,
            bool[] badSlabs, AxisAlignedBox3d badBox, double pad, int slabs, int maxThreads,
            Action<Reducer> retryConfigure, Action<Reducer> cleanConfigure, Func<bool> cancelF,
            Dictionary<string, long> phases, string prefix, bool pinCleanInLastPass)
        {
            var partitioned = new PartitionedReduction() {
                Slabs = slabs, MaxThreads = maxThreads, CancelF = cancelF, UseLocalizedReplay = UseLocalizedReplay
            };
            DMesh3 m = partitioned.RetrySlabs(snap, snap1, badSlabs, badBox, pad, retryConfigure, cleanConfigure, pinCleanInLastPass);
            if (m != null && phases != null) {
                phases[prefix + "reduce/setup"] = partitioned.SetupMs;
                phases[prefix + "reduce/rounds"] = partitioned.RegionMs;
                phases[prefix + "reduce/last"] = partitioned.LastMs;
            }
            return m;
        }

        // Opt-in localized replay path for SimplifyWithin (#2226 / #2429):
        // Uses Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay (KeepClearOf active on every collapse, si_grid only on
        // collapses touching SI ancestors + margin) and, if global Hausdorff certification fails, marks ancestor vertices
        // of the violating triangles and replays with LocalizedDeviationVertices (zero seams, deterministic).
        static DMesh3 simplify_within_localized_replay(DMesh3 mesh, double quadricDistance, double maxDistance,
            bool checkSelfIntersections, Func<bool> cancelF, out int hausdorffSubdivisions, double minQuality,
            bool qualityAgainstWorst, int maxThreads, Dictionary<string, long> phases, DMesh3 keepClearOf,
            bool retryWithDeviation, bool retrySampled)
        {
            hausdorffSubdivisions = 0;
            Stopwatch timer = Stopwatch.StartNew();
            DMeshAABBTree3 clearTree = keepClearOf != null ? new DMeshAABBTree3(keepClearOf, true) : null;
            Action<Reducer> configure = wrap_reducer(clearTree, cancelF, minQuality, qualityAgainstWorst);

            DMesh3 rawCompact = mesh.IsCompact ? mesh : new DMesh3(mesh, true);
            DMesh3 m = new DMesh3(rawCompact);
            double qErr = quadricDistance * quadricDistance;

            Reducer.LocalizedReplayStats stats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                m, qErr, configure, MeshRepairMetrics.SelfIntersectionPairs,
                baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2, cancelF: cancelF);
            LastWrapReplayStats = stats;
            lap(phases, "reduce", timer);
            if (cancelF()) return null;

            DMesh3 compact = new DMesh3(m, true);
            if (NotCleanReason(compact, checkSelfIntersections) != "")
                return null;
            lap(phases, "check", timer);

            var rawTree = new DMeshAABBTree3(rawCompact, true);
            bool within = certified_within(compact, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
            lap(phases, "certify", timer);
            if (within || !retryWithDeviation || cancelF())
                return within ? compact : null;

            // Deviation localized replay (#2226 B2 without seams): mark ancestors of violating triangles from last collapse log
            bool[] badTri = find_violating_triangles(m, rawCompact, rawTree, maxDistance, maxThreads, cancelF);
            lap(phases, "retry/find_bad", timer);
            if (cancelF()) return null;

            bool[] devMarked = null;
            if (badTri != null) {
                var badList = new List<int>();
                for (int t = 0; t < badTri.Length; ++t) if (badTri[t]) badList.Add(t);
                if (badList.Count > 0)
                    devMarked = Reducer.MarkAncestorRegion(rawCompact, stats.FinalCollapseLog, m, badList, marginRings: 2);
            }

            if (retrySampled) {
                DMesh3 retryM = new DMesh3(rawCompact);
                Action<Reducer> sampled = (r) => {
                    configure(r);
                    r.SampleDeviation = RetrySampleFraction * maxDistance;
                    r.SampleReference = rawTree;
                    if (devMarked != null) r.LocalizedDeviationVertices = devMarked;
                };
                var retryStats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    retryM, qErr, sampled, MeshRepairMetrics.SelfIntersectionPairs,
                    baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2, cancelF: cancelF);
                lap(phases, "retry", timer);
                if (cancelF()) return null;
                DMesh3 retryCompact = new DMesh3(retryM, true);
                if (NotCleanReason(retryCompact, checkSelfIntersections) == "") {
                    within = certified_within(retryCompact, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry/certify", timer);
                    if (within || cancelF())
                        return within ? retryCompact : null;
                    bool[] newBad = find_violating_triangles(retryM, rawCompact, rawTree, maxDistance, maxThreads, cancelF);
                    if (cancelF()) return null;
                    if (newBad != null) {
                        var badList = new List<int>();
                        for (int t = 0; t < newBad.Length; ++t) if (newBad[t]) badList.Add(t);
                        if (badList.Count > 0)
                            devMarked = Reducer.MarkAncestorRegion(rawCompact, retryStats.FinalCollapseLog, retryM, badList, marginRings: 2, existing: devMarked);
                        else
                            devMarked = null;
                    } else {
                        devMarked = null;
                    }
                } else {
                    devMarked = null;
                }
            }

            // Localized MaxDeviation replay (falling back to global MaxDeviation if still not certified)
            for (int pass = 0; pass < 2; ++pass) {
                bool useLocalDev = (pass == 0 && devMarked != null);
                if (pass == 0 && !useLocalDev) continue;
                DMesh3 m2 = new DMesh3(rawCompact);
                Action<Reducer> bounded = (r) => {
                    configure(r);
                    r.MaxDeviation = RetryDeviationFraction * maxDistance;
                    r.SetDeviationReference(rawTree);
                    if (useLocalDev) r.LocalizedDeviationVertices = devMarked;
                };
                Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                    m2, qErr, bounded, MeshRepairMetrics.SelfIntersectionPairs,
                    baselineSelfIntersections: 0, marginRings: 2, maxReplayRounds: 2, cancelF: cancelF);
                lap(phases, "retry2", timer);
                if (cancelF()) return null;
                DMesh3 c2 = new DMesh3(m2, true);
                if (NotCleanReason(c2, checkSelfIntersections) == "") {
                    within = certified_within(c2, rawCompact, maxDistance, cancelF, ref hausdorffSubdivisions, rawTree);
                    lap(phases, "retry2/certify", timer);
                    if (within) {
                        if (phases != null) phases["retry2/localized"] = useLocalDev ? 1 : 0;
                        return c2;
                    }
                    if (cancelF()) return null;
                }
            }
            return null;
        }

        // Conservative, deterministic identification of triangles of m that exceed (or cannot be quickly bounded within)
        // maxDistance of rawCompact. Shared by find_violating_slabs (#2226 B2) and simplify_within_localized_replay.
        static bool[] find_violating_triangles(DMesh3 m, DMesh3 rawCompact, DMeshAABBTree3 rawTree, double maxDistance,
            int maxThreads, Func<bool> cancelF)
        {
            if (!(maxDistance > 0) || !MathUtil.IsFinite(maxDistance) || m.TriangleCount == 0 || rawCompact.TriangleCount == 0)
                return null;
            // Same plain-range guard as MeshHausdorffDistance (extents in [2^-32, 2^65), coordinates within 2^24 * extent):
            // outside that range, fall back to full-mesh retry so MeshHausdorffDistance handles scaling/shifting.
            AxisAlignedBox3d combined = m.CachedBounds;
            combined.Contain(rawCompact.CachedBounds);
            if (!combined.Min.IsFinite || !combined.Max.IsFinite)
                return null;
            double maxSpan = 0;
            for (int d = 0; d < 3; ++d) {
                double span = combined.Max[d] - combined.Min[d];
                if (!MathUtil.IsFinite(span)) return null;
                if (span > maxSpan) maxSpan = span;
            }
            if (!(maxSpan >= Math.Pow(2, -32) && maxSpan < Math.Pow(2, 65)))
                return null;
            double maxCoord = Math.Max(
                Math.Max(Math.Abs(combined.Min.x), Math.Abs(combined.Max.x)),
                Math.Max(Math.Max(Math.Abs(combined.Min.y), Math.Abs(combined.Max.y)),
                         Math.Max(Math.Abs(combined.Min.z), Math.Abs(combined.Max.z))));
            if (!(maxCoord <= maxSpan * Math.Pow(2, 24)))
                return null;

            int NV = m.MaxVertexID;
            double[] vd = new double[NV];
            int[] vt = new int[NV];
            bool serial = maxThreads == 1 || gParallel.SerialOnThisThread;
            bool needExactPointDist = maxDistance < 1e-6 * Math.Max(maxSpan, maxCoord);
            double nearLimitSqr = 0.81 * maxDistance * maxDistance;

            Action<int> evalVertex = (v) => {
                if (!m.IsVertex(v)) return;
                Vector3d p = m.GetVertex(v);
                double d2;
                int tid = rawTree.FindNearestTriangle(p, out d2, maxDistance);
                vt[v] = tid;
                if (tid < 0) vd[v] = double.MaxValue;
                else if (needExactPointDist || d2 > nearLimitSqr) vd[v] = point_triangle_distance(rawCompact, tid, p);
                else vd[v] = Math.Sqrt(d2);
            };
            if (serial) {
                for (int v = 0; v < NV; ++v) evalVertex(v);
            } else {
                var opt = new System.Threading.Tasks.ParallelOptions();
                if (maxThreads > 0) opt.MaxDegreeOfParallelism = maxThreads;
                System.Threading.Tasks.Parallel.For(0, NV, opt, evalVertex);
            }
            if (cancelF())
                return null;

            int NT = m.MaxTriangleID;
            bool[] badTri = new bool[NT];
            var bounds = new TriangleDeviationBounds(rawCompact) {
                PatchBound = true,
                PatchTouchingEdges = true,
                PatchMinTargetSize = 1.0,
                PointDistance = needExactPointDist
            };
            const int MaxLocalPieces = 64;

            Action<int> evalTri = (t) => {
                if (!m.IsTriangle(t)) return;
                Index3i tv = m.GetTriangle(t);
                double d0 = vd[tv.a], d1 = vd[tv.b], d2 = vd[tv.c];
                if (!(d0 <= maxDistance && d1 <= maxDistance && d2 <= maxDistance)) {
                    badTri[t] = true;
                    return;
                }
                int n0 = vt[tv.a], n1 = vt[tv.b], n2 = vt[tv.c];
                if (n0 == n1 && n1 == n2)
                    return;
                Vector3d p0 = m.GetVertex(tv.a), p1 = m.GetVertex(tv.b), p2 = m.GetVertex(tv.c);
                // Zero-allocation fast upper bound check (triangle inequality + covering radius) before full UpperBound
                double e01 = p0.Distance(p1), e12 = p1.Distance(p2), e20 = p2.Distance(p0);
                double u1 = Math.Min(d0 + Math.Max(e01, e20), Math.Min(d1 + Math.Max(e01, e12), d2 + Math.Max(e12, e20)));
                if (u1 <= maxDistance)
                    return;
                double dmax = Math.Max(d0, Math.Max(d1, d2));
                if (dmax + TriangleDeviationBounds.covering_radius(e01, e12, e20) <= maxDistance)
                    return;
                if (bounds.UpperBound(p0, p1, p2, d0, d1, d2, n0, n1, n2, maxDistance) <= maxDistance)
                    return;
                // Triangle not certified at root: locally 1-to-4 subdivide up to MaxLocalPieces; conservatively mark bad if unresolved.
                var stack = new Stack<(Vector3d p0, Vector3d p1, Vector3d p2, double d0, double d1, double d2, int n0, int n1, int n2)>();
                stack.Push((p0, p1, p2, d0, d1, d2, n0, n1, n2));
                int pieces = 0;
                while (stack.Count > 0) {
                    if (pieces >= MaxLocalPieces) {
                        badTri[t] = true;
                        return;
                    }
                    pieces++;
                    var cur = stack.Pop();
                    Vector3d m01 = 0.5 * (cur.p0 + cur.p1), m12 = 0.5 * (cur.p1 + cur.p2), m20 = 0.5 * (cur.p2 + cur.p0);
                    double md2;
                    int n01 = rawTree.FindNearestTriangle(m01, out md2, maxDistance);
                    double d01 = (n01 < 0) ? double.MaxValue : ((needExactPointDist || md2 > nearLimitSqr) ? point_triangle_distance(rawCompact, n01, m01) : Math.Sqrt(md2));
                    if (!(d01 <= maxDistance)) { badTri[t] = true; return; }
                    int n12 = rawTree.FindNearestTriangle(m12, out md2, maxDistance);
                    double d12 = (n12 < 0) ? double.MaxValue : ((needExactPointDist || md2 > nearLimitSqr) ? point_triangle_distance(rawCompact, n12, m12) : Math.Sqrt(md2));
                    if (!(d12 <= maxDistance)) { badTri[t] = true; return; }
                    int n20 = rawTree.FindNearestTriangle(m20, out md2, maxDistance);
                    double d20 = (n20 < 0) ? double.MaxValue : ((needExactPointDist || md2 > nearLimitSqr) ? point_triangle_distance(rawCompact, n20, m20) : Math.Sqrt(md2));
                    if (!(d20 <= maxDistance)) { badTri[t] = true; return; }

                    if (!(bounds.UpperBound(cur.p0, m01, m20, cur.d0, d01, d20, cur.n0, n01, n20, maxDistance) <= maxDistance))
                        stack.Push((cur.p0, m01, m20, cur.d0, d01, d20, cur.n0, n01, n20));
                    if (!(bounds.UpperBound(m01, cur.p1, m12, d01, cur.d1, d12, n01, cur.n1, n12, maxDistance) <= maxDistance))
                        stack.Push((m01, cur.p1, m12, d01, cur.d1, d12, n01, cur.n1, n12));
                    if (!(bounds.UpperBound(m20, m12, cur.p2, d20, d12, cur.d2, n20, n12, cur.n2, maxDistance) <= maxDistance))
                        stack.Push((m20, m12, cur.p2, d20, d12, cur.d2, n20, n12, cur.n2));
                    if (!(bounds.UpperBound(m01, m12, m20, d01, d12, d20, n01, n12, n20, maxDistance) <= maxDistance))
                        stack.Push((m01, m12, m20, d01, d12, d20, n01, n12, n20));
                }
            };
            if (serial) {
                for (int t = 0; t < NT; ++t) evalTri(t);
            } else {
                var opt = new System.Threading.Tasks.ParallelOptions();
                if (maxThreads > 0) opt.MaxDegreeOfParallelism = maxThreads;
                System.Threading.Tasks.Parallel.For(0, NT, opt, evalTri);
            }
            if (cancelF())
                return null;
            return badTri;
        }

        // Conservative, deterministic identification of which Round-0 slabs contain triangles of m that exceed (or cannot be
        // quickly bounded within) maxDistance of rawCompact (#2226 B2). Returns null outside the plain floating-point range
        // or on cancel (caller falls back to full-mesh retry). Independent of thread count.
        static bool[] find_violating_slabs(DMesh3 m, DMesh3 rawCompact, DMeshAABBTree3 rawTree, double maxDistance,
            int axis, double[] cut, double pad, int maxThreads, Func<bool> cancelF, out int badCount, out AxisAlignedBox3d badBox)
        {
            badCount = 0;
            badBox = AxisAlignedBox3d.Empty;
            int K = cut.Length - 1;
            if (K <= 1)
                return null;
            bool[] badTri = find_violating_triangles(m, rawCompact, rawTree, maxDistance, maxThreads, cancelF);
            if (badTri == null)
                return null;
            int NT = m.MaxTriangleID;

            bool[] badSlabs = new bool[K];
            for (int t = 0; t < NT; ++t) {
                if (!badTri[t]) continue;
                Index3i tv = m.GetTriangle(t);
                Vector3d v0 = m.GetVertex(tv.a), v1 = m.GetVertex(tv.b), v2 = m.GetVertex(tv.c);
                badBox.Contain(v0); badBox.Contain(v1); badBox.Contain(v2);
                double c0 = v0[axis], c1 = v1[axis], c2 = v2[axis];
                double tmin = Math.Min(c0, Math.Min(c1, c2));
                double tmax = Math.Max(c0, Math.Max(c1, c2));
                for (int k = 0; k < K; ++k) {
                    if (badSlabs[k]) continue;
                    double sLo = (k == 0) ? double.NegativeInfinity : cut[k] - pad;
                    double sHi = (k == K - 1) ? double.PositiveInfinity : cut[k + 1] + pad;
                    if (tmax >= sLo && tmin <= sHi)
                        badSlabs[k] = true;
                }
            }
            for (int k = 0; k < K; ++k)
                if (badSlabs[k]) badCount++;
            return badSlabs;
        }

        static double point_triangle_distance(DMesh3 target, int tid, Vector3d p)
        {
            Index3i tv = target.GetTriangle(tid);
            Triangle3d tri = new Triangle3d(target.GetVertex(tv.a), target.GetVertex(tv.b), target.GetVertex(tv.c));
            Vector3d closest, bary;
            DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out closest, out bary);
            return p.Distance(closest);
        }

        // the smallest and largest triangle angle (degrees) and the share of triangles with an angle above 170 degrees
        /// <summary> the boundary loops filled before the alpha wrap (RobustRepairWrapHoleFill) in the last Apply() that wrapped </summary>
        internal int WrapFilledLoops;
        /// <summary> the boundary loops short enough to be filled (some may be skipped: invalid, or a fill larger than half its component) </summary>
        internal int WrapFillCandidateLoops;
        /// <summary> (tests) the longest boundary loop that the wrap's hole fill closes, in alphas of the wrap (RobustRepairWrapHoleFill.MaxLoopAlphas); 0 = no fill </summary>
        internal double WrapFillLoopAlphas = RobustRepairWrapHoleFill.MaxLoopAlphas;
        /// <summary> (tests) the thin-shell check of the wrap is off </summary>
        internal bool NoThinShellCheck;
        /// <summary> (tests) skip the solidify stage and fall straight through to the alpha wrap </summary>
        internal bool SkipSolidifyForTests;

        /// <summary> ResultReason when the alpha wrap is a thin shell around the input's surface, which has a solid (volume of the reference more than twice the wrap's): holes wider than alpha that the fill did not close let the ball pass, and the wrap covers both sides of the surface. Apply() is false, the shell is in Mesh </summary>
        public const string ThinShellWrap = "the wrap is a thin shell around the surface (holes wider than alpha: both sides of the surface are wrapped, a thin shell, not the solid; a smaller WrapRelativeAlpha (a larger alpha) closes wider holes, or close the holes first, eg ConfigureRepair with MeshAutoRepair.HoleFillMode)";
        /// <summary> ResultReason when the alpha wrap leaves out more than 5 % of the input's solid (RefuseWrapMissingVolume) and a wrap with alpha x2 and x4 does too. Apply() is false, the wrap is in Mesh </summary>
        public const string WrapMissingVolume = "the wrap leaves out a part of the input's solid (openings wider than alpha: both sides of the surface are wrapped; a smaller WrapRelativeAlpha (a larger alpha) closes wider openings)";
        /// <summary> the shell test: the volume of the wrap is at most this many times area * offset (a wrap of both sides of a sheet has volume = area * offset: 2 * offset thick, the area counted on both sides; a solid has the volume of its size) </summary>
        internal const double ThinShellVolumeFactor = 2;

        /// <summary> the solid of the reference for the shell test: the points where the magnitude of its generalized winding number exceeds this. Above 0.5 (the
        /// solid of MeshRepairMetrics) because an open sheet with a slight curvature has a winding number just above 0.5 in the thin lens between it and the plane
        /// of its rim: measured 0.508 for a 10 x 10 plate with a sag of 0.01, 0.66 at a sag of 0.2; a closed surface with holes is near 1 inside, a shallow cap
        /// (the bowl of the tests) 0.76 </summary>
        internal const double ThinShellWinding = 0.6;
        /// <summary> the cells per axis of the grid on which the solid of the reference is sampled (at the cell centers, in its bounding box) </summary>
        internal const int ThinShellGrid = 32;

        // The wrap is a thin shell around an input that has a solid (#1575): its volume is at most ThinShellVolumeFactor * area * offset (both sides of a sheet
        // are wrapped), the wrapped surface still has a boundary (a closed one is a solid, a flattened one a solid of no thickness, whose wrap is its wrap), and
        // the solid of the reference (|winding number| > ThinShellWinding, sampled on a grid in its bounding box) has more than twice the volume of the wrap.
        // A wrap encloses its input: it has the volume of the solid and more, so that this cannot hold for a repair, and a small solid (a few offsets across,
        // thin by the first test) or a sheet, flat or curved (no point enclosed enough), is not taken for a shell. The magnitude, because an open reference
        // has no orientation of its own. Cells are counted per slab in parallel and summed in order: deterministic
        internal bool is_thin_shell(DMesh3 wrapped, double offset, DMesh3 wrapFrom, DMesh3 reference)
        {
            if (NoThinShellCheck || !(offset > 0) || wrapFrom.IsClosed() || reference.TriangleCount == 0)
                return false;
            Vector2d va = MeshMeasurements.VolumeArea(wrapped, wrapped.TriangleIndices(), wrapped.GetVertex);
            if (!(va.y > 0) || !(Math.Abs(va.x) <= ThinShellVolumeFactor * va.y * offset))
                return false;
            return enclosed_volume(reference, ThinShellWinding, ThinShellGrid) > 2 * Math.Abs(va.x);
        }

        // the volume of the points of the bounding box of mesh where |winding number| > tau, sampled at the centers of n^3 cells
        internal static double enclosed_volume(DMesh3 mesh, double tau, int n)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(mesh);
            if (!(box.Volume > 0))
                return 0;
            var tree = new DMeshAABBTree3(mesh, true);
            tree.FastWindingNumber(box.Center);   // builds the cache before the parallel queries
            Vector3d d = new Vector3d(box.Width / n, box.Height / n, box.Depth / n);
            var count = new int[n];
            gParallel.ForEach(Interval1i.Range(n), (i) => {
                int c = 0;
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k) {
                        Vector3d q = new Vector3d(box.Min.x + (i + 0.5) * d.x, box.Min.y + (j + 0.5) * d.y, box.Min.z + (k + 0.5) * d.z);
                        if (Math.Abs(tree.FastWindingFor(q, tau)) > tau)
                            c++;
                    }
                count[i] = c;
            });
            long total = 0;
            for (int i = 0; i < n; ++i)
                total += count[i];
            return total * (d.x * d.y * d.z);
        }

        internal static void angle_stats(DMesh3 m, out double minAngle, out double maxAngle, out double shareAbove170)
        {
            minAngle = double.MaxValue; maxAngle = 0;
            int above = 0, n = 0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref a, ref b, ref c);
                double A = corner(a, b, c), B = corner(b, c, a), C = corner(c, a, b);
                minAngle = Math.Min(minAngle, Math.Min(A, Math.Min(B, C)));
                double mx = Math.Max(A, Math.Max(B, C));
                maxAngle = Math.Max(maxAngle, mx);
                if (mx > 170) above++;
                n++;
            }
            if (n == 0) { minAngle = maxAngle = shareAbove170 = double.NaN; return; }
            shareAbove170 = (double)above / n;
        }

        // the angle at p between the edges to q and r (degrees; atan2, accurate also near 0 and 180)
        static double corner(Vector3d p, Vector3d q, Vector3d r)
        {
            Vector3d u = q - p, v = r - p;
            return Math.Atan2(u.Cross(v).Length, u.Dot(v)) * MathUtil.Rad2Deg;
        }

        /// <summary>
        /// the settings of the quality pass in the alpha wrap fallback (variant G1 of the 7b benchmark,
        /// docs/design/ALPHA_WRAP_QUALITY.md): the normal-deviation guard with 0.1 degree slack per operation, cap
        /// flips above 150 degrees, cap splits above 160 degrees
        /// </summary>
        internal static void DefaultWrapQuality(AlphaWrapQualityPass p)
        {
            p.KeepNormalDeviation = true;
            p.NormalDeviationSlackDegrees = 0.1;
            p.CapAngleDegrees = 150;
            p.SplitCapsAboveDegrees = 160;
        }

        /// <summary>
        /// the simplified wrap with a better triangle quality (AlphaWrapQualityPass), or null if the pass changed
        /// nothing, was cancelled, or its result is not clean.
        /// simplified must be certified within maxDistance of wrap (SimplifyWithin does that). The result is then
        /// certified within maxDistance by construction, without a second Hausdorff check: every operation of the pass
        /// certifies each of its new triangles, exactly as it puts them into the mesh, within 0.95 maxDistance of wrap
        /// (AlphaWrapQualityPass.accept, TriangleDeviationBounds.IsWithin), and the triangles it does not touch keep the
        /// certificate of simplified (AlphaWrapQualityPassTests.ImproveWrapQuality_CertifiedByConstruction checks it). If
        /// configure widens the operations' tolerance beyond that, the Hausdorff check decides as before. (After a reduction to a
        /// target with WrapTargetMaxDistance above 0.5 the untouched triangles keep the larger distance of ReduceToTarget, the new ones are
        /// held to 0.95 of the half offset passed here: the result is within the larger of the two.)
        /// </summary>
        internal static DMesh3 ImproveWrapQuality(DMesh3 simplified, DMesh3 wrap, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            Action<AlphaWrapQualityPass> configure = null, Dictionary<string, long> phases = null)
        {
            bool hausdorffChecked;
            return ImproveWrapQuality(simplified, wrap, maxDistance, checkSelfIntersections, cancelF, configure, out hausdorffChecked, phases);
        }

        /// <summary> ImproveWrapQuality; hausdorffChecked: whether the final Hausdorff check ran (tests) </summary>
        internal static DMesh3 ImproveWrapQuality(DMesh3 simplified, DMesh3 wrap, double maxDistance, bool checkSelfIntersections, Func<bool> cancelF,
            Action<AlphaWrapQualityPass> configure, out bool hausdorffChecked, Dictionary<string, long> phases = null)
        {
            hausdorffChecked = false;
            Stopwatch timer = Stopwatch.StartNew();
            // (the operations within 0.95 of maxDistance, by default: a margin below the distance that the result is
            // certified within; it also lets the Hausdorff check decide when a configuration widens the tolerance)
            var pass = new AlphaWrapQualityPass(new DMesh3(simplified), wrap, 0.95 * maxDistance) { CancelF = cancelF };
            configure?.Invoke(pass);
            // (the intersections are always checked, as by the simplification: an intersecting result is rejected below)
            bool computed = pass.Compute();
            lap(phases, "pass", timer);
            if (computed == false || pass.Flips + pass.Moves + pass.Splits + pass.Collapses == 0)
                return null;
            DMesh3 m = new DMesh3(pass.Mesh, true);
            if (cancelF() || NotCleanReason(m, checkSelfIntersections) != "")
                return null;
            lap(phases, "check", timer);
            // (a configuration that widened the operations' tolerance beyond 0.95 maxDistance: no certificate by
            // construction, the Hausdorff check decides)
            if (!(pass.Tolerance <= 0.95 * maxDistance)) {
                hausdorffChecked = true;
                int subdivisions = 0;
                bool within = certified_within(m, wrap, maxDistance, cancelF, ref subdivisions);
                lap(phases, "certify", timer);
                return within ? m : null;
            }
            return m;
        }

        // (benchmarks) adds the time since the last lap to phases[name], if phases is given
        static void lap(Dictionary<string, long> phases, string name, Stopwatch timer)
        {
            if (phases == null)
                return;
            phases.TryGetValue(name, out long ms);
            phases[name] = ms + timer.ElapsedMilliseconds;
            timer.Restart();
        }

        // is m certified within maxDistance of mesh (one-sided Hausdorff upper bound, from m to mesh)?
        static bool certified_within(DMesh3 m, DMesh3 mesh, double maxDistance, Func<bool> cancelF, ref int hausdorffSubdivisions, DMeshAABBTree3 spatial = null)
        {
            // only the upper bound has to stay below maxDistance: a coarse tolerance first, a finer one if the
            // distance is close to maxDistance. With the patch bound: the large triangles of the result over the
            // many small, nearly flat ones of the mesh need few subdivisions (on the alpha wraps of the repair benchmark the check took 16 times less time)
            if (spatial == null)
                spatial = new DMeshAABBTree3(mesh, true);
            foreach (double tol in new double[] { 0.1, 0.01 }) {
                var hd = new MeshHausdorffDistance(m, mesh) { Symmetric = false, SpatialB = spatial, Tolerance = tol * maxDistance, CancelF = cancelF, PatchBound = true, StopAboveLowerBound = maxDistance };
                bool computed = hd.Compute();
                hausdorffSubdivisions += hd.Subdivisions;
                if (computed == false || !(hd.LowerBound <= maxDistance))
                    return false;
                if (hd.UpperBound <= maxDistance)
                    return true;
            }
            return false;
        }

        // the parts of m that do not cross themselves as one mesh, then each of the others, with its sign (MeshRobustRepairPartSigns); null if a sign is not certain
        static List<DMesh3> split_crossing_parts(DMesh3 m, List<Index2i> pairs, out List<int> sign)
        {
            var tree = new DMeshAABBTree3(m, true);
            List<MeshRobustRepairPartSigns.Part> parts = MeshRobustRepairPartSigns.Judge(m, tree);
            sign = new List<int>();
            if (parts.Any(p => p.Uncertain))
                return null;
            var partOf = new Dictionary<int, int>();
            for (int k = 0; k < parts.Count; ++k)
                foreach (int t in parts[k].Triangles)
                    partOf[t] = k;
            var crossing = new SortedSet<int>();
            foreach (Index2i pair in pairs ?? MeshRepairMetrics.SelfIntersectionPairs(m))
                if (partOf.TryGetValue(pair.a, out int a) && partOf.TryGetValue(pair.b, out int b) && a == b && parts[a].Sign != 0)
                    crossing.Add(a);
            var rest = new DMesh3(m);
            var meshes = new List<DMesh3> { rest };
            foreach (int k in crossing) {
                meshes.Add(new DSubmesh3(m, parts[k].Triangles).SubMesh);
                sign.Add(parts[k].Sign);
                foreach (int t in parts[k].Triangles)
                    rest.RemoveTriangle(t);
            }
            meshes[0] = new DMesh3(rest, true);
            return meshes;
        }

        // the solid of the mesh with its self-intersections resolved exactly, or null (ExactResolveReason says why)
        // (largestScale: the cleanups relative to the diagonal of the largest component, and a resolve clean but for the
        // degenerate area of NotCleanReason kept as scaleOnly)
        // (nonzero: the space that a part encloses the other way round is solid too (ResolveOpenInputs), in the resolve and in the checks)
        // Parts far from each other (partShare below 1): the cleanups may move surface by a fraction of the largest part only. Real triangles of a small part
        // can lie below the degenerate area of NotCleanReason, which is relative to all triangles, and then need more: where the result is not clean
        // that way, once more with the limit relative to all triangles, but only for triangles below that area (partShareRaised).
        // That limit can take a thin part along, so apply_core accepts such a result only where the limits of the scene succeed too and keep no part better (scene_limits_decide)
        DMesh3 resolve_exactly(DMesh3 from, DMesh3 input, bool orientByInput, bool largestScale = false, bool nonzero = false)
        {
            DMesh3 res = resolve_exactly_once(from, input, orientByInput, largestScale, nonzero);
            if (res != null || largestScale || nonzero || farParts || !(partShare < 1) || CancelF() || ExactResolveReason != "degenerate triangles")
                return res;
            double share = partShare;
            partShare = 1;
            partShareRaised = true;
            try {
                return raisedResult = resolve_exactly_once(from, input, orientByInput, largestScale, false);
            } finally {
                partShare = share;
                partShareRaised = false;
            }
        }
        bool partShareRaised;       // above the part's own limit
        DMesh3 raisedResult;        // the result of that run

        // while oriented_as_given resolves: the key of the input as given; else null
        string refusedAsGiven;

        DMesh3 resolve_exactly_once(DMesh3 from, DMesh3 input, bool orientByInput, bool largestScale, bool nonzero)
        {
            if (refusedAsGiven == null)
                return resolve_oriented(from, input, orientByInput, largestScale, nonzero, out _);
            int rounds = ExactResolveRoundsUsed, pairs = ExactResolvePrecomputedSelfPairsUsed, counts = ExactResolveSelfIntersections.Count, edits = ExactRoundingEdits.Count;
            DMesh3 res = resolve_oriented(from, input, orientByInput, largestScale, nonzero, out string key);
            if (res == null && key != null && CancelF() == false)
                resolves.Refused[key] = new MeshRobustRepairResolves.Refusal { Reason = ExactResolveReason, Rounds = ExactResolveRoundsUsed - rounds, SelfPairs = ExactResolvePrecomputedSelfPairsUsed - pairs,
                    SelfIntersections = ExactResolveSelfIntersections.GetRange(counts, ExactResolveSelfIntersections.Count - counts), Edits = ExactRoundingEdits.GetRange(edits, ExactRoundingEdits.Count - edits) };
            return res;
        }

        // key: of the first round, where refusedAsGiven is set (null: it did not come to it, or was refused before)
        DMesh3 resolve_oriented(DMesh3 from, DMesh3 input, bool orientByInput, bool largestScale, bool nonzero, out string key)
        {
            key = null;
            var timer = Stopwatch.StartNew();
            // components far apart (farParts): the cleanups are relative to the largest component from the first attempt on (they
            // collapsed or eroded the parts that are small next to the diagonal of all triangles, with Apply() true)
            bool relativeScale = largestScale || farParts;
            // inside-out parts flipped, so that the solid is where the winding number is positive (guessed from
            // the nesting of the components, or from the input's solid)
            int flipped = 0;
            DMesh3 m = orientByInput ? oriented_by_reference_cached(from, input, out flipped) : oriented_copy(from);
            add_phase("exact.orient", timer.ElapsedMilliseconds); timer.Restart();
            if (orientByInput && flipped == 0)
                return null;        // the same orientation as before: the same result (ExactResolveReason kept)
            // closed components of numerically zero volume (#1983, the rule of #1067), eg an open sheet that the repair stage capped with a
            // flat fill: exactly flat in one frame, a sub-ulp sliver in a rotated one, so its fate depended on the frame
            // (not with the nonzero rule: a part that crosses itself, eg a figure eight of two equal lobes, has no volume only because the region inside out counts against
            // the other, and that rule fills both; a flat part encloses nothing by it either)
            int thin = 0;
            double thinArea = 0;
            if (nonzero == false)
                m = DropThinComponents(m, out thin, out thinArea, ZeroVolumeUlpsLog, ZeroVolumeProvenance ? () => provenance_positions(input) : (Func<HashSet<Vector3d>>)null);
            bool closed = ExactMeshBoolean.IsWindingClosed(m);
            add_phase("exact.closed", timer.ElapsedMilliseconds); timer.Restart();
            if (closed == false) {
                ExactResolveReason = "not closed (winding number)";
                // (a scale cannot change that: the retry relative to the largest component is not tried for it)
                notClosedFrom = from;
                return null;
            }
            List<Index2i> gatePairs = null;
            long maxPieces = 0;     // (0: no limit)
            if (ExactResolveMaxPairs > 0) {
                gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, ExactResolveMaxPairs);
                add_phase("exact.gate", timer.ElapsedMilliseconds); timer.Restart();
                if (gatePairs.Count > ExactResolveMaxPairs) {
                    if (ExactResolveMaxPieces > ExactResolveMaxPairs) {
                        int most = (int)Math.Min(ExactResolveMaxPieces, int.MaxValue - 2);
                        gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, most);
                        add_phase("exact.gate", timer.ElapsedMilliseconds); timer.Restart();
                        maxPieces = gatePairs.Count > most ? 0 : ExactResolveMaxPieces;
                    }
                    if (maxPieces == 0) {
                        ExactResolveReason = "too many self-intersections";
                        return null;
                    }
                }
            }
            for (int round = 0; round < ExactResolveRounds; ++round) {
                if (CancelF())
                    return null;
                timer.Restart();
                var resolve = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false,
                    SafeRounding = SafeRounding, RoundingMaxDisplacement = RoundingMaxDisplacement, RoundingUlpFactor = RoundingUlpFactor,
                    RoundingAbsoluteTolerance = RoundingAbsoluteTolerance, StrictRounding = StrictRounding,
                    RoundingMaxPairTests = RoundingMaxPairTests, RoundingPairTestsDefectScale = RoundingPairTestsDefectScale,
                    RoundingPairTestsMaxGrowth = RoundingPairTestsMaxGrowth,
                    RoundingConflictSearch = false,     // (what the rounding leaves goes to the next round, and then to the wrap: as before)
                    // (every round's mesh is closed: the first by the IsWindingClosed check above, a later one because the round
                    // before continues only with a result whose NotCleanReason, without the self-intersection check, is empty. The
                    // opt-in is kept as a guard, as before the default of AllowOpenMeshes changed)
                    AllowOpenMeshes = true,
                    MaxPieces = maxPieces, EnableEarlyPieceBudgetCheck = maxPieces > 0,
                    // Round 0 only: gatePairs is the complete sorted superset G(m) of m's self-pairs (U(m) <= G(m)): the search for them
                    // did not stop at its limit; later rounds resolve modified res whose triangle IDs and pairs differ.
                    PrecomputedSelfPairs = (round == 0 && gatePairs != null) ? new IReadOnlyList<Index2i>[] { gatePairs, null } : null
                };
                // (the first round only: its result is the boundary of that solid, outward, and a later round resolves what the rounding left)
                bool insideOut = false;
                if (nonzero && round == 0) {
                    // (each part that crosses itself is a mesh of its own, so that the rule sees its winding number)
                    List<DMesh3> meshes = split_crossing_parts(m, gatePairs, out List<int> sign);
                    if (meshes == null) {
                        ExactResolveReason = "a part that crosses itself may be a cavity or a body";
                        return null;
                    }
                    resolve.Meshes = meshes;
                    resolve.PrecomputedSelfPairs = null;
                    resolve.WindingPredicate = (w) => {
                        int sum = w[0];
                        for (int k = 0; k < sign.Count; ++k) {
                            insideOut |= sign[k] * w[k + 1] < 0;
                            sum += sign[k] * Math.Abs(w[k + 1]);
                        }
                        return sum > 0;
                    };
                }
                if (refusedAsGiven != null && round == 0) {
                    string asked = MeshRobustRepairResolves.RefusalKey(MeshRobustRepairResolves.Key(m, resolve), refusedAsGiven, relativeScale, partShareRaised, partShare, lostPartInput != null, FullReading);
                    if (resolves.Refused.TryGetValue(asked, out MeshRobustRepairResolves.Refusal refused)) {
                        ExactResolveReason = refused.Reason;
                        ExactResolveRoundsUsed += refused.Rounds;
                        ExactResolvePrecomputedSelfPairsUsed += refused.SelfPairs;
                        ExactResolveSelfIntersections.AddRange(refused.SelfIntersections);
                        ExactRoundingEdits.AddRange(refused.Edits);
                        ++resolves.RepeatedResults;
                        return null;
                    }
                    key = asked;
                }
                MeshRobustRepairResolves.Outcome outcome = nonzero || resolves == null ? MeshRobustRepairResolves.Run(resolve) : resolves.Compute(m, resolve);
                DMesh3 res = outcome.Result;
                // (the solid of the attempts before, and a closed input decides every point: refused again)
                if (nonzero && round == 0 && insideOut == false && input_solid(input).WindingClosed)
                    return null;
                ExactResolveRounding = outcome.Rounding;
                SeparatedRounding = null;
                add_phase("exact.resolve", timer.ElapsedMilliseconds); timer.Restart();
                ExactResolveRoundsUsed++;
                ExactResolvePrecomputedSelfPairsUsed += outcome.UsedSelfPairs;
                // (a rounding that kept components only because their removal would have emptied a thin input's result,
                // #985: not clean, as an empty result was before; the wrap fallback takes it, as it did then)
                if (res == null || res.TriangleCount == 0 || (outcome.Rounding != null && outcome.Rounding.KeptWhenEmptied > 0)) {
                    ExactResolveReason = outcome.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean ? "rounding not clean (StrictRounding)"
                        : outcome.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded ? "too many self-intersections" : "resolve failed";
                    return null;
                }
                // slivers where intersection curves nearly meet: collapsed or flipped by the cleanup
                // (only checks up to "degenerate triangles": avoids running InconsistentlyOrientedEdges and FindInvertedComponents
                // here when the result is only tested for degenerate triangles and checked again after separation below)
                string reason = not_clean_before_orientation(res);
                // the safe rounding's count of intersections holds only for the mesh it returned
                bool editedAfterRounding = false;
                if (reason == "degenerate triangles") {
                    editedAfterRounding = true;
                    // (relative to the largest component, as the safe rounding, where the diagonal of all triangles would
                    // collapse real surface: a small part far from the rest must not make every other triangle
                    // degenerate; elsewhere relative to all triangles, as NotCleanReason, as before)
                    double scale = relativeScale ? MeshRepairMetrics.LargestComponentDiagonal(res) : MeshRepairMetrics.TriangleBounds(res).DiagonalLength;
                    // (how far the cleanups may move the surface: a fraction of the largest part)
                    double moveScale = partShare < 1 ? partShare * MeshRepairMetrics.TriangleBounds(res).DiagonalLength : double.NaN;
                    var cleanup = new MeshPostRepairCleanup(res) { ReferenceDiagonal = relativeScale ? scale : double.NaN, DisplacementDiagonal = moveScale, InvertedCache = applyCache?.Inverted };
                    // (above the part's own limit only what NotCleanReason calls degenerate is edited: a needle of a thin plate has a real area)
                    if (partShareRaised)
                        cleanup.MaxAspectRatio = double.PositiveInfinity;
                    cleanup.Apply();
                    bool seedClean = applyCache != null && cleanup.LastUnitScale == 1 && cleanup.FlippedComponents == 0 && res.IsCompact;
                    res = new DMesh3(res, true);
                    if (seedClean)
                        applyCache.Inverted.SeedEmpty(res);
                    // the cleanup keeps slivers whose collapse would distort or fold a neighbour: collapsed anyway,
                    // the self-intersections that can create are found below and resolved by the next round (so
                    // only when they are checked)
                    if (CheckSelfIntersections && not_clean_before_orientation(res) == "degenerate triangles"
                        && collapse_slivers(res, 1e-4, 5, scale > 0 && scale < double.PositiveInfinity ? scale : MeshRepairMetrics.TriangleBounds(res).DiagonalLength, moveScale) > 0)
                        res = new DMesh3(res, true);
                }
                // where solids touch (at a vertex or along an edge) Resolve gives manifold sheets with duplicated
                // vertices, which touch: separate them minimally
                var separated = new List<int>();
                SeparateTouchingVertices(res, SeparateFraction, separated);
                // (the separation can make new slivers and intersections: repaired again; without moves the safe
                // rounding's counts hold, there were no touching vertices)
                int si = -1;
                if (SafeRounding) {
                    var first = outcome.Rounding;
                    int edits = 0;
                    if (separated.Count == 0) {
                        // (the cleanup and CollapseSlivers above can add intersections, and ScaleNotFinite / OutsideRange
                        // skip the scan with RemainingIntersections == 0: then counted below by MeshRepairMetrics)
                        if (editedAfterRounding == false && first.ScaleNotFinite == false && first.OutsideRange == false)
                            si = first.RemainingIntersections;
                    } else {
                        // (all of the mesh: the edits at the former contacts, which the safe rounding must not
                        // make, are possible now. When the first rounding certified 0 remaining intersections and no
                        // post-rounding cleanup ran, SeparateTouchingVertices placed every vertex at a shared position
                        // in separated, so any pair of triangles with no vertex in separated is untouched, shares no
                        // coincident distinct vertices, and was already certified intersection-free by first)
                        Func<int, bool> cleanUntouched = null;
                        if (applyCache != null && editedAfterRounding == false && first.RemainingIntersections == 0
                            && first.ScaleNotFinite == false && first.OutsideRange == false) {
                            var isSeparated = new bool[res.MaxVertexID];
                            foreach (int vid in separated)
                                isSeparated[vid] = true;
                            cleanUntouched = (v) => v < isSeparated.Length && isSeparated[v] == false;
                        }
                        var rounding = new MeshRoundingRepair(res) {
                            MaxDisplacement = RoundingMaxDisplacement, UlpFactor = StrictRounding ? 0 : RoundingUlpFactor,
                            AbsoluteTolerance = StrictRounding ? 0 : RoundingAbsoluteTolerance, MaxPairTests = RoundingMaxPairTests,
                            PairTestsDefectScale = RoundingPairTestsDefectScale, PairTestsMaxGrowth = RoundingPairTestsMaxGrowth,
                            CleanUntouchedVertexF = cleanUntouched
                        };
                        if (resolves == null)
                            rounding.Apply();
                        else
                            rounding = resolves.Round(rounding, cleanUntouched == null ? null : separated);
                        if (rounding.UsedLocalNonExactScan)
                            ApplyCacheSeparatedLocalScans++;
                        SeparatedRounding = rounding;
                        edits = rounding.Collapses + rounding.Flips + rounding.Moves + rounding.Zips + rounding.VertexRemovals + rounding.RemovedTriangles;
                        if (edits > 0)
                            res = new DMesh3(res, true);
                        if (rounding.ScaleNotFinite == false && rounding.OutsideRange == false)
                            si = rounding.RemainingIntersections;
                    }
                    ExactRoundingEdits.Add(new Index2i(first.Collapses + first.Flips + first.Moves + first.Zips + first.VertexRemovals + first.RemovedTriangles, edits));
                }
                reason = not_clean_reason(res, false);
                // (clean but for the degenerate area of NotCleanReason: the rest of the checks as for a clean one)
                bool onlyScale = relativeScale && nonzero == false && reason == "degenerate triangles" && not_clean_reason_at_scale(res, applyCache?.Inverted) == "";
                if (onlyScale)
                    reason = "";
                if (reason == "" && CheckSelfIntersections) {
                    if (si < 0)
                        si = MeshRepairMetrics.SelfIntersections(res);
                    ExactResolveSelfIntersections.Add(si);
                    if (si > 0)
                        reason = "self-intersections";
                }
                add_phase("exact.check", timer.ElapsedMilliseconds); timer.Restart();
                if (reason == "self-intersections") {
                    // from rounding the new vertices (or the cleanup): tiny, resolved by the next round
                    ExactResolveReason = reason;
                    m = res;
                    continue;
                }
                if (reason != "") {
                    ExactResolveReason = reason;
                    return null;
                }
                {
                    double iou;
                    string differs = nonzero ? open_volume_check(input, res, out iou) : volume_check(input, res, out iou);
                    add_phase("exact.volume", timer.ElapsedMilliseconds);
                    if (differs != "") {
                        ExactResolveReason = differs;
                        if (onlyScale == false && nonzero == false)
                            refused_by_reading(from, res, thin, thinArea);
                        return null;
                    }
                    // (a rejected result must not leave its IoU: checked first)
                    if (topology_changed(from, res) && RejectTopologyChange) {
                        ExactResolveReason = "topology changed (genus " + GenusBefore.ToString(CultureInfo.InvariantCulture)
                            + " -> " + GenusAfter.ToString(CultureInfo.InvariantCulture) + ")";
                        return null;
                    }
                    if (MinVolumeIoU > 0)
                        RepairVolumeIoU = iou;
                }
                // components far apart compared to their size: the cleanups relative to the diagonal of all triangles may have
                // collapsed a part, which the IoU and the box of all triangles do not see: not accepted, the retry relative to the
                // largest component follows
                if (largestScale == false && lostPartInput != null && BypassEarlyLostPartChecks == false) {
                    if (lost_part(input, res)) {
                        ExactResolveReason = PartsLostFarReason;
                        lostFarRejected = true;
                        return null;
                    }
                    lostPartCheckedInput = input;
                    lostPartCheckedMesh = res;
                    lostPartCheckedStamp = res.ShapeTimestamp;
                }
                if (onlyScale) {
                    // (the first one: the repair result's before the input's)
                    if (scaleOnly == null) {
                        scaleOnly = res;
                        scaleOnlyFromInput = from == input;
                        scaleOnlyThin = thin;
                        scaleOnlyThinArea = thinArea * frameAreaBack();
                    }
                    ExactResolveReason = ScaleDisparity;
                    return null;
                }
                ExactResolveReason = "";
                ThinComponentsRemoved = thin;
                ThinComponentsArea = thinArea * frameAreaBack();
                return res;
            }
            return null;
        }

        // the area of the working frame in the caller's units (the frame scales lengths by frameScale)
        double frameAreaBack() { return 1 / (frameScale * frameScale); }

        /// <summary>
        /// m without its closed connected components of numerically zero volume (#1983) that come from no closed component of the input:
        /// MeshRoundingRepair.numerically_zero_volume, the rule of #1067 with its threshold of one unit in the last place (2 |V| / area below
        /// ulp of the component's largest coordinate, decided exactly; not decided, so kept, where that threshold is zero or subnormal, eg
        /// coordinates near 1e-110 whose volume underflows). The rounding repair removes such components of its result untouched by any edit;
        /// here the rule is applied to the resolve's input, where a component is united with the rest before the rounding repair sees it.
        /// Provenance (reviews of #2000): the repair stage can thin a real small solid of the input below one ulp (a bar of 2.6 ulps became
        /// 0.64 far from the origin), so such a component is kept if any of its vertices lies in P (provenancePositions, ProvenancePositions:
        /// the vertex positions of the qualifying components of the welded input, closed ones whatever their volume and open ones whose capped
        /// volume is not numerically zero, minus every position shared with a component that does not qualify). The repair stage moves some
        /// vertices (a collapse moves one end onto the other), so not every vertex of a thinned solid is at an input position, but the ones it
        /// did not move are, and those belong to that solid alone. A flat open sheet caps to zero volume and does not qualify: the positions it
        /// shares with a box (a vertex on the box's face or corner, a small cube at its corner) leave P, and its pseudo-solid (the sheet capped
        /// with a flat fill by the repair stage, the case of #1983) has no vertex in P and goes. The input, its repair result and m share the
        /// working frame, so positions compare exactly.
        /// Open components are never removed (they may close the rest by position). As the rounding repair with KeepWhenEmptied (#985, which
        /// ExactMeshBoolean sets where an input is itself thin): if every triangle of m would go, nothing is removed, and m is resolved as
        /// before. m itself if nothing goes. provenancePositions is called only if a component of m is numerically zero (null: no
        /// provenance, every such component goes).
        /// zeroVolumeUlps (tests): the thickness 2 |V| / area of each closed component, in units in the last place of its largest coordinate.
        /// </summary>
        internal DMesh3 DropThinComponents(DMesh3 m, out int removed, out double removedArea, List<double> zeroVolumeUlps = null,
            Func<HashSet<Vector3d>> provenancePositions = null)
        {
            removed = 0;
            removedArea = 0;
            if (m.TriangleCount == 0)
                return m;
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var drop = new List<int>();
            HashSet<Vector3d> real = null;
            foreach (var comp in comps.Components) {
                var list = new List<int>(comp.Indices);
                if (zero_volume_closed(m, list, out double area, out double ulps) == false) {
                    if (ulps >= 0)
                        zeroVolumeUlps?.Add(ulps);
                    continue;
                }
                zeroVolumeUlps?.Add(ulps);
                if (provenancePositions != null) {
                    real = real ?? provenancePositions();
                    bool fromReal = false;
                    foreach (int t in list) {
                        Index3i tv = m.GetTriangle(t);
                        fromReal |= real.Contains(m.GetVertex(tv.a)) || real.Contains(m.GetVertex(tv.b)) || real.Contains(m.GetVertex(tv.c));
                        if (fromReal)
                            break;
                    }
                    if (fromReal)
                        continue;
                }
                drop.AddRange(list);
                removed++;
                removedArea += area;
            }
            if (removed > 0 && drop.Count == m.TriangleCount) {
                // (every triangle would go: kept, as the rounding repair's KeepWhenEmptied)
                removed = 0;
                removedArea = 0;
                return m;
            }
            if (removed == 0)
                return m;
            var copy = new DMesh3(m);
            foreach (int t in drop)
                copy.RemoveTriangle(t, true, false);
            return new DMesh3(copy, true);
        }

        // whether the triangles list of m form a closed component of numerically zero volume (MeshRoundingRepair.numerically_zero_volume
        // with the sums of its measure_components_before, relative to the component's first vertex); area its computed area, ulps its
        // thickness 2 |V| / area in units in the last place of its largest coordinate (-1 for an open component)
        static bool zero_volume_closed(DMesh3 m, List<int> list, out double area, out double ulps)
        {
            area = 0;
            ulps = -1;
            foreach (int t in list) {
                Index3i te = m.GetTriEdges(t);
                if (m.IsBoundaryEdge(te.a) || m.IsBoundaryEdge(te.b) || m.IsBoundaryEdge(te.c))
                    return false;
            }
            Vector3d o = m.GetVertex(m.GetTriangle(list[0]).a), a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
            double volume = 0, tripleNorms = 0, largest = 0;
            foreach (int t in list) {
                m.GetTriVertices(t, ref a, ref b, ref d);
                area += 0.5 * (b - a).Cross(d - a).Length;
                volume += (a - o).Dot((b - o).Cross(d - o)) / 6;
                tripleNorms += (a - o).Length * (b - o).Length * (d - o).Length;
                largest = Math.Max(largest, Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, d.MaxAbs)));
            }
            ulps = 2 * Math.Abs(volume) / area / MeshRobustRepairLostArea.Ulp(largest);
            return MeshRoundingRepair.numerically_zero_volume(m, list, volume, area, largest, tripleNorms);
        }

        // the positions P of DropThinComponents' provenance (reviews of #2000): the vertex positions of the qualifying connected components of
        // input (the welded input), minus every position that is also a vertex of a component that does not qualify. A component qualifies
        // if it is closed, whatever its volume, or open with a capped volume that is not numerically zero (CappedZeroVolume). A flat open
        // sheet caps to zero volume and does not qualify, so the positions it shares with a box (a vertex of its interior or boundary on the
        // box's face or corner, a cube at its corner) are not in P, and its pseudo-solid has no vertex in P. One pass over input: the
        // components, and per open component its own boundary (O(n log n) in all, the buffers reused across components)
        internal static HashSet<Vector3d> ProvenancePositions(DMesh3 input)
        {
            var qualifying = new HashSet<Vector3d>();
            var other = new HashSet<Vector3d>();
            var comps = new MeshConnectedComponents(input);
            comps.FindConnectedT();
            var cap = new CapBuffers();
            for (int c = 0; c < comps.Count; ++c) {
                int[] tris = comps.Components[c].Indices;
                bool qualifies = CappedZeroVolume(input, tris, cap) == false;
                HashSet<Vector3d> into = qualifies ? qualifying : other;
                foreach (int t in tris) {
                    Index3i tv = input.GetTriangle(t);
                    into.Add(input.GetVertex(tv.a));
                    into.Add(input.GetVertex(tv.b));
                    into.Add(input.GetVertex(tv.c));
                }
            }
            qualifying.ExceptWith(other);
            return qualifying;
        }

        /// <summary>
        /// input without the flat open sheets that cross a solid of it (#2010). The input's solid of the volume checks is where the
        /// generalized winding number exceeds 0.5. An open sheet adds up to about +-0.5 next to it, so two crossing flat sheets, oriented
        /// alike, read as a solid in the wedge between them: the unit box with two crossing sheets through its top read IoU 0.94 against
        /// that reading, in every frame, so the exact resolve's box was refused, and the solidify grid, which depends on the frame, was
        /// taken. Such a sheet has no solid: its capped pseudo-solid is dropped before the resolve's union (DropThinComponents), so it adds
        /// none to the reference either. A component is left out if all three hold:
        /// - it is flat: open, with a capped volume that is numerically zero (CappedZeroVolume; the components that do not qualify in
        ///   ProvenancePositions);
        /// - it crosses a solid: one of its vertices is clearly inside the other components and one clearly outside (their winding number
        ///   above 0.75 and below 0.25, the flat components all left out). The faces of a polygon soup, with gaps between them or meeting
        ///   at T-junctions, and the flat caps of a coin cross no solid, and a solid made of them keeps its reference (review of #2010);
        /// - it is not a face of a solid: fewer than half of its boundary vertices lie on another component (within a hundredth of the
        ///   shortest edge of positive length at the vertex, the weld scale of OrientedReference), eg not a coin's cap where the coin
        ///   passes through a box. Two crossing sheets share only the ends of their crossing line.
        /// input itself if nothing is left out, and if the components that are not flat have no triangle (then there is no solid either way).
        /// (DropThinComponents needs no "face of a solid" exception: it removes closed components of numerically zero volume of the
        /// resolve's input, the repair stage's caps, and keeps any with a vertex at an exclusive position of a qualifying input component;
        /// a face of a soup is open, and a soup solid that the repair stage closes has a real volume)
        /// </summary>
        internal static DMesh3 WithoutFlatSheets(DMesh3 input)
        {
            bool open = false;
            foreach (int eid in input.BoundaryEdgeIndices()) {
                open = true;
                break;
            }
            if (open == false)
                return input;
            var comps = new MeshConnectedComponents(input);
            comps.FindConnectedT();
            var cap = new CapBuffers();
            List<int> flat = null;
            int flatTriangles = 0;
            for (int c = 0; c < comps.Count; ++c) {
                int[] tris = comps.Components[c].Indices;
                if (CappedZeroVolume(input, tris, cap)) {
                    (flat = flat ?? new List<int>()).Add(c);
                    flatTriangles += tris.Length;
                }
            }
            if (flat == null || flatTriangles == input.TriangleCount)
                return input;
            // the other components and their winding number
            var solid = new DMesh3(input);
            foreach (int c in flat)
                foreach (int t in comps.Components[c].Indices)
                    solid.RemoveTriangle(t, false);
            var solidTree = new DMeshAABBTree3(solid, true);
            int[] componentOf = new int[input.MaxTriangleID];
            for (int k = 0; k < comps.Count; ++k)
                foreach (int t in comps.Components[k].Indices)
                    componentOf[t] = k;
            // (the two conditions are pure functions of the component, so their order does not change the set left out, and the order is a
            // question of cost. A winding number of the solid is a sum over all its triangles on a soup (direct sum) and over its boundary
            // edges on an open mesh, 0.6 ms at 167,000 triangles; a closed solid costs a single ray, one with a few holes a few edges. With
            // many flat components (one query per vertex of each) against such a solid, the face-of-a-solid test goes first, a
            // nearest-triangle query per boundary vertex: the unwelded soup of a solid has thousands of flat components, each a face of the
            // solid, which it spares the winding numbers; and the winding numbers of a position are kept, a soup repeats every position
            // at each triangle that has it. It costs the tree over the input, about 0.25 microseconds a triangle, and a winding number
            // about 15 nanoseconds a unit of its size w (the triangles, or the boundary edges of the winding cache), so it is chosen where
            // flat components * w >= 16 * input triangles; the cache is built by the first query anyway. Otherwise the order and the
            // lazy tree are as before)
            ExactWindingCache winding = solidTree.GetExactWindingCache();
            long windingSize = winding.UseDirectSum ? winding.TriangleCount : winding.BoundaryCount;
            bool faceFirst = flat.Count * windingSize >= 16L * input.TriangleCount;
            DMeshAABBTree3 tree = null;
            // (with that many queries the two caches of the fast sum pay: 538 s to 10 s on a file of 181,000 loose triangles. Its answers are those of the full sum)
            var solidWinding = new SolidBooleanPipeline.ResultCheck.WindingNumber(solidTree, faceFirst ? SolidBooleanPipeline.ResultCheck.WindingNumber.FastTerms : int.MaxValue);
            var windingAt = faceFirst ? new Dictionary<(long, long, long), int>() : null;
            List<int> leaveOut = null;
            foreach (int c in flat) {
                int[] tris = comps.Components[c].Indices;
                if (faceFirst) {
                    tree = tree ?? new DMeshAABBTree3(input, true);
                    if (bounds_other_components(input, tris, c, componentOf, tree))
                        continue;
                    if (crosses_solid(input, tris, solidWinding, windingAt) == false)
                        continue;
                } else {
                    if (crosses_solid(input, tris, solidWinding, null) == false)
                        continue;
                    tree = tree ?? new DMeshAABBTree3(input, true);
                    if (bounds_other_components(input, tris, c, componentOf, tree))
                        continue;
                }
                (leaveOut = leaveOut ?? new List<int>()).AddRange(tris);
            }
            if (leaveOut == null)
                return input;
            var m = new DMesh3(input);
            foreach (int t in leaveOut)
                m.RemoveTriangle(t, false);
            return m;
        }

        // test hook: the winding numbers WithoutFlatSheets evaluated on this thread (one per distinct position of a flat component not spared by
        // the face-of-a-solid condition)
        [ThreadStatic] internal static long WindingQueriesOfFlatSheets;

        // whether the component tris has a vertex inside solid (winding number above 0.75) and one outside (below 0.25); the
        // side of a position is kept in windingAt, if given
        static bool crosses_solid(DMesh3 input, int[] tris, SolidBooleanPipeline.ResultCheck.WindingNumber solid, Dictionary<(long, long, long), int> windingAt)
        {
            bool inside = false, outside = false;
            var seen = new HashSet<int>();
            foreach (int t in tris) {
                Index3i tv = input.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    if (seen.Add(tv[k]) == false)
                        continue;
                    Vector3d p = input.GetVertex(tv[k]);
                    // (by the bits of the coordinates: -0 and +0 are two positions here; no cache: each position is queried)
                    var key = (BitConverter.DoubleToInt64Bits(p.x), BitConverter.DoubleToInt64Bits(p.y), BitConverter.DoubleToInt64Bits(p.z));
                    int side;
                    if (windingAt == null || windingAt.TryGetValue(key, out side) == false) {
                        ++WindingQueriesOfFlatSheets;
                        side = solid.Side(p, 0.25, 0.75);
                        if (windingAt != null)
                            windingAt[key] = side;
                    }
                    inside |= side > 0;
                    outside |= side < 0;
                    if (inside && outside)
                        return true;
                }
            }
            return false;
        }

        // whether vertex v of mesh lies on a triangle that tree's filter lets through: closer than a hundredth of the shortest edge of positive
        // length at v (the weld scale of OrientedReference; no such edge: no). Shared by WithoutFlatSheets (#2010) and CapCurvedSheets (#2011)
        static bool on_filtered_triangle(DMesh3 mesh, int v, DMeshAABBTree3 tree)
        {
            Vector3d p = mesh.GetVertex(v);
            double shortest = double.PositiveInfinity;
            foreach (int w in mesh.VtxVerticesItr(v)) {
                double d = p.Distance(mesh.GetVertex(w));
                if (d > 0)
                    shortest = Math.Min(shortest, d);
            }
            double tol = 0.01 * shortest;
            return tol > 0 && tol < double.PositiveInfinity && tree.FindNearestTriangle(p, tol) != DMesh3.InvalidID;
        }

        // whether at least half of the boundary vertices of the component tris (number c in componentOf) lie on a triangle of another
        // component: closer than a hundredth of the shortest edge of positive length at the vertex (none: not on another component)
        static bool bounds_other_components(DMesh3 input, int[] tris, int c, int[] componentOf, DMeshAABBTree3 tree)
        {
            var boundary = new HashSet<int>();
            foreach (int t in tris) {
                Index3i tv = input.GetTriangle(t), te = input.GetTriEdges(t);
                for (int k = 0; k < 3; ++k)
                    if (input.IsBoundaryEdge(te[k])) {
                        boundary.Add(tv[k]);
                        boundary.Add(tv[(k + 1) % 3]);
                    }
            }
            int on = 0;
            tree.TriangleFilterF = t => componentOf[t] != c;
            try {
                foreach (int v in boundary)
                    if (on_filtered_triangle(input, v, tree))
                        ++on;
            } finally {
                tree.TriangleFilterF = null;
            }
            return 2 * on >= boundary.Count;
        }

        // the buffers of CappedZeroVolume, reused across the components of one ProvenancePositions
        internal sealed class CapBuffers
        {
            internal readonly List<long> Edges = new List<long>();       // directed boundary edges (from << 32 | to), sorted
            internal readonly List<bool> Used = new List<bool>();
            internal readonly List<CanonicalTriangle> Triangles = new List<CanonicalTriangle>();
            internal readonly List<int> Corners = new List<int>();
            internal readonly List<int> LoopVertices = new List<int>();   // the loops of BoundaryLoops, one after the other
            internal readonly List<int> LoopStarts = new List<int>();     // where each starts in LoopVertices, then LoopVertices.Count
        }

        // a triangle rotated to start at its smallest vertex id (a, b, c in its own orientation); ordered by its sorted vertex-id triple,
        // then by b (the two orientations of one vertex set), so the order of a component's triangles depends on their vertex ids only
        internal struct CanonicalTriangle
        {
            internal int A, B, C;
            internal CanonicalTriangle(Index3i tv)
            {
                int k = tv.a <= tv.b && tv.a <= tv.c ? 0 : (tv.b <= tv.c ? 1 : 2);
                A = tv[k]; B = tv[(k + 1) % 3]; C = tv[(k + 2) % 3];
            }
            internal static readonly Comparison<CanonicalTriangle> Order = (x, y) => {
                int c = x.A.CompareTo(y.A);
                if (c != 0) return c;
                c = Math.Min(x.B, x.C).CompareTo(Math.Min(y.B, y.C));
                if (c != 0) return c;
                c = Math.Max(x.B, x.C).CompareTo(Math.Max(y.B, y.C));
                return c != 0 ? c : x.B.CompareTo(y.B);
            };
        }

        /// <summary> (tests) the curved open sheets the last Apply() capped before the repair stage (CapCurvedSheets), and those whose cap was refused </summary>
        internal int CurvedSheetsCapped { get; private set; }
        internal int CurvedSheetCapsRefused { get; private set; }

        /// <summary>
        /// #2011: caps the qualifying curved open sheets of mesh before the repair stage, in place (the caps stay in Mesh also where Apply()
        /// is false or cancelled, as the repair stage's own changes do); returns how many. The repair stage's hole fill
        /// (MinimalHoleFill, MeshAutoRepair) chooses its triangulation by floating-point comparisons against absolute tolerances, so on a
        /// non-planar loop with near ties (a half-cylinder sheet) it chose a different fill in each frame, a thin lens hugging the sheet, and
        /// the resolve kept frame-dependent pieces of it. Here a component is capped if it is open, qualifies (its capped volume is not
        /// numerically zero, CappedZeroVolume: a flat sheet is left to DropThinComponents), its boundary closes into consistently oriented
        /// loops (BoundaryLoops, canonical), and it crosses the solid of the closed components (a vertex with their winding number above
        /// 0.75 and one below 0.25: the resolve unions its cap with them). An open part on its own (an open sphere, a bowl, a cube without a
        /// face) keeps the repair stage's fill, as before, and so do a component whose loops all have 3 vertices (the repair stage fills
        /// such a loop with its triangle: nothing to choose), a component with a boundary vertex on another open component (a patch of a solid
        /// stored apart, eg two hemispheres or a tube and its end disks, which the repair stage welds), and every component with RepairF or
        /// ConfigureRepair (the caller's repair stage or its settings). Limits: the centroid and the exact checks read the rounded
        /// coordinates of the frame, so a cap that nearly touches the sheet can be taken in one rotated frame and refused in another (the
        /// 2^k scales give the same decision bit for bit); a sheet whose vertices all lie outside the solid is not capped, even where its
        /// triangles pass through it. The cap of a loop of 3 is its triangle, of a longer loop the fan from its centroid (a
        /// new vertex, the mean of the loop's vertices in loop order), (c, v[i+1], v[i]): against the boundary's direction, oriented as the
        /// component. The choice depends on the vertex ids only, so it is the same in every frame (the 2^k scales bit for bit). A cap is
        /// taken only if it is valid, exactly: no cap triangle degenerate (ExactTriangleIntersection.IsDegenerate) and no intersection
        /// beyond shared vertices and edges among the component's triangles and its caps (the exact test of
        /// MeshRepairMetrics.HasSelfIntersections); otherwise (eg a C-shaped loop, whose fan folds over itself) the component stays open,
        /// as before, and is counted in refused. Components that do not qualify, closed ones and those without such loops are not touched
        /// </summary>
        internal static int CapCurvedSheets(DMesh3 mesh, out int refused)
        {
            refused = 0;
            bool open = false;
            foreach (int eid in mesh.BoundaryEdgeIndices()) {
                open = true;
                break;
            }
            if (open == false)
                return 0;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var b = new CapBuffers();
            var plans = new List<CapPlan>();
            SolidBooleanPipeline.ResultCheck.WindingNumber solidWinding = null;
            DMeshAABBTree3 meshTree = null;
            int[] componentOf = null;
            bool[] openComponent = null;
            for (int c = 0; c < comps.Count; ++c) {
                int[] tris = comps.Components[c].Indices;
                if (CappedZeroVolume(mesh, tris, b) || BoundaryLoops(mesh, tris, b) == false || only_triangle_loops(b))
                    continue;
                // (only a sheet that crosses the solid of the closed components: the resolve unions its cap with them)
                if (solidWinding == null) {
                    var solid = new DMesh3();
                    var map = new Dictionary<int, int>();
                    Func<int, int> id = v => {
                        if (map.TryGetValue(v, out int w) == false)
                            map[v] = w = solid.AppendVertex(mesh.GetVertex(v));
                        return w;
                    };
                    for (int k = 0; k < comps.Count; ++k)
                        if (closed_component(mesh, comps.Components[k].Indices))
                            foreach (int t in comps.Components[k].Indices) {
                                Index3i tv = mesh.GetTriangle(t);
                                solid.AppendTriangle(id(tv.a), id(tv.b), id(tv.c));
                            }
                    if (solid.TriangleCount == 0)
                        return 0;
                    // (closed parts: one ray for each query)
                    solidWinding = new SolidBooleanPipeline.ResultCheck.WindingNumber(solid, int.MaxValue);
                }
                if (crosses_solid(mesh, tris, solidWinding, null) == false)
                    continue;
                // (a boundary vertex on another open component: a patch of a solid stored apart (two hemispheres, a tube and its end disks),
                // which the repair stage's weld and crack repair join; the cap would close it on its own)
                if (componentOf == null) {
                    componentOf = new int[mesh.MaxTriangleID];
                    openComponent = new bool[comps.Count];
                    for (int k = 0; k < comps.Count; ++k) {
                        openComponent[k] = closed_component(mesh, comps.Components[k].Indices) == false;
                        foreach (int t in comps.Components[k].Indices)
                            componentOf[t] = k;
                    }
                    meshTree = new DMeshAABBTree3(mesh, true);
                }
                if (boundary_touches_other(mesh, tris, c, componentOf, openComponent, meshTree))
                    continue;
                // (CappedZeroVolume false and loops: open, consistently oriented, a capped volume that is not numerically zero)
                CapPlan plan = cap_plan(mesh, b);
                if (cap_valid(mesh, tris, plan))
                    plans.Add(plan);
                else
                    ++refused;
            }
            int capped = 0;
            foreach (CapPlan plan in plans) {
                var ids = new int[plan.Centroids.Count];
                for (int k = 0; k < ids.Length; ++k)
                    ids[k] = mesh.AppendVertex(plan.Centroids[k]);
                foreach (Index3i t in plan.Triangles) {
                    // (cap_valid appended the same triangles to a copy of the component; the mesh refuses one only at an edge with two
                    // triangles already, and the cap's edges are the component's boundary edges, which no other component shares, and edges
                    // at the new centroids: unreachable)
                    if (mesh.AppendTriangle(plan.Id(t.a, ids), plan.Id(t.b, ids), plan.Id(t.c, ids)) < 0)
                        throw new InvalidOperationException("MeshRobustRepair.CapCurvedSheets: a valid cap was refused by the mesh");
                }
                ++capped;
            }
            return capped;
        }

        // whether a boundary vertex of the component tris (number c in componentOf) lies on a triangle of another open component, or on a
        // triangle of its own component that is not incident to it (an unwelded seam): closer than a hundredth of the shortest edge of
        // positive length at the vertex (the weld scale of OrientedReference). (A closed component is a solid of its own: a sheet that
        // touches it is no patch of it)
        static bool boundary_touches_other(DMesh3 mesh, int[] tris, int c, int[] componentOf, bool[] open, DMeshAABBTree3 tree)
        {
            int current = -1;
            // (another open component, or a triangle of this one that is not incident to the vertex: an unwelded seam, eg the columns u = 0
            // and u = 1 of a UV sphere a rounding apart, which the repair stage's weld joins)
            tree.TriangleFilterF = t => {
                if (componentOf[t] != c)
                    return open[componentOf[t]];
                Index3i tv = mesh.GetTriangle(t);
                return tv.a != current && tv.b != current && tv.c != current;
            };
            try {
                var seen = new HashSet<int>();
                foreach (int t in tris) {
                    Index3i tv = mesh.GetTriangle(t), te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        if (mesh.IsBoundaryEdge(te[k]) == false)
                            continue;
                        foreach (int v in new[] { tv[k], tv[(k + 1) % 3] }) {
                            if (seen.Add(v) == false)
                                continue;
                            current = v;
                            if (on_filtered_triangle(mesh, v, tree))
                                return true;
                        }
                    }
                }
                return false;
            } finally {
                tree.TriangleFilterF = null;
            }
        }

        // every loop of b has 3 vertices: the repair stage fills each with that triangle, nothing to choose
        static bool only_triangle_loops(CapBuffers b)
        {
            for (int l = 0; l + 1 < b.LoopStarts.Count; ++l)
                if (b.LoopStarts[l + 1] - b.LoopStarts[l] != 3)
                    return false;
            return true;
        }

        static bool closed_component(DMesh3 mesh, int[] tris)
        {
            foreach (int t in tris) {
                Index3i te = mesh.GetTriEdges(t);
                if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c))
                    return false;
            }
            return true;
        }


        // the cap triangles of one component: vertex ids of the mesh, and -1 - k for its k-th centroid
        sealed class CapPlan
        {
            internal readonly List<Vector3d> Centroids = new List<Vector3d>();
            internal readonly List<Index3i> Triangles = new List<Index3i>();
            internal int Id(int v, int[] centroidIds) => v >= 0 ? v : centroidIds[-1 - v];
            internal Vector3d Position(DMesh3 mesh, int v) => v >= 0 ? mesh.GetVertex(v) : Centroids[-1 - v];
        }

        // the caps of the loops in b (BoundaryLoops): a loop of 3 its triangle, a longer one the fan from its centroid
        static CapPlan cap_plan(DMesh3 mesh, CapBuffers b)
        {
            var plan = new CapPlan();
            List<int> loops = b.LoopVertices;
            for (int l = 0; l + 1 < b.LoopStarts.Count; ++l) {
                int first = b.LoopStarts[l], end = b.LoopStarts[l + 1], n = end - first;
                if (n == 3) {
                    plan.Triangles.Add(new Index3i(loops[first], loops[first + 2], loops[first + 1]));
                    continue;
                }
                var sum = Vector3d.Zero;
                for (int i = first; i < end; ++i)
                    sum += mesh.GetVertex(loops[i]);
                plan.Centroids.Add(sum / n);
                int c = -plan.Centroids.Count;
                for (int i = 0; i < n; ++i)
                    plan.Triangles.Add(new Index3i(c, loops[first + (i + 1) % n], loops[first + i]));
            }
            return plan;
        }

        // the caps valid (exact): no cap triangle and no triangle of the component degenerate, and no intersection beyond shared vertices
        // and edges among the component's triangles and the caps (also none within the component: a self-intersecting sheet is not capped)
        static bool cap_valid(DMesh3 mesh, int[] tris, CapPlan plan)
        {
            var test = new DMesh3();
            var map = new Dictionary<int, int>();
            Func<int, int> id = v => {
                if (map.TryGetValue(v, out int w) == false)
                    map[v] = w = test.AppendVertex(plan.Position(mesh, v));
                return w;
            };
            foreach (Index3i t in plan.Triangles) {
                var T = new Triangle3d(plan.Position(mesh, t.a), plan.Position(mesh, t.b), plan.Position(mesh, t.c));
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    return false;
            }
            foreach (int t in tris) {
                Index3i tv = mesh.GetTriangle(t);
                // (a degenerate triangle of the sheet: the exact test skips it, so a cap through it would not be seen)
                var S = new Triangle3d(mesh.GetVertex(tv.a), mesh.GetVertex(tv.b), mesh.GetVertex(tv.c));
                if (ExactTriangleIntersection.IsDegenerate(ref S))
                    return false;
                if (test.AppendTriangle(id(tv.a), id(tv.b), id(tv.c)) < 0)
                    return false;
            }
            foreach (Index3i t in plan.Triangles)
                if (test.AppendTriangle(id(t.a), id(t.b), id(t.c)) < 0)
                    return false;
            return MeshRepairMetrics.HasSelfIntersections(test) == false;
        }

        /// <summary>
        /// The boundary loops of the open component tris of input, canonical (CappedZeroVolume): its edges with one triangle, directed as
        /// that triangle has them, sorted by (start, end) vertex id; a loop starts at the smallest unused start and follows the edge from the
        /// current vertex with the smallest end vertex id. Into b.LoopVertices, loop l from b.LoopStarts[l] to b.LoopStarts[l + 1] (exclusive,
        /// its first vertex not repeated). false (no loops) for a closed component, for an interior edge that its two triangles use in the
        /// same direction (inconsistently oriented), and for a boundary that does not close into loops (an open span)
        /// </summary>
        internal static bool BoundaryLoops(DMesh3 input, int[] tris, CapBuffers b)
        {
            List<long> edges = b.Edges;
            edges.Clear();
            b.LoopVertices.Clear();
            b.LoopStarts.Clear();
            foreach (int t in tris) {
                Index3i tv = input.GetTriangle(t), te = input.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    int from = tv[k], to = tv[(k + 1) % 3];
                    if (input.IsBoundaryEdge(te[k])) {
                        edges.Add(((long)from << 32) | (uint)to);
                    } else {
                        // an interior edge: its other triangle must use it from to to from
                        Index2i et = input.GetEdgeT(te[k]);
                        Index3i ov = input.GetTriangle(et.a == t ? et.b : et.a);
                        if ((ov.a == from && ov.b == to) || (ov.b == from && ov.c == to) || (ov.c == from && ov.a == to))
                            return false;   // (inconsistently oriented)
                    }
                }
            }
            if (edges.Count == 0)
                return false;
            edges.Sort();
            List<bool> used = b.Used;
            used.Clear();
            for (int i = 0; i < edges.Count; ++i)
                used.Add(false);
            List<int> loops = b.LoopVertices;
            int next = 0;
            while (true) {
                while (next < edges.Count && used[next])
                    ++next;
                if (next == edges.Count)
                    break;
                // a loop: from the smallest unused start, each step the unused edge of the current vertex with the smallest end
                b.LoopStarts.Add(loops.Count);
                int start = (int)(edges[next] >> 32), cur = (int)(uint)edges[next];
                used[next] = true;
                loops.Add(start);
                while (cur != start) {
                    int e = first_unused_from(edges, used, cur);
                    if (e < 0)
                        return false;       // (an open span: the boundary does not close)
                    used[e] = true;
                    loops.Add(cur);
                    cur = (int)(uint)edges[e];
                }
            }
            b.LoopStarts.Add(loops.Count);
            return true;
        }

        /// <summary>
        /// Whether the open component tris of input has a numerically zero volume (MeshRoundingRepair.numerically_zero_volume, the rule of
        /// #1067) once its boundary loops are capped; false for a closed component (it is not capped and qualifies whatever its volume), for
        /// one whose boundary does not close into loops, and for one with an interior edge whose two triangles use it in the same direction
        /// (inconsistently oriented: the capped surface would not be closed, its volume would depend on the reference point): those qualify,
        /// kept, the conservative side. Canonical (reviews of #2000): the decision, and the floating-point sums it starts from, depend on the
        /// triangles and their vertex ids only, not on the order of the triangles. The boundary is the component's own (a bowtie vertex
        /// shared with another component does not lead into it): its edges with one triangle, directed as that triangle has them, sorted by
        /// (start, end) vertex id. A loop starts at the smallest unused start and follows the edge from the current vertex with the smallest
        /// end vertex id; it starts at its smallest vertex. Its cap is the fan from its first vertex v0, (v0, v[i+1], v[i]), against the
        /// boundary's direction, so the capped surface is oriented as the component. The cap is only a volume sum: a fan triangle along an
        /// existing edge of the component is not refused. The sums run over the component's triangles in their canonical order
        /// (CanonicalTriangle), then the caps in loop order, relative to the component's smallest vertex id.
        /// </summary>
        internal static bool CappedZeroVolume(DMesh3 input, int[] tris, CapBuffers buffers = null)
        {
            var b = buffers ?? new CapBuffers();
            if (BoundaryLoops(input, tris, b) == false)
                return false;       // (closed, inconsistently oriented, or an open span: the component qualifies)
            List<CanonicalTriangle> sorted = b.Triangles;
            sorted.Clear();
            foreach (int t in tris)
                sorted.Add(new CanonicalTriangle(input.GetTriangle(t)));
            sorted.Sort(CanonicalTriangle.Order);
            List<int> corners = b.Corners;
            corners.Clear();
            foreach (CanonicalTriangle ct in sorted) {
                corners.Add(ct.A); corners.Add(ct.B); corners.Add(ct.C);
            }
            List<int> loops = b.LoopVertices;
            for (int l = 0; l + 1 < b.LoopStarts.Count; ++l) {
                int first = b.LoopStarts[l], end = b.LoopStarts[l + 1];
                for (int i = first + 1; i + 1 < end; ++i) {
                    corners.Add(loops[first]); corners.Add(loops[i + 1]); corners.Add(loops[i]);
                }
            }
            int count = corners.Count / 3;
            // (corners[0]: the first canonical triangle starts at the component's smallest vertex id)
            Vector3d o = input.GetVertex(corners[0]);
            double area = 0, volume = 0, tripleNorms = 0, largest = 0;
            for (int k = 0; k < count; ++k) {
                Vector3d pa = input.GetVertex(corners[3 * k]), pb = input.GetVertex(corners[3 * k + 1]), pc = input.GetVertex(corners[3 * k + 2]);
                area += 0.5 * (pb - pa).Cross(pc - pa).Length;
                volume += (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
            }
            return MeshRoundingRepair.numerically_zero_volume(count, () => {
                var index = new Dictionary<int, int>();
                var xyz = new List<double>();
                var ids = new int[corners.Count];
                for (int k = 0; k < corners.Count; ++k) {
                    if (index.TryGetValue(corners[k], out int id) == false) {
                        index[corners[k]] = id = xyz.Count / 3;
                        Vector3d p = input.GetVertex(corners[k]);
                        xyz.Add(p.x); xyz.Add(p.y); xyz.Add(p.z);
                    }
                    ids[k] = id;
                }
                return (xyz.ToArray(), ids);
            }, volume, area, largest, tripleNorms);
        }

        // the first unused edge in edges (sorted by start, then end) that starts at v: the one with the smallest end; -1 if none
        static int first_unused_from(List<long> edges, List<bool> used, int v)
        {
            long key = (long)v << 32;
            int lo = 0, hi = edges.Count;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (edges[mid] < key) lo = mid + 1; else hi = mid;
            }
            for (int i = lo; i < edges.Count && (edges[i] >> 32) == v; ++i)
                if (used[i] == false)
                    return i;
            return -1;
        }

        // sets TopologyChanged, GenusBefore and GenusAfter for the exact resolve of from into res (judged only if from
        // is closed and has no bowtie vertices); returns TopologyChanged
        bool topology_changed(DMesh3 from, DMesh3 res)
        {
            var before = MeshTopologySummary.Compute(from);
            if (before.BoundaryEdges > 0 || before.BowtieVertices > 0) {
                TopologyChanged = false;
                GenusBefore = GenusAfter = double.NaN;
                return false;
            }
            var after = MeshTopologySummary.Compute(res);
            GenusBefore = before.Genus;
            GenusAfter = after.Genus;
            // a union of several parts changes the components and with them the genus by construction (a ring of
            // overlapping parts, parts merged or split): judged only where the components are kept
            TopologyChanged = before.Components == after.Components && GenusBefore != GenusAfter;
            return TopologyChanged;
        }

        // the alpha and offset of the wrap of a small input: alpha from the median length of its edges (those that are not tiny against the
        // diagonal), if that is above the default diag / WrapRelativeAlpha; 0 and 0 (the default alpha) otherwise
        void small_input_wrap(DMesh3 mesh, out double alpha, out double offset)
        {
            alpha = offset = 0;
            if (!(WrapRelativeAlpha > 0) || !(WrapRelativeOffset > 0) || !(SmallInputWrapEdgeDivisor > 0))
                return;
            double diag = mesh.GetBounds().DiagonalLength;
            if (!(diag > 0) || double.IsInfinity(diag))
                return;
            var lengths = new List<double>();
            foreach (int e in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(e);
                double len = mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                if (len > 1e-6 * diag)
                    lengths.Add(len);
            }
            if (lengths.Count == 0)
                return;
            lengths.Sort();
            double wanted = lengths[lengths.Count / 2] / SmallInputWrapEdgeDivisor;
            if (!(wanted > diag / WrapRelativeAlpha) || double.IsInfinity(wanted))
                return;
            alpha = wanted;
            offset = wanted * (WrapRelativeAlpha / WrapRelativeOffset);
        }

        /// <summary>
        /// Compacted copy of mesh with inside-out parts flipped (WindingContouring.OrientedCopy), then each
        /// closed component oriented by the solid of reference (where its generalized winding number is
        /// > 0.5), sampled just off both sides of its triangles: reversed if the reference has its solid on
        /// the outer side and none on the inner (OrientedCopy guesses a cavity or an inverted part from the
        /// nesting alone, eg makes a part nested in another one a cavity), and turned outwards if the
        /// reference is solid on both sides (an inner shell of a solid, not a cavity). Where neither side is solid 1 % of the
        /// triangle size away, the sides nearer to the surface count (a wall thinner than that, down to 0.01 %), if the surface is that of the reference there.
        /// </summary>
        public static DMesh3 OrientedByReference(DMesh3 mesh, DMesh3 reference)
        {
            int flipped;
            return oriented_by_reference(mesh, reference, out flipped);
        }
        // flipped: components reversed against WindingContouring.OrientedCopy
        static DMesh3 oriented_by_reference(DMesh3 mesh, DMesh3 reference, out int flipped)
        {
            return oriented_by_reference(mesh, reference, null, null, out flipped);
        }

        DMesh3 oriented_by_reference_cached(DMesh3 mesh, DMesh3 reference, out int flipped)
        {
            if (applyCache == null)
                return oriented_by_reference(mesh, reference, out flipped);
            Func<DMesh3, DMesh3> copyOriented = (src) => new DMesh3(oriented_copy(src));
            Func<DMesh3, DMeshAABBTree3> refTree = (r) => {
                DMesh3 orientedRef = oriented_copy(r);
                if (inputSolid != null && ReferenceEquals(inputSolidOf, r) && ReferenceEquals(inputSolid.Mesh, orientedRef) && inputSolid.Tree != null)
                    return inputSolid.Tree;
                return unoriented_solid(orientedRef).Tree;
            };
            return oriented_by_reference(mesh, reference, copyOriented, refTree, out flipped);
        }

        static DMesh3 oriented_by_reference(DMesh3 mesh, DMesh3 reference, Func<DMesh3, DMesh3> mutableOrientedCopyF,
            Func<DMesh3, DMeshAABBTree3> referenceTreeF, out int flipped)
        {
            flipped = 0;
            DMesh3 m = mutableOrientedCopyF != null ? mutableOrientedCopyF(mesh) : WindingContouring.OrientedCopy(mesh);
            if (reference == null || reference.TriangleCount == 0)
                return m;
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var closedComps = comps.Components.Select(c => c.Indices).Where(tris => tris.All(t => {
                Index3i te = m.GetTriEdges(t);
                return !m.IsBoundaryEdge(te.a) && !m.IsBoundaryEdge(te.b) && !m.IsBoundaryEdge(te.c);
            })).ToList();
            if (closedComps.Count == 0)
                return m;
            DMeshAABBTree3 tree;
            if (referenceTreeF != null) {
                tree = referenceTreeF(reference);
            } else {
                tree = new DMeshAABBTree3(WindingContouring.OrientedCopy(reference), true);
                tree.FastWindingNumber(Vector3d.Zero);     // cache before parallel use
            }
            // up to 200 samples per component, at most about 50000 in all (assemblies with many parts), at least 8
            int perComp = Math.Max(8, Math.Min(200, 50000 / closedComps.Count));
            bool[] flip = new bool[closedComps.Count];
            gParallel.ForEach(Interval1i.Range(closedComps.Count), (ci) => {
                int[] tris = closedComps[ci];
                // area of the sampled triangles with the reference solid only on the inner side, only on the
                // outer side, on both
                double inner = 0, outer = 0, both = 0, total = 0;
                int samples = Math.Min(perComp, tris.Length);
                for (int k = 0; k < samples; ++k) {
                    int tid = tris[(int)((long)k * tris.Length / samples)];
                    Vector3d n, c;
                    double area;
                    m.GetTriInfo(tid, out n, out area, out c);
                    if (area <= 0 || n.IsNormalized == false)
                        continue;
                    bool sIn = false, sOut = false;
                    double fromReference = -1;
                    for (double eps = 0.01; eps > 5e-5 && !sIn && !sOut; eps *= 0.1) {
                        double far = eps * Math.Sqrt(area);
                        if (eps < 0.01) {
                            // beside or inside the thin wall of the reference its sides say nothing about this surface
                            if (fromReference < 0) {
                                tree.FindNearestTriangle(c, out double distSqr);
                                fromReference = Math.Sqrt(distSqr);
                            }
                            if (!(fromReference < 0.1 * far))
                                break;
                        }
                        sIn = tree.FastWindingFor(c - far * n, 0.5) > 0.5; sOut = tree.FastWindingFor(c + far * n, 0.5) > 0.5;
                    }
                    total += area;
                    if (sIn && sOut) both += area;
                    else if (sIn) inner += area;
                    else if (sOut) outer += area;
                }
                if (outer > inner && outer > 0.5 * total)
                    flip[ci] = true;
                else if (both > 0.5 * total && inner < 0.25 * total && outer < 0.25 * total)
                    flip[ci] = MeshMeasurements.VolumeArea(m, tris, m.GetVertex).x < 0;
            });
            for (int ci = 0; ci < closedComps.Count; ++ci) {
                if (flip[ci] == false)
                    continue;
                foreach (int tid in closedComps[ci])
                    m.ReverseTriOrientation(tid);
                flipped++;
            }
            return m;
        }

        /// <summary>
        /// Collapses the triangles below the degenerate area of NotCleanReason (1e-12 * diagonal^2): for each, its
        /// shortest edge that is shorter than maxCollapse * diagonal and whose collapse keeps the mesh valid (link
        /// condition), the vertices moved to the midpoint; where the surface has a neck of three edges that short there (and of a degenerate area), it is
        /// cut and both rims are closed; otherwise an edge flipped, the longest first (caps).
        /// Closed components with a sliver and a total area below 1e-8 * diagonal^2 are removed (also a small but
        /// real separate part, about 1e-4 * diagonal across). Unlike MeshPostRepairCleanup it does not avoid
        /// distorting or folding the neighbours: they are tiny (the slivers come from intersection points that
        /// nearly coincide), so the caller has to check for (and resolve) self-intersections afterwards.
        /// Returns the triangles collapsed, flipped or removed.
        /// </summary>
        public static int CollapseSlivers(DMesh3 mesh, double maxCollapse = 1e-4, int maxPasses = 5)
        {
            return collapse_slivers(mesh, maxCollapse, maxPasses, double.NaN, double.NaN);
        }

        // CollapseSlivers relative to the diagonal diag (MeshRobustRepair: that of the largest connected component; NaN: that of
        // the bounds of the triangles, taken after the scaling below, as the diagonal itself overflows above about 1e154)
        // moveDiag: the diagonal of maxCollapse and of the tiny components removed, if below diag (NaN: diag)
        internal static int collapse_slivers(DMesh3 mesh, double maxCollapse, int maxPasses, double diag, double moveDiag)
        {
            // outside an extent of [2^-100, 2^100] the squares of the lengths and areas overflow or underflow: work on
            // the mesh scaled by a power of two to an extent of about 1 (exact) and scale it back
            double s = MeshRepairMetrics.unit_scale_for_mesh(mesh);
            if (s == 1)
                return collapse_slivers_unit(mesh, maxCollapse, maxPasses, double.IsNaN(diag) ? MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength : diag, moveDiag);
            MeshRepairMetrics.ScaleVertices(mesh, s);
            try {
                return collapse_slivers_unit(mesh, maxCollapse, maxPasses, double.IsNaN(diag) ? MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength : s * diag, s * moveDiag);
            } finally {
                MeshRepairMetrics.ScaleVertices(mesh, 1 / s);
            }
        }

        static int collapse_slivers_unit(DMesh3 mesh, double maxCollapse, int maxPasses, double diag, double moveDiag)
        {
            if (!(moveDiag > 0 && moveDiag < diag))
                moveDiag = diag;
            double areaEps = 1e-12 * diag * diag, maxLength = maxCollapse * moveDiag, tinyArea = 1e4 * (1e-12 * moveDiag * moveDiag);
            int fixedCount = 0;
            for (int pass = 0; pass < maxPasses; ++pass) {
                int n = 0;
                foreach (int tid in mesh.TriangleIndices().ToArray()) {
                    if (mesh.IsTriangle(tid) == false || mesh.GetTriArea(tid) >= areaEps)
                        continue;
                    Index3i tv = mesh.GetTriangle(tid);
                    Index3i te = mesh.GetTriEdges(tid);
                    int[] order = { 0, 1, 2 };
                    double[] len = new double[3];
                    for (int k = 0; k < 3; ++k)
                        len[k] = mesh.GetVertex(tv[k]).Distance(mesh.GetVertex(tv[(k + 1) % 3]));
                    Array.Sort((double[])len.Clone(), order);
                    bool done = false;
                    foreach (int k in order) {
                        if (len[k] >= maxLength)
                            break;
                        Index2i ev = mesh.GetEdgeV(te[k]);
                        Vector3d mid = 0.5 * (mesh.GetVertex(ev.a) + mesh.GetVertex(ev.b));
                        DMesh3.EdgeCollapseInfo info;
                        if (mesh.CollapseEdge(ev.a, ev.b, out info) == MeshResult.Ok) {
                            mesh.SetVertex(info.vKept, mid);
                            done = true;
                            break;
                        }
                        if (cut_neck(mesh, ev, maxLength, areaEps)) {
                            done = true;
                            break;
                        }
                    }
                    // otherwise flip an edge (longest first): caps, and needles whose ends have more than two common
                    // neighbours (the collapse would not be manifold) until the next pass
                    for (int j = 2; j >= 0 && done == false; --j) {
                        DMesh3.EdgeFlipInfo flip;
                        done = mesh.FlipEdge(te[order[j]], out flip) == MeshResult.Ok;
                    }
                    if (done)
                        n++;
                }
                // tiny closed components with slivers (eg a flat tetrahedron where intersection points nearly
                // coincide): removed, they enclose no volume to speak of
                n += remove_tiny_components(mesh, areaEps, tinyArea);
                fixedCount += n;
                if (n == 0)
                    break;
            }
            return fixedCount;
        }

        // A short edge whose ends have a third neighbour close by in common: the surface has a neck there, a ring of three edges
        // that is no triangle, and no edge of the ring can be collapsed. Cut along the ring, the two rims closed with a triangle each: the
        // surface stays where it is, and the needles beside the ring can be collapsed on both sides. The caller separates the parts, which touch there
        internal static bool cut_neck(DMesh3 mesh, Index2i ends, double maxLength, double areaEps)
        {
            int eid = mesh.FindEdge(ends.a, ends.b);
            if (eid == DMesh3.InvalidID || mesh.IsBoundaryEdge(eid))
                return false;
            Index2i opposite = mesh.GetEdgeOpposingV(eid);
            Vector3d a = mesh.GetVertex(ends.a), b = mesh.GetVertex(ends.b);
            foreach (int w in mesh.VtxVerticesItr(ends.a).OrderBy(v => v).ToArray()) {
                if (w == opposite.a || w == opposite.b || mesh.FindEdge(ends.b, w) == DMesh3.InvalidID)
                    continue;
                Vector3d c = mesh.GetVertex(w);
                if (a.Distance(c) < maxLength && b.Distance(c) < maxLength && MathUtil.Area(a, b, c) < areaEps && cut_ring(mesh, new Index3i(ends.a, ends.b, w)))
                    return true;
            }
            return false;
        }

        static bool cut_ring(DMesh3 mesh, Index3i ring)
        {
            for (int k = 0; k < 3; ++k)
                if (mesh.IsBoundaryVertex(ring[k]) || mesh.IsBowtieVertex(ring[k]))
                    return false;
            // the triangles at the ring on the side of those that run along it in its direction
            var side = new HashSet<int>();
            for (int k = 0; k < 3; ++k) {
                int v = ring[k], before = ring[(k + 2) % 3], after = ring[(k + 1) % 3];
                for (int far = after; far != before;) {
                    int tid = triangle_along(mesh, v, far);
                    if (tid == DMesh3.InvalidID)
                        return false;
                    side.Add(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    far = t.a == v ? t.c : t.b == v ? t.a : t.b;
                }
            }
            var triangles = side.OrderBy(t => t).Select(t => new KeyValuePair<Index3i, int>(mesh.GetTriangle(t), mesh.GetTriangleGroup(t))).ToArray();
            foreach (int tid in side)
                mesh.RemoveTriangle(tid, false, false);
            int[] copy = { mesh.AppendVertex(mesh, ring.a), mesh.AppendVertex(mesh, ring.b), mesh.AppendVertex(mesh, ring.c) };
            int of(int v) => v == ring.a ? copy[0] : v == ring.b ? copy[1] : v == ring.c ? copy[2] : v;
            foreach (var t in triangles)
                mesh.AppendTriangle(new Index3i(of(t.Key.a), of(t.Key.b), of(t.Key.c)), t.Value);
            // (each lid with the triangle group of its own side)
            int other = mesh.FindEdge(ring.a, ring.b);
            mesh.AppendTriangle(ring, mesh.GetTriangleGroup(other == DMesh3.InvalidID ? DMesh3.InvalidID : mesh.GetEdgeT(other).a));
            mesh.AppendTriangle(new Index3i(copy[2], copy[1], copy[0]), triangles[0].Value);
            return true;
        }

        // the triangle that has the edge from a to b in this direction
        static int triangle_along(DMesh3 mesh, int a, int b)
        {
            int eid = mesh.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                return DMesh3.InvalidID;
            Index2i et = mesh.GetEdgeT(eid);
            foreach (int tid in new[] { et.a, et.b }) {
                if (tid == DMesh3.InvalidID)
                    continue;
                Index3i t = mesh.GetTriangle(tid);
                if ((t.a == a && t.b == b) || (t.b == a && t.c == b) || (t.c == a && t.a == b))
                    return tid;
            }
            return DMesh3.InvalidID;
        }

        static int remove_tiny_components(DMesh3 mesh, double areaEps, double tinyArea)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            int removed = 0;
            foreach (var comp in comps.Components) {
                // closed, a sliver, and in all below tinyArea (1e-8 * diagonal^2 of the largest part); an open
                // component is kept: it may close the rest by position (sheets that touch with their own vertices)
                if (comp.Indices.Any(tid => mesh.GetTriArea(tid) < areaEps) == false || comp.Indices.Sum(tid => mesh.GetTriArea(tid)) >= tinyArea)
                    continue;
                if (comp.Indices.Any(tid => { Index3i te = mesh.GetTriEdges(tid); return mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c); }))
                    continue;
                foreach (int tid in comp.Indices)
                    mesh.RemoveTriangle(tid, true, false);
                removed += comp.Indices.Length;
            }
            return removed;
        }

        /// <summary> how far SeparateTouchingVertices moves a vertex, relative to the distance to the centroid of its neighbours </summary>
        public double SeparateFraction = 1e-4;

        /// <summary>
        /// Vertices at the same position (eg from splitting a non-manifold vertex or edge into manifold sheets)
        /// make their sheets touch there. Each is moved by fraction of the way towards the centroid of its
        /// neighbours, so the sheets separate. Returns the number of vertices moved.
        /// </summary>
        public static int SeparateTouchingVertices(DMesh3 mesh, double fraction)
        {
            return SeparateTouchingVertices(mesh, fraction, null);
        }

        /// <summary> as SeparateTouchingVertices(mesh, fraction), and adds the vertices moved to moved (if not null) </summary>
        public static int SeparateTouchingVertices(DMesh3 mesh, double fraction, List<int> moved)
        {
            var at = new Dictionary<Vector3d, List<int>>();
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                List<int> list;
                if (at.TryGetValue(v, out list) == false)
                    at[v] = list = new List<int>();
                list.Add(vid);
            }
            var moves = new List<KeyValuePair<int, Vector3d>>();
            foreach (var kv in at) {
                if (kv.Value.Count < 2)
                    continue;
                foreach (int vid in kv.Value) {
                    Vector3d c = Vector3d.Zero;
                    int n = 0;
                    foreach (int nb in mesh.VtxVerticesItr(vid)) {
                        c += mesh.GetVertex(nb);
                        n++;
                    }
                    if (n > 0)
                        moves.Add(new KeyValuePair<int, Vector3d>(vid, kv.Key + fraction * (c / n - kv.Key)));
                }
            }
            foreach (var m in moves) {
                mesh.SetVertex(m.Key, m.Value);
                moved?.Add(m.Key);
            }
            return moves.Count;
        }

        /// <summary>
        /// "" if the mesh is clean (see class comment), otherwise the first problem found, one of "empty",
        /// "not closed", "bowties", "degenerate triangles" (area &lt; 1e-12 * diagonal^2, of the bounds of the triangles),
        /// "inconsistent orientation" (an interior edge whose two triangles run the same way), "inside-out components" (by the nonzero rule: not an outward shell inside an outward one),
        /// "self-intersections" (exact; pairs of triangles that only touch count, also at positions where vertices coincide: a boolean result
        /// that touches itself, ExactMeshBoolean.Contacts &gt; 0, gets this reason although ExactMeshBoolean.RoundingClean is true, which
        /// exempts the contacts of the exact result; SolidBooleanPipeline.Report.OnlyContacts tells such a result from one with a crossing).
        /// Useful as a test assertion: NotCleanReason(mesh) == "".
        /// Stops at the first problem, which can hide the others (eg degenerate triangles hide self-intersections):
        /// NotCleanReasons / FindDefects report all of them.
        /// </summary>
        public static string NotCleanReason(DMesh3 mesh, bool checkSelfIntersections = true)
        {
            return not_clean_reason_cached(mesh, checkSelfIntersections, null);
        }

        static string not_clean_reason_cached(DMesh3 mesh, bool checkSelfIntersections, MeshPostRepairCleanup.InvertedComponentsCache cache)
        {
            string early = not_clean_before_orientation(mesh);
            if (early != "") return early;
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) > 0) return "inconsistent orientation";
            if (MeshPostRepairCleanup.OrientationFlips(mesh, cache).Count > 0) return "inside-out components";
            if (checkSelfIntersections && MeshRepairMetrics.HasSelfIntersections(mesh)) return "self-intersections";
            return "";
        }

        // the first four checks of NotCleanReason (empty, not closed, bowties, degenerate triangles): used where a caller
        // only checks whether the mesh has degenerate triangles before running orientation or self-intersection checks
        static string not_clean_before_orientation(DMesh3 mesh)
        {
            if (mesh.TriangleCount == 0) return "empty";
            if (mesh.IsClosed() == false) return "not closed";
            if (any_bowtie_vertex(mesh)) return "bowties";
            if (has_degenerate_triangles(mesh)) return "degenerate triangles";
            return "";
        }

        /// <summary> the checks of NotCleanReason, as flags (FindDefects) </summary>
        [Flags]
        public enum Defects
        {
            None = 0,
            Empty = 1,
            NotClosed = 2,
            Bowties = 4,
            DegenerateTriangles = 8,
            InconsistentOrientation = 16,
            InsideOutComponents = 32,
            SelfIntersections = 64
        }

        /// <summary>
        /// every failed check of NotCleanReason (None if the mesh is clean). An empty mesh is Empty only. Every other
        /// check runs whatever the earlier ones found: inside-out components are searched among the closed
        /// components, self-intersections ignore exactly degenerate triangles. A defect can follow from another one
        /// (the volume of a component with inconsistent orientation, and so inside-out, is not meaningful). Costs
        /// as much as NotCleanReason on a clean mesh; on an unclean one all checks run (with
        /// checkSelfIntersections also the expensive one).
        /// </summary>
        public static Defects FindDefects(DMesh3 mesh, bool checkSelfIntersections = true)
        {
            if (mesh.TriangleCount == 0) return Defects.Empty;
            Defects d = Defects.None;
            if (mesh.IsClosed() == false) d |= Defects.NotClosed;
            if (any_bowtie_vertex(mesh)) d |= Defects.Bowties;
            if (has_degenerate_triangles(mesh)) d |= Defects.DegenerateTriangles;
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) > 0) d |= Defects.InconsistentOrientation;
            if (MeshPostRepairCleanup.OrientationFlips(mesh, null).Count > 0) d |= Defects.InsideOutComponents;
            if (checkSelfIntersections && MeshRepairMetrics.HasSelfIntersections(mesh)) d |= Defects.SelfIntersections;
            return d;
        }

        /// <summary>
        /// the reasons of NotCleanReason for the defects, in its order, separated by ", " ("" for None; bits that are
        /// no Defects value are ignored): the first one is what NotCleanReason returns
        /// </summary>
        public static string DescribeDefects(Defects defects)
        {
            var reasons = new List<string>();
            foreach (var kv in defect_reasons)
                if ((defects & kv.Key) != 0)
                    reasons.Add(kv.Value);
            return string.Join(", ", reasons);
        }

        /// <summary>
        /// all reasons why the mesh is not clean, eg "degenerate triangles, inside-out components" ("" if it is clean):
        /// DescribeDefects(FindDefects(mesh, checkSelfIntersections)). Starts with NotCleanReason(mesh, checkSelfIntersections).
        /// For a report: to decide on a single reason, compare NotCleanReason (or test the flags of FindDefects),
        /// not this string, which names more than one reason when there are several defects.
        /// </summary>
        public static string NotCleanReasons(DMesh3 mesh, bool checkSelfIntersections = true)
        {
            return DescribeDefects(FindDefects(mesh, checkSelfIntersections));
        }

        static readonly KeyValuePair<Defects, string>[] defect_reasons = {
            new KeyValuePair<Defects, string>(Defects.Empty, "empty"),
            new KeyValuePair<Defects, string>(Defects.NotClosed, "not closed"),
            new KeyValuePair<Defects, string>(Defects.Bowties, "bowties"),
            new KeyValuePair<Defects, string>(Defects.DegenerateTriangles, "degenerate triangles"),
            new KeyValuePair<Defects, string>(Defects.InconsistentOrientation, "inconsistent orientation"),
            new KeyValuePair<Defects, string>(Defects.InsideOutComponents, "inside-out components"),
            new KeyValuePair<Defects, string>(Defects.SelfIntersections, "self-intersections"),
        };

        // the last Apply(): whether the exact resolve ran once more relative to the largest component, and the share of
        // global_scale_share that decided it (benchmarks)
        internal bool ScaleRetry;
        internal double MaxScaleErosionShare;
        // the mesh whose exact resolve found it not closed by the winding number in the last Apply() (null: none); its
        // retry would fail the same way
        DMesh3 notClosedFrom;

        // the largest share, over the connected components, of a component's area in triangles below the degenerate
        // area of NotCleanReason (0 with fewer than two components)
        static double global_scale_share(DMesh3 mesh)
        {
            double diag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
            double areaEps = 1e-12 * diag * diag;
            int[] componentOf;
            List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(mesh, out componentOf);
            if (boxes.Count < 2)
                return 0;
            var total = new double[boxes.Count];
            var below = new double[boxes.Count];
            foreach (int t in mesh.TriangleIndices()) {
                int c = componentOf[mesh.GetTriangle(t).a];
                double a = mesh.GetTriArea(t);
                total[c] += a;
                if (a < areaEps)
                    below[c] += a;
            }
            double share = 0;
            for (int c = 0; c < boxes.Count; ++c)
                if (below[c] > 0)
                    share = Math.Max(share, below[c] / total[c]);
            return share;
        }

        // NotCleanReason without self-intersections, the degenerate area relative to the diagonal of the largest
        // connected component (MeshRepairMetrics.LargestComponentDiagonal), NotCleanReason's if that is not finite
        static string not_clean_reason_at_scale(DMesh3 mesh, MeshPostRepairCleanup.InvertedComponentsCache cache = null)
        {
            string reason = not_clean_reason_cached(mesh, false, cache);
            if (reason != "degenerate triangles")
                return reason;
            double scale = MeshRepairMetrics.LargestComponentDiagonal(mesh);
            if (!(scale > 0 && scale < double.PositiveInfinity))
                return reason;
            double areaEps = 1e-12 * scale * scale;
            if (mesh.TriangleIndices().Any(t => mesh.GetTriArea(t) < areaEps)) return "degenerate triangles";
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) > 0) return "inconsistent orientation";
            if (MeshPostRepairCleanup.OrientationFlips(mesh, cache).Count > 0) return "inside-out components";
            return "";
        }

        // MeshIterators.BowtieVertices(mesh).Any(), the vertex ranges in parallel (reads only; the answer is a bool, so
        // it does not depend on the threads)
        static bool any_bowtie_vertex(DMesh3 mesh)
        {
            return any_in_blocks(mesh.MaxVertexID, (i) => mesh.IsVertex(i) && mesh.IsBowtieVertex(i));
        }

        // mesh.TriangleIndices().Any(f), the triangle id ranges in parallel (f must only read the mesh)
        static bool any_triangle(DMesh3 mesh, Func<int, bool> f)
        {
            return any_in_blocks(mesh.MaxTriangleID, (t) => mesh.IsTriangle(t) && f(t));
        }

        // is f(i) true for some i in [0, n)? Blocks of ids in parallel for large n, stopping once one is found
        static bool any_in_blocks(int n, Func<int, bool> f)
        {
            const int Block = 8192;
            if (n <= 2 * Block) {
                for (int i = 0; i < n; ++i)
                    if (f(i)) return true;
                return false;
            }
            int blocks = (n + Block - 1) / Block;
            int found = 0;
            gParallel.ForRange(blocks, () => 0, (b, unused) => {
                if (System.Threading.Volatile.Read(ref found) != 0) return;
                for (int i = b * Block, e = Math.Min(n, i + Block); i < e; ++i)
                    if (f(i)) { System.Threading.Volatile.Write(ref found, 1); return; }
            });
            return found != 0;
        }

        // a triangle with area below 1e-12 * diagonal^2 (of the bounds of the triangles). Outside an extent of
        // [2^-100, 2^100] the test runs on coordinate differences scaled by a power of two to an extent of about 1
        // (exact, MeshRepairMetrics.unit_scale): the area (the length of a cross product, a fourth power of the edges
        // inside) underflowed below edges of about 2^-255, so well-shaped triangles were degenerate; below a diagonal
        // of about 2^-517 the threshold underflowed to 0 and no triangle was, not even an exactly flat one. Differences,
        // not coordinates: a tiny extent far from the origin would overflow when its coordinates are scaled up. 2^k
        // scales give the same answer
        /// <summary> true if a triangle is below the degenerate area of NotCleanReason (1e-12 of the squared diagonal of the mesh's own bounds) </summary>
        internal static bool HasDegenerateTriangles(DMesh3 mesh) { return has_degenerate_triangles(mesh); }

        static bool has_degenerate_triangles(DMesh3 mesh)
        {
            return has_degenerate_triangles(mesh, MeshRepairMetrics.TriangleBounds(mesh));
        }

        // a triangle below the degenerate area of NotCleanReason relative to the diagonal of box (the mesh's own bounds, or those of a whole scene)
        static bool has_degenerate_triangles(DMesh3 mesh, AxisAlignedBox3d box)
        {
            double s = MeshRepairMetrics.unit_scale(box, -100, 100);
            if (s == 1) {
                double diag = box.DiagonalLength;
                double areaEps = 1e-12 * diag * diag;
                return any_triangle(mesh, t => mesh.GetTriArea(t) < areaEps);
            }
            double d = scaled_difference(box.Max, box.Min, s).Length, eps = 1e-12 * d * d;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (0.5 * scaled_difference(b, a, s).Cross(scaled_difference(c, a, s)).Length < eps)
                    return true;
            }
            return false;
        }

        // s * (p - q), exact for a power of two s unless subnormal: the difference first (it cannot overflow where the
        // scaled coordinates would, a tiny extent far from the origin), or, where the difference overflows (an extent
        // above 2^1024), the difference of the scaled coordinates
        internal static Vector3d scaled_difference(Vector3d p, Vector3d q, double s)
        {
            Vector3d d = p - q;
            if (Math.Abs(d.x) <= double.MaxValue && Math.Abs(d.y) <= double.MaxValue && Math.Abs(d.z) <= double.MaxValue)
                return s * d;
            return s * p - s * q;
        }
    }
}
