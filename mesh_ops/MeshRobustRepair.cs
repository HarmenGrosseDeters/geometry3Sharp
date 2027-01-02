// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: this file holds the settings and reports, Apply() with its attempts, the lost-part report and the clusters. The class has more parts in the MeshRobustRepair*.cs files beside this one; the largest are:
//   MeshRobustRepairRetry.cs: the cluster-by-cluster run and the retries with a coarser wrap
//   MeshRobustRepairCore.cs: the repair stages (resolve, solidify, alpha wrap) and their guards
//   MeshRobustRepairInput.cs: the input's solid, welded and oriented per component
//   MeshRobustRepairVolumeChecks.cs: the volume checks of a result against the input, the input as given and the nonzero rule
//   MeshRobustRepairWrapSimplify.cs: simplifying and checking the alpha wrap (quality pass, thin shell)
//   MeshRobustRepairExactResolve.cs: resolving self-intersections exactly and dropping components of zero volume
//   MeshRobustRepairSheets.cs: open sheets before the repair stage (flat sheets left out, curved sheets capped)
//   MeshRobustRepairClean.cs: orientation, slivers, necks and the test whether a mesh is clean (NotCleanReason)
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
        internal bool AcceptInputAsGiven = true;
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
        internal bool ResolveLostParts = true;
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
        /// <summary> configures the first stage (eg tolerances). Called once for each run of that stage: an Apply() can have several, eg one more with other hole fills where the first ones cut through the surface </summary>
        public Action<MeshAutoRepair> ConfigureRepair = null;
        /// <summary> replaces the first stage (input -> repaired mesh); null = MeshAutoRepair </summary>
        public Func<DMesh3, DMesh3> RepairF = null;
        /// <summary> return true to cancel (polled across solidify, dual contouring, alpha wrap and its simplification, self-intersection checks, lost-body/hollow-space put-back, and lost-area reporting; must be thread-safe) </summary>
        public Func<bool> CancelF = () => { return false; };
        /// <summary>
        /// a token that ends Apply() as CancelF does, and sooner: it is polled in the same places and also stops inside exact resolves (including those that put hollow spaces back). CancelF alone is not polled inside ExactMeshBoolean.Compute(), so it can lag by one exact resolve (3 to 5 s on complex damaged meshes). Either one cancels.
        /// </summary>
        public System.Threading.CancellationToken Cancellation;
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
        public double RoundingMaxDisplacement = 1e-5, RoundingAbsoluteTolerance = 0;
        internal double RoundingUlpFactor = 256;
        /// <summary>
        /// SafeRounding's effort budget, passed to the exact resolve (ExactMeshBoolean.RoundingMaxPairTests) and to the
        /// repair after SeparateTouchingVertices (MeshRoundingRepair.MaxPairTests). Default 5M; both grow it with the initial
        /// defects (RoundingPairTestsDefectScale, RoundingPairTestsMaxGrowth; by up to 4 times at their defaults; and per part of the mesh that holds defects, MeshRoundingRepair.PairTestsMaxParts, #2763)
        /// </summary>
        public long RoundingMaxPairTests = 5000000;
        /// <summary> SafeRounding's growth of the budget with the defects (MeshRoundingRepair.PairTestsDefectScale), passed to the exact resolve and to the repair after SeparateTouchingVertices </summary>
        internal double RoundingPairTestsDefectScale = 20000;
        /// <summary> its ceiling, as a factor of RoundingMaxPairTests (MeshRoundingRepair.PairTestsMaxGrowth) </summary>
        internal double RoundingPairTestsMaxGrowth = 4;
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
        internal int ExactResolveRounds = 4;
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
        internal int SmallInputWrapTriangles = 64;
        /// <summary> the divisor of the median edge length for the alpha of a small input (see <see cref="SmallInputWrapTriangles"/>) </summary>
        internal double SmallInputWrapEdgeDivisor = 4;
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
        /// Experimental (#4500, decided by 2027-01-25): last measured on real models in November 2026 (800 models, no guarantee lost, 1.33 times the time), before the corner step was added.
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
        /// Experimental (#4500, decided by 2027-01-25): no success rate on real models yet.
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
        /// Mark (#3248), on by default: changes no result, and no status or reason but for MaxLostSurfaceShare. Sets a flag in ResultLosses (OuterSurface, OpenSurface) where more than
        /// SmallLossMarkShare of the input's area lies outside the result's solid and farther from the result than LostSurfaceMarkTolerance times the diagonal of
        /// the input's largest part (components whose boxes meet, so that empty space between parts does not hide a lost wall). The measure of LostOutsideShare, but with one tolerance for every path: the derived tolerance of MeasureLostArea is 2 grid cells after a
        /// Solidify (1.6 % of the diagonal), so a wall thinner than that which the grid lost reads as present there. Independent of MeasureLostArea and its outputs.
        /// It says that surface is gone, not what is right; only a loss above MaxLostSurfaceShare makes Apply() false. An open sheet or a fin that a
        /// solid cannot keep has a flag of its own, Losses.OpenSurface. A single piece that can be seen and is long enough counts too, however small its share (LostPieceLength, FilledPieceLength). It does not see smaller losses, a filled hollow, nor added volume. Costs a
        /// copy of the input and a report of its own, for the input's triangles that are not in the result unchanged.
        /// Cancelling (CancelF) during it ends the mark only: Apply() keeps its value, LostSurfaceShare is NaN
        /// </summary>
        public bool MarkLostSurface = true;
        /// <summary> MarkLostSurface: the distance beyond which surface counts as lost, relative to the diagonal of the input's largest part (components whose boxes meet) </summary>
        public const double LostSurfaceMarkTolerance = 1e-3;
        /// <summary> MarkLostSurface: the share of the input's area above which a loss counts as large: further attempts, WrapInput and RefuseOpenSurfaces go by it. ResultLosses names a loss from SmallLossMarkShare on </summary>
        public const double LostSurfaceMarkShare = 0.01;
        /// <summary>
        /// MarkLostSurface: the share of the input's area above which ResultLosses has OuterSurface or OpenSurface, eg where many small parts are gone, none of them long enough for LostPieceLength. A mark only: between this
        /// share and LostSurfaceMarkShare it changes no result, no success and no further step
        /// </summary>
        public const double SmallLossMarkShare = 0.001;
        /// <summary>
        /// A result that lacks more of the input's surface than this share is refused (default 0.1): Apply() is false, ResultReason is SurfaceLost, and the clean result stays in Mesh with its marks, for a
        /// caller that wants to look at it. GoneSurfaceShare is compared. Asked is only a result that would be a success, after every attempt that may replace it (RepairLostSurface, WrapInput), and only where
        /// MarkLostSurface has measured. 1: never refused. From 0 to 1, else Apply() throws
        /// </summary>
        public double MaxLostSurfaceShare = 0.1;
        /// <summary>
        /// MaxLostSurfaceShare: the share of the input's surface that is gone, as a share of what the result could show of it. Unlike LostSurfaceShare it counts triangles with the same three corners once (sheets stored with both
        /// sides, bodies stored several times), leaves out surface deep in the result's solid (a body inside another one), and asks at GoneSurfaceTolerance, so that surface that the repair moved a little does not count. It can
        /// be more or less than LostSurfaceShare. Only measured where that is above LostSurfaceMarkShare (or above MaxLostSurfaceShare, if that is less) and MaxLostSurfaceShare is below 1: NaN otherwise, or if a cancel ended it (nothing is refused then)
        /// </summary>
        public double GoneSurfaceShare { get; private set; } = double.NaN;
        /// <summary> GoneSurfaceShare: the distance from the result beyond which surface is gone, relative to the diagonal of the input's largest part; at least a cell of the grid that made the result </summary>
        public const double GoneSurfaceTolerance = 0.01;
        /// <summary> ResultReason (MaxLostSurfaceShare): the result, in Mesh, is clean and lacks too much of the input's surface; how much is GoneSurfaceShare </summary>
        public const string SurfaceLost = "too much of the input's surface is lost";
        /// <summary> what the result in Mesh is known to have lost of the input (ResultLosses). A flag can be set after an Apply() that is true and after one that is false </summary>
        [Flags]
        public enum Losses
        {
            /// <summary> nothing known: also where nothing was measured (LostSurfaceShare is NaN then) </summary>
            None = 0,
            /// <summary>
            /// hollow space of the file is solid in the result: more than a thousandth of the solid of a wrap of the file as given, which cannot get into it, eg a room, a bore behind a narrow opening, the inside of a vase
            /// (only where the wrap took the place of a refused repair, see WrapInput and InputWrapWarning; HollowSpacesFilled counts the walls inside, 0 for a space between several bodies). A smaller one sets UnclearHollowSpace instead
            /// </summary>
            HollowSpaceFilled = 1,
            // (2 is reserved for filled hollow spaces, #3248)
            /// <summary>
            /// surface of a solid is gone on the outside of the result, eg a thin wall or many small parts (only with MarkLostSurface, from SmallLossMarkShare on; its share is LostSurfaceShare - LostOpenSurfaceShare), or one connected piece of it that is long enough,
            /// eg the flap of a pocket (LostPieceLength)
            /// </summary>
            OuterSurface = 4,
            // (8 is reserved for an orientation that is not settled, #3248)
            /// <summary>
            /// surface is gone that bounded no solid of the input, eg an open sheet or a fin: no closed result can keep it as it is (only with MarkLostSurface, from SmallLossMarkShare on; its
            /// share is LostOpenSurfaceShare), or one connected piece of it that is long enough (LostPieceLength). The input's winding number decides, so in a file with contradictory orientations a solid's surface can count here
            /// </summary>
            OpenSurface = 16,
            /// <summary>
            /// narrow space of the input is filled: more than LostSurfaceMarkShare of its surface had empty space beside it and lies inside the result's solid, eg the gap between two walls
            /// that an alpha wrap closes (only for a result that RepairLostSurface took; LostSurfaceShare does not include it). With MarkLostSurface for every result: one connected piece of the input's surface that is long
            /// enough lies inside the result's solid, eg the wall of a ring that became a plug (FilledPieceLength), or an alpha wrap closed over more than SmallLossMarkShare of what one can see (CoveredSurfaceShare), or the inside of a thin shell is solid: more than 1.25 times the volume of the file's solids
            /// </summary>
            NarrowSpace = 32,
            /// <summary> a closed body of the input is gone (more than half of its solid) and could not be put back (BodiesLost), or only a remnant of a separate part is left, eg a flat one (with MarkLostSurface, PartsChanged), however small it is </summary>
            Body = 64,
            /// <summary>
            /// space that the input leaves open may be filled: more than OpenSpaceMarkShare of the result's solid lies where the input's winding number decides nothing (between -1/2 and 1/2), away from its surface, and the
            /// result of the solidify or the wrap was empty there. Usually an opening that the exact result closes in another way, sometimes a hollow space with a badly damaged wall (only with ExactKeptOnLoss)
            /// </summary>
            OpenSpaceFilled = 128,
            /// <summary>
            /// surfaces without thickness became thin plates. More than LostSurfaceMarkShare of the input's area, eg a flat sheet beside a solid, where the grid step or the alpha wrap made the result (with MarkLostSurface,
            /// ThickenedSurfaceShare); or a thin solid, eg a plate or a shell, became a thick one there: the result has more than 1.25 times the volume of the file's solids; or the whole result is no repair but a solid around the surfaces of the file (with WrapInput; see InputWrapReason and UsedSurfaceThickness)
            /// </summary>
            ThickenedSurface = 256,
            /// <summary>
            /// a space that the input closes on all sides is partly solid in the result, a shape that the input has under no reading: a notch that has its own walls and, over it, the faces of the whole block. The
            /// surface contradicts itself there (its winding number is near one half), and the repair cut through the space where the number passes one half. More than LostSurfaceMarkShare of the result's volume is
            /// wrong, whether the space is meant solid or empty (with MarkLostSurface, DividedSpaceShare)
            /// </summary>
            DividedSpace = 512,
            /// <summary>
            /// space that the input's surface encloses is empty in the result: more than 5 % of the space that reads as solid lies outside the alpha wrap that made the result (with MarkLostSurface, WrapMissingVolumeShare). Either the wrap went
            /// in through openings wider than alpha and the solid is gone, or the space was air, eg in a lampshade or under a roof on walls, and the result is right: the file does not say which. RefuseWrapMissingVolume refuses such a wrap.
            /// On real files it was air each time (5 marks on 16 wraps), so read it as a question. For a wrap of the file as given it is set where that took the place of a refused repair, there already from 1 % on of what is closed in on nearly all sides; not for the other such wraps (InputWrapReason): that is a skin around the surfaces in any case.
            /// Where more than half of the input is surface without a solid (ThickenedSurfaceShare), eg a scanned terrain, its large sheets don't count: only what the other connected parts enclose is asked
            /// </summary>
            EnclosedSpace = 1024,
            /// <summary>
            /// the input has a closed wall that is that of a hollow space or a body stored inside out, and does not say which: one that lies in several bodies together, eg across the joint of two that
            /// touch, or in one body and for more than half in another one that runs through it (WallsAcrossBodies), or one that runs inward under a hole of the surface around it (WallsUnderAHole). Or the result has a hollow space that was open to the outside in the input, or that is hollow only because of a shell whose triangles run against each other (with MarkLostSurface, DoubtfulHollowSpaces). Or the result is the wrap of the file in place of a refused repair, and has an inner shell of the file that runs outward like the one around it as solid: a body in a body, or the wall of a hollow space that is turned wrong. The result has one of the two: look at it where that matters
            /// </summary>
            UnclearHollowSpace = 2048,
            /// <summary>
            /// the repair made a thin wall that the input does not have, and it may be wrong: more than 0.15 % of the result's area is new surface with the other side of the result close behind it, eg a sheet across a bore
            /// or a window, where the rim of a long crack was closed straight across (with MarkLostSurface, ThinNewWallShare). Not seen: a smaller sheet, a bore that is filled as a whole, and any sheet of the grid step (ResultPaths.Solidify).
            /// It can also be right: where a thin wall of the input has a large hole through both sides, its patch is new and thin. Turning the model can change the answer (see ThinNewWallShare)
            /// </summary>
            ThinNewWall = 4096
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
        /// surface, eg an attic between beams that got a false floor. A hole closed from open edge to open edge (at least 75 % of the new surface's rim) does not count, nor do gaps narrower than 1.5 % of the diagonal and rooms that
        /// are closed all around. 0 for most results; from about 0.001 on it is worth a look at the result. NaN if not measured, if there is no result, or if cancelled
        /// </summary>
        public double FilledSpaceShare { get; private set; } = double.NaN;
        // the hole fills of the repair stage of the attempt behind the result (area: of the largest, in the caller's units; NaN: the stage did not run, or a RepairF), whether
        // the result was made from that stage's mesh, the lids of CapCurvedSheets, and the surface area of the input as given (the caller's units)
        int stageFillCount, capFillCount;
        double stageFillArea = double.NaN, capFillArea, givenSurfaceArea;
        bool fillsInResult, resultIsInput;      // (resultIsInput: the input as given or its exact resolve, with no fill of the repair stage)
        DMesh3 repairedMesh;

        // the fills behind the result; false: not known for all of it (area NaN then, count: those that are known)
        bool fill_numbers(out int count, out double area)
        {
            count = 0;
            area = double.NaN;
            if (ResultPath == ResultPaths.None && stoppedBeforeNewSurface == false)
                return false;
            if (ResultPath == ResultPaths.PassThrough) {
                area = 0;
                return true;
            }
            count = capFillCount;
            if (fillsInResult) {
                count += stageFillCount;
                if (double.IsNaN(stageFillArea))
                    return false;
                area = Math.Max(capFillArea, stageFillArea);
                return true;
            }
            if (resultIsInput) {
                area = capFillArea;
                return true;
            }
            return false;
        }

        /// <summary>
        /// the number of openings that were closed with added surface which the result was made with: the hole fills of the repair step (MeshAutoRepair.HoleFillCount), where the
        /// result comes from that step's mesh, and the lids put on curved open sheets before it. What the solidify and the alpha wrap close by themselves is not counted;
        /// LargestHoleFillShare is NaN where the result was made that way from the input, so that 0 then means "not known"
        /// </summary>
        public int HoleFillCount { get { fill_numbers(out int count, out _); return count; } }
        /// <summary>
        /// the area of the largest of these fills or lids as a share of the surface area of the input (can be above 1). A caller can read from it that a wide hole was closed with
        /// a guess, eg 0.001 is a tenth of a percent of the surface. 0: nothing was closed. NaN: not known (no result, or a solidify or alpha wrap made from the input; with RepairF)
        /// </summary>
        public double LargestHoleFillShare { get { return fill_numbers(out _, out double area) && givenSurfaceArea > 0 ? area / givenSurfaceArea : double.NaN; } }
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
        /// "" if the result in Mesh is clean (see class comment), otherwise why not (NotCleanReason or refusal reason); "cancelled" if CancelF ended Apply() before it had a reason of its own.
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
        /// <summary> lost parts were looked for. false: after a success, a cancel, a refusal without a result or one by MaxLostSurfaceShare, and for an input that has no separate parts to judge (one part, more than 4,096 components, MinVolumeIoU 0) </summary>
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
        /// outward shells read as cavities, #1566), "lost_area" (MeasureLostArea), "lost_surface", "enclosed_space", "thickened_surface", "lost_pieces" and "shrunk_parts" (MarkLostSurface) and "surface.share", ".try" (a coarse wrap first), ".wrap", ".simplify" and ".reports" (WrapInput) when they run, and "frame" (the result scaled back from the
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
        /// true only when ResultReason is "" and NotCleanReason(Mesh, CheckSelfIntersections) is "" (a clean repaired mesh in Mesh). Clean, but not always the solid of the file: where InputWrapReason is not "", Mesh is a
        /// rough shell around its surfaces and no repair (by default where the repair would be refused), and InputWrapWarning says so. A caller that needs the repair itself sets WrapInput = None and gets false there.
        /// false if cancelled, if the input is empty, if its diagonal is not finite (ResultReason ScaleNotFinite) or coordinates are out of range (OutsideRange), if no triangle has an area (NoArea), if
        /// both the solidify fallback (eg the grid would be too large) and the alpha wrap failed (Mesh is then not replaced), or if the fallback result stays unclean
        /// (an unclean solidify result when the alpha wrap is off, failed, or rejected, or an unclean alpha wrap: ResultReason names the defect, mesh kept in Mesh). Also false with
        /// LostFarPart, LostSeparatePart (a closed part), LostFarOpenPart (an open part) or LostHollowSpace, the result in Mesh, if a separable part of an input
        /// of two or more parts is not in the result (MeshRobustRepairLostParts: judged against the part's own size), or if the alpha wrap is a thin shell around an input that has a solid (ThinShellWrap, in Mesh), or if the solidify result does not keep a part its grid does not resolve and the wrap is not taken (SolidifyTooCoarse, in Mesh), or on NestingAmbiguous / ScaleDisparity, or if the clean result lacks too much of the input's surface (SurfaceLost, in Mesh; see MaxLostSurfaceShare).
        /// </returns>
        public bool Apply()
        {
            if (RefuseOpenSurfaces && !(MinSolidShare > 0 && MinSolidShare <= 1))
                throw new ArgumentOutOfRangeException(nameof(MinSolidShare), "MinSolidShare must be above 0 and at most 1");
            if (!(MaxLostSurfaceShare >= 0 && MaxLostSurfaceShare <= 1))
                throw new ArgumentOutOfRangeException(nameof(MaxLostSurfaceShare), "MaxLostSurfaceShare must be from 0 to 1");
            // (CheckInsideOut) an input that is inside out as a whole is reversed first, so that every stage, and the nonzero rule, see its mirror
            DMesh3 given = Mesh;
            bool reversed = CheckInsideOut && given != null && given.TriangleCount > 0 && WindingContouring.InsideOutAsAWhole(given);
            if (reversed)
                given.ReverseOrientation(false);
            bool ok;
            // (whether CancelF ever said true in this call is remembered, so that it is not asked again and a CancelF that says so only once counts; its answers go through unchanged)
            Func<bool> userCancel = CancelF;
            System.Threading.CancellationToken token = Cancellation;
            int cancelSeen = 0;
            // (Cancellation counts as a cancel also in the stages that only ask CancelF; once seen, return true without re-asking userCancel)
            if (userCancel != null || token.CanBeCanceled)
                CancelF = () => {
                    if (System.Threading.Volatile.Read(ref cancelSeen) != 0)
                        return true;
                    bool cancel = token.IsCancellationRequested || (userCancel != null && userCancel());
                    if (cancel)
                        System.Threading.Volatile.Write(ref cancelSeen, 1);
                    return cancel;
                };
            try {
                ok = apply_unreversed();
            } catch {
                if (reversed && ReferenceEquals(Mesh, given))
                    given.ReverseOrientation(false);
                throw;
            } finally {
                CancelF = userCancel;
                // (an instance that its caller keeps holds no tree and no copy of the input)
                inputSolid = rawReferenceSolid = null;
                inputSolidOf = coreReference = null;
                repairedMesh = null;
                resultTree = null;
                readCopy = readCopyOf = null;
            }
            // (a refused or failed Apply() that left the input in Mesh leaves it as given)
            if (reversed && ReferenceEquals(Mesh, given) && ok == false) {
                given.ReverseOrientation(false);
                reversed = false;
            }
            InputReversedAsAWhole = reversed;
            // (a false without a reason of its own, after a cancel. A refusal that was settled before, eg one that retries could not cure, keeps its reason)
            bool wasCancelled = System.Threading.Volatile.Read(ref cancelSeen) != 0 || token.IsCancellationRequested;      // (an exact resolve that the token ended may be the last thing that ran)
            if (ok == false && (ResultReason == "" || ResultReason == "not repaired") && wasCancelled)
                ResultReason = "cancelled";
            CutShortByCancel = ok && wasCancelled;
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

        /// <summary>
        /// true if the last Apply() returned true although CancelF had said true during it. The result in Mesh is as described, but something after or beside it may be
        /// missing: a mark in ResultLosses, a measure of a report, or the check that refuses a result as SurfaceLost. To rely on those, run again without a cancel.
        /// </summary>
        public bool CutShortByCancel { get; private set; }

        bool apply_unreversed()
        {
            reset_apply_state();
            frameScale = 1;
            movedApart.Clear();
            LastFrameScale = 1;
            phase_timer.Restart();
            // unused vertices are no part of the solid, but far away they would make every threshold relative to the
            // diagonal (degenerate area, solidify cell size, wrap alpha) meaningless
            MeshEditor.RemoveUnusedVertices(Mesh);
            givenSurfaceArea = 0;
            foreach (int tid in Mesh.TriangleIndices())
                givenSurfaceArea += Mesh.GetTriArea(tid);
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
            HollowSpacesFilled = ThinHollowSpacesFilled = UnclearShellsFilled = WallsAcrossBodies = WallsUnderAHole = DoubtfulHollowSpaces = 0;
            UnclearShellPoints = OtherFilledShellPoints = null;
            HollowsAskedTwice = false;
            HollowSpacesPutBack = false;
            ResultVolumeIoU = MeasuredVolumeIoU = ResultVolumeMissing = ResultVolumeExtra = double.NaN;
            reset_lost_area();
            ResultPath = ResultPaths.None;
            stageFillCount = capFillCount = 0;
            stageFillArea = double.NaN;
            capFillArea = 0;
            fillsInResult = resultIsInput = false;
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
                var probe = new MeshAutoRepair(DMesh3.WithoutNormals());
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
            if (UnclearShellPoints != null)
                foreach (MeshRobustRepairHollows.ShellPoints shell in UnclearShellPoints)
                    shell.Scale(s);
            if (OtherFilledShellPoints != null)
                foreach (MeshRobustRepairHollows.ShellPoints shell in OtherFilledShellPoints)
                    shell.Scale(s);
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
        /// A very thin clean part that does go through the stages (this option off, or its box meets another part's and the input is not clean as a whole)
        /// can lose some of its volume without a mark: in made scenes up to 4 % for a closed plate 1e-4 as thick as it is long, 24 % for one 3e-5 as thick.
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
        internal DMesh3 welded_reading(DMesh3 input, Func<bool> cancelF, bool repeats, out bool touching)
        {
            DMesh3 m = WeldedOriented(input, cancelF, FullReading, repeats, out touching);
            if (touching && readings != null && readings.Differ == false) {
                DMesh3 full = WeldedOriented(input, cancelF, true, repeats, out _);
                readings.Differ = m == null || full == null ? m != full : same_mesh(m, full) == false;
            }
            return m;
        }

        // the reading for the hollow spaces of an input whose walls touch along edges, or null: welded (see welded_reading) shows them all
        internal DMesh3 hollow_reading(DMesh3 input, DMesh3 welded)
        {
            DMesh3 full = FullReading ? welded : WeldedOriented(input, CancelF, true, RepeatedTrianglesDropped > 0, out _);
            DMesh3 apart = full == null || welded == null ? null : MeshRobustRepairTouchingWalls.Separated(full, welded);
            return apart != null && MeshRobustRepairHollows.HasInnerShell(apart) ? apart : null;
        }

        // the hollow spaces of result by the reading for them. Where that is givenHollows, givenWelded has a say too: walls can hang together there otherwise, and what one of the two shows as filled is
        internal MeshRobustRepairHollows.Counts hollow_counts(DMesh3 reading, DMesh3 input, DMesh3 result)
        {
            MeshRobustRepairHollows.Counts counts = MeshRobustRepairHollows.Count(reading, input, result, true, CancelF, Cancellation);
            if (counts.Cancelled || ReferenceEquals(reading, givenHollows) == false || counts.Filled > counts.Thin)
                return counts;
            MeshRobustRepairHollows.Counts welded = MeshRobustRepairHollows.Count(givenWelded, input, result, true, CancelF, Cancellation);
            if (welded.Cancelled)
                return welded;
            return welded.Filled > welded.Thin ? welded : counts;
        }

        // result with the walls of the hollow spaces that it fills, null if none is put back; counted: the hollow spaces of the returned mesh (or result if null), or null to ask again
        internal DMesh3 with_hollow_walls(DMesh3 reading, DMesh3 input, DMesh3 result, bool ofAWall, out MeshRobustRepairHollows.Counts? counted, out bool cancelled)
        {
            DMesh3 with(DMesh3 by, DMesh3 m, bool closedOnly, out MeshRobustRepairHollows.Counts counts, out bool stepCancelled, bool needProbes = true) { return MeshRobustRepairHollows.WithWalls(by, input, m, CheckSelfIntersections, CancelF, out counts, ofAWall, resolves, closedOnly, Cancellation, out stepCancelled, needProbes); }
            counted = null;
            cancelled = false;
            if (CancelF()) {
                cancelled = true;
                return null;
            }
            if (ReferenceEquals(reading, givenHollows) == false) {
                DMesh3 one = with(reading, result, false, out MeshRobustRepairHollows.Counts filled, out bool stepCancelled);
                if (stepCancelled || filled.Cancelled) {
                    cancelled = true;
                    return null;
                }
                // (filled belongs to result; when one != null, walls were put back so the caller re-counts one)
                counted = one == null ? (MeshRobustRepairHollows.Counts?)filled : null;
                return one;
            }
            DMesh3 firstWalled = with(reading, result, true, out MeshRobustRepairHollows.Counts firstCounts, out bool c1);
            if (c1) {
                cancelled = true;
                return null;
            }
            // (secondCounts is only used when both firstWalled and walled2 are null, in which case firstWalled ?? result is result)
            DMesh3 walled2 = with(givenWelded, firstWalled ?? result, false, out MeshRobustRepairHollows.Counts secondCounts, out bool c2, needProbes: firstWalled == null);
            if (c2) {
                cancelled = true;
                return null;
            }
            DMesh3 walled = walled2 ?? firstWalled;
            if (walled == null) {
                // (exact rule of hollow_counts(reading, input, result): firstCounts on reading, else secondCounts on givenWelded if it finds non-thin filled hollows)
                counted = firstCounts.Filled > firstCounts.Thin ? firstCounts : (secondCounts.Filled > secondCounts.Thin ? secondCounts : firstCounts);
                return null;
            }
            MeshRobustRepairHollows.Counts walledCounts = hollow_counts(reading, input, walled);
            if (walledCounts.Cancelled) {
                cancelled = true;
                return null;
            }
            if (walledCounts.Filled == 0) {
                counted = walledCounts;
                return walled;
            }
            // (a loose piece that is a closed wall in givenHollows, eg a strip between two torn walls, can keep one of those from fitting: then the other way round)
            DMesh3 byWelded;
            if (firstWalled == null) {
                byWelded = walled2;
            } else {
                byWelded = with(givenWelded, result, false, out _, out bool c3, needProbes: false);
                if (c3) {
                    cancelled = true;
                    return null;
                }
            }
            DMesh3 other = byWelded;
            if (byWelded != null) {
                DMesh3 other2 = with(reading, byWelded, true, out _, out bool c4, needProbes: false);
                if (c4) {
                    cancelled = true;
                    return null;
                }
                other = other2 ?? byWelded;
            }
            if (other == null) {
                counted = walledCounts;
                return walled;
            }
            MeshRobustRepairHollows.Counts otherCounts = hollow_counts(reading, input, other);
            if (otherCounts.Cancelled) {
                cancelled = true;
                return null;
            }
            if (otherCounts.Filled < walledCounts.Filled) {
                counted = otherCounts;
                return other;
            }
            counted = walledCounts;
            return walled;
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
            double capArea = 0;
            CurvedSheetsCapped = RepairF == null && ConfigureRepair == null ? CapCurvedSheets(Mesh, out refusedCaps, out capArea) : 0;
            capFillCount = CurvedSheetsCapped;
            capFillArea = capArea * frameAreaBack();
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
            givenHollows = inputTouching ? hollow_reading(Mesh, givenWelded) : null;
            DMesh3 hollowGiven = givenHollows != null || MeshRobustRepairHollows.HasInnerShell(givenWelded ?? Mesh) ? new DMesh3(Mesh) : null;
            DMesh3 hollowReading = hollowGiven == null ? null : givenHollows ?? givenWelded ?? hollowGiven;
            // (of the input alone: it stays where another attempt takes the place of this one)
            WallsAcrossBodies = MeshRobustRepairWallsAcross.Count(givenWelded ?? Mesh, CancelF);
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
                DMesh3 withBodies = MeshRobustRepairLostBodies.PutBack(oriented_copy(givenWelded ?? partsInput), Mesh, CancelF, Cancellation, out int back, out int missing, out bool bodiesCancelled);
                if (bodiesCancelled) {
                    ok = false;
                } else {
                    Mesh = withBodies ?? Mesh;
                    BodiesPutBack += back;          // (with those of the clusters: the union is measured again, and finds them there)
                    BodiesLost = missing;
                }
                end_phase("bodies");
            }
            MeshRobustRepairHollows.Counts? hollowCounts = null;
            DMesh3 hollowCountsMesh = null;
            int hollowCountsStamp = 0;
            // (#3248) the walls of the hollow spaces that the result fills are put back, before the check for lost parts, which asks for pieces of them too
            if (ok && hollowReading != null && NoHollowsPutBack == false) {
                DMesh3 withWalls = with_hollow_walls(hollowReading, hollowGiven, Mesh, RepairsAWall, out MeshRobustRepairHollows.Counts? counted, out bool hollowsCancelled);
                if (hollowsCancelled) {
                    ok = false;
                } else {
                    HollowSpacesPutBack = withWalls != null;
                    Mesh = withWalls ?? Mesh;
                    hollowCounts = counted;
                    if (counted != null) {
                        hollowCountsMesh = Mesh;
                        hollowCountsStamp = Mesh.ShapeTimestamp;
                    }
                }
                end_phase("hollows");
            }
            if (ok && completing != null) {
                if (parts != null)
                    put_back_lost_parts(parts, partsInput, partKind);
                ok = CancelF() == false && (farPartInput == null || final_lost_part(farPartInput, Mesh) == false);
            }
            // (only reuse counts computed on this exact mesh; completion may have replaced Mesh)
            if (hollowCounts != null && (ReferenceEquals(Mesh, hollowCountsMesh) == false || Mesh.ShapeTimestamp != hollowCountsStamp))
                hollowCounts = null;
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
                MeshRobustRepairHollows.Counts counts = hollowCounts ?? hollow_counts(hollowReading, hollowGiven, Mesh);
                if (counts.Cancelled) {
                    ok = false;
                } else {
                    HollowsAskedTwice = NoHollowsPutBack == false && hollowCounts == null && givenHollows == null;
                    thinWalls.RemoveAll(counts.HasThin);
                    HollowSpacesFilled = counts.Filled;
                    ThinHollowSpacesFilled = counts.Thin;
                    UnclearShellsFilled = counts.Unclear;
                    UnclearShellPoints = counts.UnclearPoints;
                    OtherFilledShellPoints = counts.OtherFilledPoints;
                    // (a wrap has solid around every wall, wherever that stands)
                    WallsUnderAHole = UsedAlphaWrap ? 0 : counts.UnderHole;
                    if (counts.Filled > counts.Thin && RefuseFilledHollows) {
                        ResultReason = ResultReason == "" ? HollowFilled : HollowFilled + "; " + ResultReason;
                        ok = false;
                    }
                    end_phase("hollows_check");
                }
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
            if (marks_lost_surface && lostAreaInput != null && (ok || ResultPath != ResultPaths.None) && CancelF() == false) {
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
            ThickenedSurfaceShare = DividedSpaceShare = ThinNewWallShare = double.NaN;
            LostSurfaceShare = LostOpenSurfaceShare = GoneSurfaceShare = AddedSurfaceShare = FilledSpaceShare = CoveredSurfaceShare = double.NaN;
            LostPieceLength = FilledPieceLength = double.NaN;
            LostSolidLength = LostSolidDepth = double.NaN;
            lossesOfAll = Losses.None;
            LostSurfaceAttempt = LostSurfaceAttempts.None;
            SurfaceInputSolidShare = double.NaN;
            UsedSurfaceThickness = 0;
            InputWrapReason = "";
            InputWrapFilledShare = double.NaN;
            NextStep = "";
            ResultLosses = Losses.None;
            BodiesPutBack = BodiesLost = 0;
            PartsChanged = -1;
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

        /// <summary> tests: number of mark_lost_surface calls executed on the calling thread </summary>
        [ThreadStatic] internal static int LostSurfaceMarksOnThisThread;

        // MarkLostSurface, in the working frame (a share does not depend on it). Cancelled: not measured
        void mark_lost_surface(DMesh3 input, DMesh3 result)
        {
            ++LostSurfaceMarksOnThisThread;
            double tol = LostSurfaceMarkTolerance * MeshRepairMetrics.LargestPartDiagonal(input);
            // (nothing to measure, or coordinates that are not finite: not marked, and LostSurfaceShare says that it was not measured)
            if (input.TriangleCount == 0 || !(tol > 0 && tol < double.PositiveInfinity))
                return;
            MeshRobustRepairLostArea.Report rep = MeshRobustRepairLostArea.Measure(input, result, tol, true, CancelF, true, Math.Max(tol, stage_term()), farthest: false, resultTree: kept_tree(result), unchanged: unchanged_of(input, result));
            if (rep == null || !(rep.InputArea > 0 && rep.InputArea < double.PositiveInfinity))
                return;
            LostSurfaceShare = (rep.LostOutsideArea - rep.MovedArea) / rep.InputArea;
            LostOpenSurfaceShare = rep.LostOpenArea / rep.InputArea;
            ResultLosses |= surface_losses(LostSurfaceMarkShare, ResultLosses);
        }

        // the flags of LostSurfaceShare and LostOpenSurfaceShare for one limit, beside the flags known already
        Losses surface_losses(double limit, Losses known)
        {
            double solid = LostSurfaceShare - LostOpenSurfaceShare;
            Losses losses = (solid > limit ? Losses.OuterSurface : Losses.None) | (LostOpenSurfaceShare > limit ? Losses.OpenSurface : Losses.None);
            // (both small, together above the limit: the larger one)
            if (LostSurfaceShare > limit && (known | losses) == Losses.None)
                losses = solid >= LostOpenSurfaceShare ? Losses.OuterSurface : Losses.OpenSurface;
            return losses;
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
                    Mesh = DMesh3.WithoutNormals();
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
                    MeshEditor.AppendKeepingNormals(union, passed);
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
        internal DMesh3 givenWelded;
        internal DMesh3 givenHollows;        // (what givenWelded does not show of the hollow spaces: see hollow_reading; null: it shows them)
        internal DMesh3 givenFor;
        internal bool coreInputWasGiven;      // (the first apply_core ran on the mesh that givenWelded was taken from: a retry must give its reference the same way)
        int givenStamp;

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
        // these shells, for the check of SolidBooleanPipeline
        internal List<MeshRobustRepairHollows.ShellPoints> UnclearShellPoints, OtherFilledShellPoints;
        /// <summary>
        /// the number of walls of the last Apply()'s input that lie in several bodies of the other orientation together and in none of them alone, eg across the joint of two bodies that touch, or in one
        /// of them alone while another one, whose surface runs through the wall, has more than half of it. Each is that of a
        /// hollow space or a body stored inside out; the input does not say which, and Mesh has the one or the other. 0 without a result. Above 0 ResultLosses has UnclearHollowSpace
        /// </summary>
        public int WallsAcrossBodies { get; private set; }
        /// <summary>
        /// the number of closed walls of the last Apply()'s input that run inward under a hole of the surface around them, and that Mesh has empty, or solid with solid around it. Each is a body stored inside out, eg
        /// in front of an open surface, or the wall of a hollow space; the input does not say which, and Mesh has the one or the other. Above 0 ResultLosses has UnclearHollowSpace. 0 for an alpha wrap, which has solid around every wall
        /// </summary>
        public int WallsUnderAHole { get; private set; }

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
        List<AsGivenCandidate> asGivenCandidates = new List<AsGivenCandidate>();
        /// <summary> (tests) the longest boundary loop that the wrap's hole fill closes, in alphas of the wrap (RobustRepairWrapHoleFill.MaxLoopAlphas); 0 = no fill </summary>
        internal double WrapFillLoopAlphas = RobustRepairWrapHoleFill.MaxLoopAlphas;

        /// <summary> how far SeparateTouchingVertices moves a vertex, relative to the distance to the centroid of its neighbours </summary>
        internal double SeparateFraction = DefaultSeparateFraction;
        internal const double DefaultSeparateFraction = 1e-4;

        static readonly KeyValuePair<Defects, string>[] defect_reasons = {
            new KeyValuePair<Defects, string>(Defects.Empty, "empty"),
            new KeyValuePair<Defects, string>(Defects.NotClosed, "not closed"),
            new KeyValuePair<Defects, string>(Defects.Bowties, "bowties"),
            new KeyValuePair<Defects, string>(Defects.DegenerateTriangles, "degenerate triangles"),
            new KeyValuePair<Defects, string>(Defects.InconsistentOrientation, "inconsistent orientation"),
            new KeyValuePair<Defects, string>(Defects.InsideOutComponents, "inside-out components"),
            new KeyValuePair<Defects, string>(Defects.SelfIntersections, "self-intersections"),
        };
    }
}
