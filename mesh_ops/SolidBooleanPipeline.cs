using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Why a SolidBooleanPipeline reduction stopped where it did (SolidBooleanReport.StopReason).
    /// </summary>
    public enum SolidBooleanStopReason
    {
        /// <summary> no reduction criterion was set: the exact boolean result is returned as it is </summary>
        NotReduced = 0,
        /// <summary> the target (triangle count, or no edge shorter than MinEdgeLength left, or the MaxQuadricError budget used up) was reached </summary>
        TargetReached = 1,
        /// <summary> the boolean result has no triangles (eg the intersection of disjoint meshes), or MinThickness removed all of it: nothing to reduce </summary>
        EmptyResult = 2,
        /// <summary> most blocked edges would have made a triangle intersect another one (Reducer.PreventSelfIntersections), eg thin walls or narrow gaps (a mesh at its minimum is reported as Exhausted) </summary>
        SelfIntersectionGuard = 3,
        /// <summary>
        /// as SelfIntersectionGuard, but at least half of the edges the guard blocks have an end where the result's solids touch
        /// (duplicated vertices of one position, SolidBooleanReport.ContactsResult): a collapse that keeps the surface on a
        /// contact would touch the other sheet there, and the guard refuses it. The contacts limit the reduction also
        /// through the other causes (the sheets along a contact line cannot follow the collapses next to it): the detail
        /// then says how many edges are at contacts
        /// </summary>
        Contacts = 4,
        /// <summary> most blocked edges would have moved the surface farther than MaxDeviation from the boolean result </summary>
        DeviationBound = 5,
        /// <summary> most blocked edges would have flipped or folded a triangle over, or made one below MinTriangleQuality </summary>
        TriangleQuality = 6,
        /// <summary> most blocked edges were not possible in the topology (the link condition: a collapse would pinch the surface) </summary>
        Topology = 7,
        /// <summary> no edge was blocked, or the result is a minimal mesh (4 triangles per connected component, a tetrahedron; the guard then refuses the last collapse): nothing left to collapse </summary>
        Exhausted = 8
    }

    /// <summary>
    /// What a SolidBooleanPipeline run returned, as a fact next to its Status (SolidBooleanReport.ResultKind): it tells the results a caller
    /// treats differently apart, which Status (Success) and Clean do not: a clean solid, a solid with contacts, a solid with another defect, an
    /// empty result that is exact, and an empty result that the pipeline made empty. It judges nothing: Clean, NotCleanReason and OnlyContacts
    /// keep their meaning.
    /// </summary>
    public enum SolidBooleanResultKind
    {
        /// <summary> no result: Compute() failed (Status says why), was cancelled, was refused by Verification, or has not run </summary>
        None = 0,
        /// <summary> a non-empty result that is clean (Report.Clean). A result from which the rounding removed some parts, and that is clean, is a Solid too: Report.RoundingRemoved lists them </summary>
        Solid = 1,
        /// <summary>
        /// a non-empty result whose only defects are contacts of the exact solid (Report.OnlyContacts: the solids touch at points or along
        /// edges; NotCleanReason says "self-intersections" there). It is the exact result, valid, with duplicated vertices at the contacts
        /// </summary>
        SolidWithContacts = 2,
        /// <summary> a non-empty result with another defect: Report.NotCleanReason says which (and with "self-intersections", Report.OnlyContacts is false: a real crossing) </summary>
        SolidNotClean = 3,
        /// <summary>
        /// an empty result and the exact result is empty (eg the intersection of two boxes that touch in a plane, or of disjoint solids): the
        /// answer is right. Report.NotCleanReason is "empty" then, as for any empty mesh. "Exact" means exact for the inputs as fed to the exact
        /// stage: after an InputGrid snap (or the Grid step) a thin overlap may have been closed by the snap and the snapped solids only touch;
        /// Report.InputSnappedVertices above 0 is the hint
        /// </summary>
        EmptyExact = 4,
        /// <summary>
        /// an empty result that the pipeline made empty, although the exact result had volume (rounding, MinThickness) or possibly had volume
        /// (ThinInputs = TreatAsEmpty): the rounding removed all of it as a component thinner than its bound can resolve (Report.RoundingRemoved
        /// lists them: a real slab of 1e-12 at coordinates of 0.5), or MinThickness removed the solids (Report.RemovedThinSolids), or an input
        /// that MinThickness found thin was treated as empty (Report.ThinInputs; the exact stage never saw it, so the exact result may have been
        /// empty too). Not an answer that "the solids do not overlap"
        /// </summary>
        EmptyAfterRounding = 5
    }

    /// <summary> one input that was not closed in the winding number sense and was repaired before the boolean </summary>
    public sealed class SolidBooleanInputRepair
    {
        /// <summary> index of the input </summary>
        public int Index;
        /// <summary> "MeshAutoRepair", "MeshRobustRepair", or "MeshMiteredOffset" (the repair that made the input closed) </summary>
        public string Method;
        /// <summary> triangles of the input and of its repaired copy </summary>
        public int TrianglesBefore, TrianglesAfter;
        /// <summary> time of the repair or repairs of this input, in milliseconds (without the self-intersection check of a MeshAutoRepair copy, which Report.RepairMilliseconds includes) </summary>
        public long Milliseconds;
        /// <summary> MeshRobustRepair.ResultReason of the repair that was used ("" for every clean repair, and always empty for "MeshAutoRepair" and "MeshMiteredOffset"; an unclean MeshRobustRepair returns Apply() false and is refused with Status OpenInput) </summary>
        public string ResultReason = "";
        /// <summary> with RepairOnRefusal: the stage of MeshRobustRepair that gave the copy (Solidify and AlphaWrap remesh the whole surface); None for a repair by InputRepair </summary>
        public MeshRobustRepair.ResultPaths RepairPath = MeshRobustRepair.ResultPaths.None;
        /// <summary> with RepairOnRefusal: the volume enclosed by the triangles (signed; of an open input that of the cone over them) and their area, of the input and of its repaired copy; NaN for a repair by InputRepair </summary>
        public double VolumeBefore = double.NaN, VolumeAfter = double.NaN, AreaBefore = double.NaN, AreaAfter = double.NaN;
        /// <summary> with RepairOnRefusal: MeshRobustRepair.ResultVolumeIoU, the volume that the input's winding number solid and the repaired copy share relative to their union (an estimate); NaN for a repair by InputRepair and where the input encloses no volume </summary>
        public double VolumeIoU = double.NaN;
        /// <summary> with RepairOnRefusal: the input is an open tool of a Difference that may be a cutting surface (OpenShare above RepairOnRefusalMarkOpenShare) and was closed into a solid because the run with it as it is was refused </summary>
        public bool ClosedSurface;
        /// <summary> with RepairOnRefusal: SolidBooleanPipeline.OpenShare of the input (NaN for a repair by InputRepair). VolumeIoU compares the copy with what the winding number makes of the open input, so it does not show a large missing part; this does </summary>
        public double OpenShare = double.NaN;
        /// <summary>
        /// with MeshAutoRepair: components that run against the solid around them in the input, as the wall of a hollow space does, but of which the repair kept half or less, so that the input does not
        /// say what they were. They are filled, and Report.RepairVolumeNotConfirmed is set
        /// </summary>
        public int UnclearHollowSpaces;
        /// <summary>
        /// with MeshRobustRepair: the shells inside the solid of the input that run the same way as it (MeshRobustRepair.UnclearShellsFilled), eg the wall of a hollow space with the wrong
        /// orientation. The input does not say which it is; they are taken for solid (nonzero rule), so a cut does not open them. For an input that needs no repair see
        /// SolidBooleanReport.InputsWithWindingOutsideZeroOne. Not a fault by itself; where the winding number of the input as given has one sign in the shell
        /// and the other sign close around it, it may be a hollow space, and Report.RepairVolumeNotConfirmed is set
        /// </summary>
        public int UnclearShellsFilled;
        internal List<MeshRobustRepairHollows.ShellPoints> UnclearShellPoints, OtherFilledShellPoints;
        /// <summary>
        /// with MeshRobustRepair: walls that lie in several bodies of the input together (MeshRobustRepair.WallsAcrossBodies): hollow spaces, or bodies inside out. The input does not say which, and the
        /// repaired copy has the one or the other. Not a fault by itself; RepairLosses has UnclearHollowSpace then
        /// </summary>
        public int WallsAcrossBodies;
        /// <summary> with MeshRobustRepair: closed walls that run inward under a hole of the surface around them (MeshRobustRepair.WallsUnderAHole): hollow spaces, or bodies inside out </summary>
        public int WallsUnderAHole;
        /// <summary> with MeshRobustRepair: the repair had filled a hollow space and its wall was put back (MeshRobustRepair.HollowSpacesPutBack) </summary>
        public bool HollowSpacesPutBack;
        /// <summary>
        /// with RepairOnRefusal: separate open parts of the input that enclose nothing (loose sheets) and are not in the repaired copy, and their share of the input's area. MeshRobustRepair refuses such a copy
        /// (LostFarOpenPart); for a boolean of solids it is used, and Report.RepairVolumeNotConfirmed is always set. 0 for a copy that the repair did not refuse
        /// </summary>
        public int OpenPartsLost;
        /// <summary> see OpenPartsLost </summary>
        public double OpenPartsLostAreaShare;
        /// <summary>
        /// the share (0 to 1) of the copy's area that lies farther than 0.5 % of the diagonal from the input: surface that the repair added, eg the lid over an opening that it closed
        /// (MeshRobustRepair.AddedSurfaceTolerance). NaN if not measured (the run has no result). What it can be worth is in SolidBooleanReport.ClosedOpeningVolumeShare
        /// </summary>
        public double AddedSurfaceShare = double.NaN;
        /// <summary>
        /// with MeshRobustRepair: what the repaired copy is known to have lost of the input or changed (MeshRobustRepair.ResultLosses), eg surface of a thin wall, a sheet that became a plate, a wrap that
        /// left out space that the input encloses, or a closed space that it filled partly (see also SolidBooleanReport.DividedSpaceVolumeShare), or that the input has a wall it could not read for sure (WallsAcrossBodies, WallsUnderAHole). A hint about the copy, not about the result: the operation may not need what is gone. Changes neither the result nor Report.RepairVolumeNotConfirmed.
        /// A single small piece that is gone or filled is not looked for (MeshRobustRepair.LostPieceLength).
        /// None: nothing known, always for the other methods
        /// </summary>
        public MeshRobustRepair.Losses RepairLosses = MeshRobustRepair.Losses.None;
        /// <summary> the shares behind RepairLosses: the fields of these names of MeshRobustRepair, NaN if not measured </summary>
        public double LostSurfaceShare = double.NaN, LostOpenSurfaceShare = double.NaN, ThickenedSurfaceShare = double.NaN, WrapMissingVolumeShare = double.NaN, DividedSpaceShare = double.NaN;
        internal void SetLosses(LossesOfRepair x)
        {
            RepairLosses = x.Losses;
            LostSurfaceShare = x.LostSurface;
            LostOpenSurfaceShare = x.LostOpenSurface;
            ThickenedSurfaceShare = x.ThickenedSurface;
            WrapMissingVolumeShare = x.WrapMissingVolume;
            DividedSpaceShare = x.DividedSpace;
        }
        // the marks of a finished repair, also kept with its copy (SolidBooleanRepairCache)
        internal readonly struct LossesOfRepair
        {
            public readonly MeshRobustRepair.Losses Losses;
            public readonly double LostSurface, LostOpenSurface, ThickenedSurface, WrapMissingVolume, DividedSpace;
            public LossesOfRepair(MeshRobustRepair repair)
            {
                Losses = repair.ResultLosses;
                LostSurface = repair.LostSurfaceShare;
                LostOpenSurface = repair.LostOpenSurfaceShare;
                ThickenedSurface = repair.ThickenedSurfaceShare;
                WrapMissingVolume = repair.WrapMissingVolumeShare;
                DividedSpace = repair.DividedSpaceShare;
            }
        }
        /// <summary> with RepairOnRefusal: the copy was kept by an earlier run (RepairOnRefusalCache, RepairOnRefusalRemember), no repair ran </summary>
        public bool Reused;
        // what the copy lacks and adds, and the copy where that is still to be found (InputRepair)
        internal SolidBooleanPipeline.CopyDifference Difference;
        internal DMesh3 Copy;
    }

    /// <summary>
    /// One step of the route a SolidBooleanPipeline run took for its inputs (Report.Route), in the order taken: what was done, why, and what it changed.
    /// The names so far: "SheetRole" (an open tool of a Difference is used as a sheet; after a cut, Change ends with the share of the first
    /// input's volume that the Difference removed), "Fallback" (the sheet role refused: the inputs are used as
    /// solids), "InputRepair" (an open input was closed on a copy), "Refused" (an open input is left and the run fails with OpenInput) and
    /// "Grid" (with AutomaticSteps: the run failed and is done once more with the inputs snapped to the cell in Grid; the steps after it are
    /// those of that run, or, where it failed too, those of the run that goes on without the grid). "SheetExtension" (with SheetExtension on: the sheet role
    /// refused a sheet with RimInsideWorkpiece and the rim of that sheet was continued up to the workpiece's surface by MeshSheetExtension, or the extension
    /// was tried and refused; Reason says which sheet and why it refused, Change what the extension did, or the helper's refusal and that the run goes on without it).
    /// "ConflictSearch" (the run failed with RoundingNotClean after all these steps and the rounding left a crossing or a contact: it is done once more with
    /// ExactMeshBoolean.RoundingConflictSearch, #2978; Change says whether it failed too).
    /// "CrossedContacts" (after all other steps, where the run failed with RoundingNotClean and the rounding left sheets crossed in an edge where the solid touches
    /// itself: it is done once more with the rounding's last step for them, RoundingConflictSearch as well, #3379).
    /// "RepairOnRefusal" (with the option of that name: the run refused after all other steps and is done once more with repaired copies of the inputs, or no
    /// repair was possible; the steps after it are those of that run), and "Residue" (with that option: a run that still ended in RoundingNotClean is done a last time and
    /// accepts very thin pieces that the rounding removed, Report.RoundingRemoved, and tiny triangles of an input that are unchanged, Report.InputDegenerateKept).
    /// </summary>
    public sealed class SolidBooleanRouteStep
    {
        /// <summary> the name of the step, see the class </summary>
        public string Name;
        /// <summary> the input the step is about (index of Inputs), or -1 for a step about the run </summary>
        public int Input = -1;
        /// <summary> why the step was taken </summary>
        public string Reason;
        /// <summary> what the step changed </summary>
        public string Change;
        /// <summary> Fallback, and Grid after a refused sheet: the reason the sheet role refused (the witness is in Reason), else None </summary>
        public ExactMeshBoolean.SheetRefusal SheetReason = ExactMeshBoolean.SheetRefusal.None;
        /// <summary> for the step Grid: the cell the inputs were snapped to (a power of two); 0 otherwise </summary>
        public double Grid;
    }

    /// <summary>
    /// One try of the sheet extension (SolidBooleanPipeline.SheetExtension) for a sheet that the sheet role refused with RimInsideWorkpiece: what
    /// MeshSheetExtension did with it (Report.SheetExtensions, in the order of the tries; each sheet at most once per Compute). The strip is not an input
    /// the caller passed: what it adds is reported here, and NoInventedSurface counts the extended sheet as a reference surface of the result.
    /// </summary>
    public sealed class SolidBooleanSheetExtension
    {
        /// <summary> the index of the sheet in Inputs </summary>
        public int Input;
        /// <summary> true: the caller stated the sheet in InputRoles; false: the pipeline routed the open tool to the sheet role by itself </summary>
        public bool Stated;
        /// <summary> the helper's status: Success (the strip was built, or nothing was to add: see Applied) or its refusal </summary>
        public MeshSheetExtension.ExtensionStatus Status;
        /// <summary> the helper's witness where it refused, else empty </summary>
        public string Reason = "";
        /// <summary> true: the strip was added and the extended sheet was handed to a run of the pipeline </summary>
        public bool Applied;
        /// <summary> true: the extended sheet is in the run that is the result (false if the cut with it failed and the run went on without the extension) </summary>
        public bool InResult;
        /// <summary>
        /// Diagonal: the diagonal of the bounding box of the sheet as given, in the input's own frame (not rotation invariant: a rotated copy has another box). Depth: the largest depth of the
        /// sheet's rim inside the workpiece as the helper measured it (sampled: a lower bound), absolute. DepthRelative: Depth / Diagonal, the number that the helper's limit of 5 % is
        /// compared with, so a rim near the limit can be extended in one frame and refused in another. Also set for a refusal
        /// </summary>
        public double Diagonal, Depth, DepthRelative;
        /// <summary> the triangles of the strip, and the area of the strip inside the workpiece (the surface the extension adds to the cut; 0 if not applied) </summary>
        public int AddedTriangles;
        public double AddedArea;
    }

    /// <summary> one solid of the boolean result that MinThickness removed (an outer shell with the cavities inside it) </summary>
    public sealed class SolidBooleanThinSolid
    {
        /// <summary> triangles and shells (the outer shell and its cavities) of the solid </summary>
        public int Triangles, Shells;
        /// <summary> its volume (the outer shell minus its cavities) and its area (of all its shells) </summary>
        public double Volume, Area;
        /// <summary> 2 Volume / Area: the thickness of a flat slab or wall; a cube of edge a gives a / 3, a ball of radius r gives 2 r / 3 </summary>
        public double Thickness;
        /// <summary> the centre of the bounding box of the outer shell </summary>
        public Vector3d Center;
    }

    /// <summary>
    /// one closed component of a closed input that was inside-out and thinner than its bound (1e-5 of its own extent), and that the pipeline
    /// dropped (from a copy) before the boolean instead of refusing the run (SolidBooleanReport.DroppedInsideOutComponents, #1555)
    /// </summary>
    public sealed class SolidBooleanDroppedComponent
    {
        /// <summary> index of the input it belongs to </summary>
        public int Input;
        /// <summary> its triangles </summary>
        public int Triangles;
        /// <summary> its signed volume (negative: inside-out) and its area </summary>
        public double Volume, Area;
        /// <summary> 2 |Volume| / Area, below Bound </summary>
        public double Thickness;
        /// <summary> the bound it was compared with: 1e-5 (the default ExactMeshBoolean.RoundingMaxDisplacement) times Extent (#1567; until then the box diagonal of the largest component of all closed inputs) </summary>
        public double Bound;
        /// <summary> the extent of the component itself, the size that Bound is relative to (#1567): the largest distance from its first vertex to its other vertices, between half its diameter and its diameter, the same in every orientation up to rounding </summary>
        public double Extent;
        /// <summary> the centre of its bounding box </summary>
        public Vector3d Center;
    }

    /// <summary> one input thinner than MinThickness (SolidBooleanPipeline.ThinInputs) </summary>
    public sealed class SolidBooleanThinInput
    {
        /// <summary> index of the input </summary>
        public int Index;
        /// <summary> its volume (relative to the centre of its bounding box) and area </summary>
        public double Volume, Area;
        /// <summary> 2 |Volume| / Area </summary>
        public double Thickness;
        /// <summary> ExactMeshBoolean.IsWindingClosed of the input: for an open input the volume is an estimate </summary>
        public bool Closed;
    }

    /// <summary>
    /// Non-mutating O(V + T) welded-edge diagnosis of one input mesh, populated by
    /// <see cref="SolidBooleanPipeline.Diagnose"/> and on <see cref="SolidBooleanPipeline.Compute"/> input refusals.
    /// </summary>
    public sealed class SolidBooleanInputDiagnosis
    {
        /// <summary> 0-based index of this mesh in <see cref="SolidBooleanPipeline.Inputs"/> </summary>
        public int Index;
        /// <summary> true when the input slot is null </summary>
        public bool IsNull;
        /// <summary> vertex count (Mesh.VertexCount) </summary>
        public int VertexCount;
        /// <summary> triangle count (Mesh.TriangleCount) </summary>
        public int TriangleCount;
        /// <summary> true when every vertex in Mesh.VertexIndices() has finite x, y, z coordinates </summary>
        public bool Finite = true;
        /// <summary> first vertex ID with a non-finite coordinate, or -1 when Finite is true </summary>
        public int NonFiniteVertexId = -1;
        /// <summary> true when any triangle-used vertex coordinate is a nonzero IEEE-754 subnormal (|c| &lt; 2^-1022) </summary>
        public bool HasSubnormalCoordinates;
        /// <summary> true when triangle-used coordinates are nonzero and either HasSubnormalCoordinates is true or MaxAbsCoordinate is outside [2^-200, 2^200] </summary>
        public bool OutsideRoundingRange;
        /// <summary> largest finite absolute coordinate magnitude among triangle-used vertices (0 when empty) </summary>
        public double MaxAbsCoordinate;
        /// <summary> smallest positive finite absolute coordinate magnitude among triangle-used vertices (0 when none) </summary>
        public double MinPositiveCoordinate;
        /// <summary> true when the mesh is closed in the winding-number sense (matching ExactMeshBoolean.IsWindingClosed) </summary>
        public bool Closed;
        /// <summary> true when every welded undirected edge has even triangle incidence (closed after consistent reorientation) </summary>
        public bool ClosedIgnoringOrientation;
        /// <summary> number of welded undirected edges with odd triangle incidence (open boundary edges) </summary>
        public int BoundaryEdgeCount;
        /// <summary> number of connected boundary components/loops formed by boundary edges (0 when BoundaryEdgeCount == 0) </summary>
        public int BoundaryLoopCount;
        /// <summary> total length of boundary edges (edges with odd triangle incidence, by welded vertex position) </summary>
        public double BoundaryLength;
        /// <summary> total triangle surface area </summary>
        public double SurfaceArea;
        /// <summary> dimensionless openness ratio: BoundaryLength / sqrt(SurfaceArea) when SurfaceArea &gt; 0, else 0 </summary>
        public double BoundaryLengthRatio;
        /// <summary> triangles that would need flipping to consistently orient degree-2 manifold components (computed without mutating the input) </summary>
        public int InconsistentOrientationFlipCount;
        /// <summary> true when ClosedIgnoringOrientation is true and orientation disagrees across edges (Closed is false) </summary>
        public bool HasInconsistentOrientation;
        /// <summary> signed volume computed relative to the bounding-box center (power-of-two scaled against overflow/underflow) </summary>
        public double SignedVolume;
        /// <summary> true when Closed is true, TriangleCount &gt; 0, and ExactPredicates.VolumeSign is strictly negative (for multi-component meshes, Compute() and Diagnose() also honor DropThinInsideOut) </summary>
        public bool IsInsideOut;
        /// <summary> bounding-box diagonal length of triangle-used vertices (0 when empty or non-finite) </summary>
        public double BoundingExtent;
        /// <summary> estimated thickness 2 * |SignedVolume| / SurfaceArea for closed meshes, or width 2 * SurfaceArea / BoundaryLength for open meshes </summary>
        public double EstimatedThickness;
        /// <summary> overflow-safe volume-based thickness 2 * |V| / A computed in the normalized frame for ThinInputs parity </summary>
        internal double VolumeThickness;
        /// <summary> (tests) elementary work steps taken by DiagnoseInput (vertex/triangle/edge visits, hash probes, BFS steps, exact volume sign) to assert O(V + T) scaling without wall-clock flakiness </summary>
        internal long WorkSteps;
        /// <summary> true when WitnessPoint holds a finite 3D witness location for a detected defect </summary>
        public bool HasWitnessPoint;
        /// <summary> deterministic 3D witness point for the highest-priority defect on this input (Vector3d.Zero when HasWitnessPoint is false) </summary>
        public Vector3d WitnessPoint;
    }

    /// <summary>
    /// Risk class of a suggested <see cref="SolidBooleanRemediation"/>.
    /// </summary>
    public enum RemediationRiskClass
    {
        /// <summary> preserves the exact input geometry (e.g. raising budget or fixing option configuration) </summary>
        GeometryPreserving = 0,
        /// <summary> modifies input or output geometry within an explicit, bounded tolerance (e.g. InputGrid, SheetExtension, SeparateSelfContacts) </summary>
        BoundedGeometryChange = 1,
        /// <summary> depends on caller intent because geometry alone cannot determine the intended solid (e.g. hole repair vs sheet role, reorientation, AllowInsideOutInputs) </summary>
        IntentDependent = 2,
        /// <summary> diagnostic/witness only; no single pipeline option resolves the issue automatically without inspecting or editing the input meshes </summary>
        InspectOnly = 3
    }

    /// <summary>
    /// Strongly-typed, deterministic remediation or actionable-warning descriptor emitted in
    /// <see cref="SolidBooleanReport.Remediations"/>. Pure C# with zero JSON or CLI dependencies.
    /// </summary>
    public sealed class SolidBooleanRemediation
    {
        /// <summary> stable machine-readable action identifier (snake_case) </summary>
        public string ActionId = "";
        /// <summary> risk classification of applying this remediation </summary>
        public RemediationRiskClass Risk;
        /// <summary> true when applying this remediation requires caller/user intent confirmation </summary>
        public bool RequiresIntentConfirmation;
        /// <summary> 0-based index into <see cref="SolidBooleanPipeline.Inputs"/>, or -1 for whole-operation remediations </summary>
        public int TargetInput = -1;
        /// <summary> map of exact <see cref="SolidBooleanPipeline"/> public option names to suggested invariant-culture values </summary>
        public Dictionary<string, string> ParameterDelta = new Dictionary<string, string>();
        /// <summary> concise explanation of the assumption behind this remediation </summary>
        public string Assumption = "";
        /// <summary> structured numeric metrics backing this remediation or warning </summary>
        public Dictionary<string, double> Metrics = new Dictionary<string, double>();
        /// <summary> true when WitnessPoint holds a finite 3D witness location </summary>
        public bool HasWitnessPoint;
        /// <summary> deterministic 3D witness point (Vector3d.Zero when HasWitnessPoint is false) </summary>
        public Vector3d WitnessPoint;
    }

    /// <summary>
    /// What a SolidBooleanPipeline run did: counts, time per stage, repaired inputs and the reason the reduction stopped.
    /// </summary>
    public sealed class SolidBooleanReport
    {
        /// <summary>
        /// what the run returned, as a fact next to Status (see SolidBooleanResultKind): None without a result; Solid, SolidWithContacts or
        /// SolidNotClean for a non-empty result by Clean, OnlyContacts and NotCleanReason; EmptyExact or EmptyAfterRounding for an empty one.
        /// Set by Compute() for the result it returns (also after the Grid step, the sheet route's fallback or an input repair: the final
        /// result decides, and the removals it lists), None for a failed run
        /// </summary>
        public SolidBooleanResultKind ResultKind = SolidBooleanResultKind.None;
        /// <summary>
        /// the indices (as passed to the pipeline, ascending) of the closed inputs whose winding number is outside {0, 1} somewhere: 2 or more
        /// where the input overlaps itself (eg two overlapping copies of a box in one input, a cavity wall given outward), -1 where it is inside out.
        /// Read from the exact stage's winding numbers on both sides of the pieces of the arrangement, at no extra cost; empty if none, if the
        /// exact stage did not run, for an open input and a sheet, and for the pieces that the early-out of an Intersection or a Difference
        /// culled outside the first input (or of all inputs for an Intersection). The inputs of the run that is the result (after a Grid
        /// step or a fallback). It is a signal about the inputs, not a judgement of the result: the result is exact for the inputs as given, in
        /// winding number semantics, so a flagged input is one whose meaning may differ from what the caller meant. Status, Clean, NotCleanReason and
        /// OnlyContacts keep their meaning. Also set for a run that fails after the classification: InsideOutInput, a Verification refusal, a Cancelled after the boolean (ResultKind is None). Empty for a failure of the boolean itself: RoundingNotClean, OpenInput, BudgetExceeded, Cancelled during the boolean. It is computed on the pieces the exact stage classified, with the early-out cull on
        /// </summary>
        public List<int> InputsWithWindingOutsideZeroOne = new List<int>();
        /// <summary> triangles per input as given (before any repair) </summary>
        public int[] InputTriangles = new int[0];
        /// <summary> per input: ExactMeshBoolean.IsWindingClosed of the input as given (with InputGrid: of its snapped copy, unless InputsUsedUnsnapped lists it) </summary>
        public bool[] InputClosed = new bool[0];
        /// <summary> with InputGrid, or in the retry of the Grid step (AutomaticSteps): the input vertices that the snap moved (of all inputs); 0 otherwise </summary>
        public int InputSnappedVertices;
        /// <summary>
        /// with InputGrid: the indices (as passed to the pipeline, ascending) of the inputs used as given, unsnapped. The snap of a face that
        /// is not parallel to a coordinate plane (eg a Boolean result fed into the next step in a rotated frame) can fold thin triangles,
        /// and the boolean would keep the folds as contacts (#1805). Where a pair of triangles of any input intersects or touches in its
        /// snapped copy but not in the input as given (exact test, as MeshRobustRepair.NotCleanReason's self-intersections; vertices at one
        /// position count as one, so a soup that the snap welds is snapped), the run uses every input as given (a snapped tool next to an
        /// unsnapped input would be off its faces by up to half a cell): all indices are listed, InputSnappedVertices is 0 and the run is
        /// the one without InputGrid, except that the Grid step (AutomaticSteps) does not run either. A feature thinner than the grid that
        /// the snap collapses makes its faces touch, or a triangle degenerate that was not (a component that collapses to a point or a segment),
        /// so it is used as given too. Empty without InputGrid and where no snap folds
        /// </summary>
        public List<int> InputsUsedUnsnapped = new List<int>();
        /// <summary> the inputs with solid parts stored with both sides of every triangle (DoubledPartsMode; empty if none). ReadOneSide in the entry says whether the run used one side; as given, such a part is empty for the boolean </summary>
        public List<SolidBooleanDoubledInput> DoubledInputs = new List<SolidBooleanDoubledInput>();
        /// <summary> with RepairOnRefusal: the inputs with closed parts that were inside out and were turned on a copy, or that may be meant that way (UnclearParts) (empty if none) </summary>
        public List<SolidBooleanTurnedInput> TurnedInputs = new List<SolidBooleanTurnedInput>();
        /// <summary>
        /// the closed inputs with a hollow space that the result takes for solid only because the surface around it is stored more often than its own walls, eg a box stored twice with its hollow stored once (empty if none).
        /// A full box and a hollow one in one file have the same triangles, so the file does not say which is meant. Sets RepairVolumeNotConfirmed; the result itself is not changed. ExactMeshBoolean alone does not look for it
        /// </summary>
        public List<int> InputsWithFilledHollows = new List<int>();
        /// <summary> the inputs that were repaired, with the method (empty if none) </summary>
        public List<SolidBooleanInputRepair> RepairedInputs = new List<SolidBooleanInputRepair>();
        /// <summary>
        /// with RepairOnRefusal: the result was made from repaired copies and differs from the operation on the inputs as given (RepairResultError, SolidBooleanPipeline.RepairOnRefusalMaxResultError) or lost a part of them (RepairLostParts),
        /// or an input was open so wide that nobody can know the missing part (RepairOnRefusalMarkOpenShare), or the step
        /// Residue lost a part of an input so small that the rounding may move all its vertices to one point (RoundingRemoved, also without a repair), or a side of a part stored with both sides is a guess (SolidBooleanDoubledInput.UnclearSides, also without RepairOnRefusal), or InputRepair filled what may be a hollow space (SolidBooleanInputRepair.UnclearHollowSpaces) or RepairOnRefusal did so for a shell with the other sign of the winding number than around it (SolidBooleanInputRepair.UnclearShellsFilled) or thickened a surface that encloses one (ThickenOpenSheet), or copies of the surface around a hollow space fill it (InputsWithFilledHollows, also without a repair), or the result with its copy may differ from the operation on the inputs as given: look at the result. Not a refusal
        /// </summary>
        public bool RepairVolumeNotConfirmed;
        /// <summary>
        /// with SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed: the run with repaired copies had a result that is not confirmed by the inputs as given, or was not made because none could be, so the first refusal stands (or the first result, where that one was not clean).
        /// The step RepairOnRefusal of Route says why; without that option the result is returned, marked with RepairVolumeNotConfirmed
        /// </summary>
        public bool RepairResultRefused;
        /// <summary>
        /// with RepairOnRefusal, for a result made from repaired copies: the share of the solid that the operation on the inputs as given should have and that is on the wrong side
        /// in the result (missing and added), estimated by sample points; the inputs are read by their winding number (an open surface with contradicting triangles both ways). NaN where it was not measured (no repair, a cutting surface among the inputs, or no
        /// sample point in that solid or in the result: it is empty or too thin). Where no error is seen and too few points
        /// are in that solid to exclude one, the volumes of the repaired copies decide the mark
        /// </summary>
        public double RepairResultError = double.NaN;
        /// <summary>
        /// with RepairOnRefusal, for a result made from repaired copies: how many parts of the inputs as given (connected surfaces) the result lost although the operation should show them: more
        /// than a quarter of what shows of a solid is missing, or of a hollow space is filled, however small the part is. Found by sample points in each part (for a loss near a quarter the count can depend on the order of the triangles). Above 0 the result is marked (RepairVolumeNotConfirmed)
        /// </summary>
        public int RepairLostParts;
        /// <summary>
        /// the pieces of the inputs that the result was made without: surface of an input that is neither at the surface nor in the solid of the mesh that the boolean used in its place, connected at its corners. A repair leaves out what
        /// a closed mesh cannot hold (open sheets, loose triangles), and triangles that a file stores with both sides cancel in every boolean (without a repair only those with the same corners on both sides are seen). The cut of the operation itself does not count, nor does a sheet by its role.
        /// Pieces nearer than 2e-5 of the input's diagonal to the used mesh are not seen (0.02 after Solidify or AlphaWrap). Empty for most runs
        /// </summary>
        public List<SolidBooleanLeftOutPart> LeftOutParts = new List<SolidBooleanLeftOutPart>();
        /// <summary>
        /// the most that LeftOutParts can be worth: the volume of their convex hulls (one for pieces that lie together), or their area times their distance from the used mesh if that is less (a layer on its surface), or the space that a piece shuts off if that is more (a lid over a pit, found by rays), where the operation can show them, relative to the volume of the result. What bounds a solid of the file does not count here, because
        /// RepairResultError has seen it, nor does a wall without a repair that ends at other walls all around, eg between two hollow cells. An upper bound, not
        /// an estimate; PositiveInfinity where the result is empty. Above SolidBooleanPipeline.RepairOnRefusalMaxResultError the result is marked (RepairVolumeNotConfirmed)
        /// </summary>
        public double LeftOutVolumeShare;
        /// <summary>
        /// for a result made from repaired copies: how much of it is wrong at least because a repair divided a space that an input closes on all sides without saying whether it is solid
        /// (MeshRobustRepair.Losses.DividedSpace), relative to the volume of the result. Above SolidBooleanPipeline.RepairOnRefusalMaxResultError the result is marked (RepairVolumeNotConfirmed)
        /// </summary>
        public double DividedSpaceVolumeShare;
        /// <summary>
        /// for a result made from repaired copies: how much the shape of the closed openings can matter. Nobody knows whether the missing surface was flat or curved; a half ball over a round opening of area A and width d has the volume
        /// A d / 3, and this is the sum of that over the pieces of added surface, relative to the volume of the result (PositiveInfinity where the result is empty). The added area is in SolidBooleanInputRepair.AddedSurfaceShare
        /// </summary>
        public double ClosedOpeningVolumeShare;
        /// <summary>
        /// ClosedOpeningVolumeShare is above SolidBooleanPipeline.RepairOnRefusalMaxResultError: the solid depends on how the repair closed an opening. A mark, never a refusal, also with RepairOnRefusalRefuseNotConfirmed
        /// </summary>
        public bool ClosedOpeningNotConfirmed;
        /// <summary>
        /// with SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed: the result that was made and refused, for a caller who wants to look at it; the step RepairOnRefusal of Route says what was not confirmed. null if there is none, also where the
        /// repair was not tried because no result with it could be confirmed (without the option it is made, and marked)
        /// </summary>
        public DMesh3 UnconfirmedResult;
        /// <summary>
        /// the route of the inputs that are not closed, as the steps taken in their order, each with its reason and what it changed (see
        /// SolidBooleanRouteStep), and the Grid step of AutomaticSteps; empty when no input was tried as a sheet, repaired or refused as open
        /// and no Grid step ran
        /// </summary>
        public List<SolidBooleanRouteStep> Route = new List<SolidBooleanRouteStep>();
        /// <summary>
        /// with SheetExtension: one entry per sheet that the extension was tried for (also one that the helper refused), in the order of the tries; empty
        /// without the option and where no sheet was refused with RimInsideWorkpiece. Of the whole Compute, not only of the run that is the result
        /// </summary>
        public List<SolidBooleanSheetExtension> SheetExtensions = new List<SolidBooleanSheetExtension>();
        /// <summary> the time of the helper runs of SheetExtension (the diagnosis, the strip, its checks and its own cut), in milliseconds; 0 without them. The runs of the pipeline after it are in BooleanMilliseconds </summary>
        public long SheetExtensionMilliseconds;
        /// <summary> triangles of the exact boolean result (before the reduction) </summary>
        public int BooleanTriangles;
        /// <summary> the boolean's InsideOutCells: the components of the closed inputs that are inside-out (see ExactMeshBoolean.InsideOutCells) </summary>
        public int InsideOutCells;
        /// <summary> the boolean's InsideOutUndecided: components whose inside-out test found no ray (not expected) </summary>
        public int InsideOutUndecided;
        /// <summary> the boolean's Contacts and NonManifoldEdges (touching solids, see ExactMeshBoolean.Contacts); with MinThickness, ContactsBoolean counts what is left after the removal </summary>
        public int ContactsBoolean, NonManifoldEdgesBoolean;
        /// <summary>
        /// components of the boolean result thinner than the strict rounding bound (ExactMeshBoolean.Rounding.ScaleDisparity),
        /// which the strict boolean refused although the rounding left no intersection, degenerate triangle or false contact:
        /// the pipeline keeps that result (BooleanStatus stays RoundingNotClean) and counts them here; 0 otherwise. With
        /// MinThickness they are removed if they are thinner than it (RemovedThinSolids)
        /// </summary>
        public int ThinComponentsKept;
        /// <summary>
        /// with RepairOnRefusal: triangles of an input that are in the result as they were and are degenerate only by the size of the result (the limit is an area relative
        /// to the square of its diagonal, 1e-12): no edit of the rounding could remove them, so the last run accepted them (step Residue of Route). The result is closed and has no
        /// crossing, but Clean is false and ResultKind SolidNotClean because of them; 0 otherwise
        /// </summary>
        public int InputDegenerateKept;
        /// <summary>
        /// the closed components the boolean's rounding removed (ExactMeshBoolean.Rounding.RemovedComponentInfos: triangles, area, volume,
        /// thickness, reason), also where the run failed with BooleanStatus RoundingNotClean because one of them is a solid its
        /// coordinates resolve (#1216); empty if none
        /// </summary>
        public List<MeshRoundingRepair.RemovedComponentInfo> RoundingRemoved = new List<MeshRoundingRepair.RemovedComponentInfo>();
        /// <summary>
        /// the signed volume of the boolean's result before and after its rounding repair (MeshRoundingRepair.VolumeBefore, VolumeAfter):
        /// their difference is the volume the rounding moved, removed components included (RoundingRemoved lists those). Equal when the
        /// rounding changed nothing; both 0 when no rounding repair ran. They describe the rounding only: MinThickness and the reduction
        /// change the volume after it
        /// </summary>
        public double RoundingVolumeBefore, RoundingVolumeAfter;
        /// <summary>
        /// Verification NoInventedSurface: the share of the boolean result's area (before the reduction) in triangles with a sample farther than
        /// InventedSurfaceTolerance from every input as passed, the largest distance of a sample to an input surface, and the tolerance used;
        /// the distance of a sample that the fast path accepted is the exact distance to the triangle it accepted (an upper bound of the nearest distance,
        /// at most the tolerance), that of a far sample the exact nearest distance; all 0 without the mode or without a result surface
        /// </summary>
        public double InventedSurfaceShare, InventedSurfaceMaxDistance, InventedSurfaceTolerance;
        /// <summary> Verification NoInventedSurface: the area of the invented triangles (the share is the area over that of the result) </summary>
        public double InventedSurfaceArea;
        /// <summary> Verification NoInventedSurface: the number of the invented triangles (those with a sample farther than the tolerance) </summary>
        public int InventedTriangles;
        /// <summary> Verification RoundingVolume: |RoundingVolumeAfter - RoundingVolumeBefore| / |RoundingVolumeBefore| (0 when that is 0, or no rounding repair ran), the value MaxRoundingVolumeChange is compared with </summary>
        public double RoundingVolumeChange;
        /// <summary> Verification ExactQuantities: certified interval [ExactVolumeMin, ExactVolumeMax] enclosing the exact unrounded boolean result's signed volume in input units (0 when ExactQuantities is off or empty) </summary>
        public double ExactVolumeMin, ExactVolumeMax;
        /// <summary> Verification ExactQuantities: certified interval [ExactAreaMin, ExactAreaMax] enclosing the exact unrounded boolean result's surface area in input units (0 when ExactQuantities is off or empty) </summary>
        public double ExactAreaMin, ExactAreaMax;
        /// <summary> Verification TopologyPreservation: connected-component count and Euler characteristic (V - E + F) of the exact unrounded result E_s (0 when TopologyPreservation is off) </summary>
        public int ExactComponents, ExactEulerCharacteristic;
        /// <summary> Verification TopologyPreservation: connected-component count and Euler characteristic (V - E + F) after rounding, before MinThickness and reduction (0 when TopologyPreservation is off) </summary>
        public int RoundedComponents, RoundedEulerCharacteristic;
        /// <summary> Verification TopologyPreservation: connected-component count and Euler characteristic (V - E + F) of the final post-reduction result (0 when TopologyPreservation is off) </summary>
        public int ReducedComponents, ReducedEulerCharacteristic;
        /// <summary> the time of the Verification checks (0 without them) </summary>
        public long VerificationMilliseconds;
        /// <summary> the solids of the boolean result that MinThickness removed (empty without it) </summary>
        public List<SolidBooleanThinSolid> RemovedThinSolids = new List<SolidBooleanThinSolid>();
        /// <summary>
        /// the inside-out components of the closed inputs that were thinner than 1e-5 of their own extent and were dropped before the
        /// boolean (see SolidBooleanPipeline.AllowInsideOutInputs); empty otherwise
        /// </summary>
        public List<SolidBooleanDroppedComponent> DroppedInsideOutComponents = new List<SolidBooleanDroppedComponent>();
        /// <summary> with MinThickness: the inputs thinner than it (see ThinInputs); empty otherwise </summary>
        public List<SolidBooleanThinInput> ThinInputs = new List<SolidBooleanThinInput>();
        /// <summary> the triangle count asked for (TargetTriangleCount, or TargetFraction of BooleanTriangles); 0 for the other criteria </summary>
        public int TargetTriangles;
        /// <summary> triangles of the returned mesh </summary>
        public int ResultTriangles;
        /// <summary> positions of the returned mesh where two or more vertices lie (touching solids); at most ContactsBoolean: with PreventSelfIntersections (the default) the reduction creates no new ones; tested on touching boxes </summary>
        public int ContactsResult;
        /// <summary> MeshRobustRepair.NotCleanReason of the returned mesh (self-intersection check on): "" if clean </summary>
        public string NotCleanReason = "";
        /// <summary>
        /// only with NotCleanReason "self-intersections" (0 otherwise, nothing is computed): the triangles of the returned mesh
        /// that cross another triangle beyond what they share, exact (the set of CrossingTriangles over all vertices; vertices at
        /// one position count as one: a touch at a contact is not a crossing, a triangle that passes through another one is).
        /// Conservative in these cases of touching, which count as crossings: coincident, oppositely oriented triangles of a face
        /// contact without welded vertices (three shared positions, the far corners coincide), and a touch at a vertex or an
        /// edge without a duplicated vertex (eg a box standing on the face of another one), and in general two solids that touch
        /// along a plane with different triangulations (their coplanar triangles overlap and share at most one position). So the
        /// count is an upper bound of
        /// the true crossings and 0 means there is none. NotCleanReason reports degenerate triangles before self-intersections,
        /// so none is degenerate here. -1: the mesh has more than 20000 intersecting triangle pairs (contacts included) and a crossing
        /// among them: they are not counted, so that a heavily self-intersecting result does not make the final check expensive (and OnlyContacts is false)
        /// </summary>
        public int SelfIntersectingTriangles;
        /// <summary>
        /// true if NotCleanReason is "self-intersections" only because of contacts: ContactsResult &gt; 0 and
        /// SelfIntersectingTriangles == 0 (no triangle crosses another beyond what they share, with the two conservative cases of SelfIntersectingTriangles counted as crossings). False if the result is clean,
        /// has another NotCleanReason, or has a real crossing (a crossing next to a contact is told from a contact alone by this)
        /// </summary>
        public bool OnlyContacts;
        /// <summary>
        /// the returned mesh is clean (NotCleanReason == ""). A result with contacts is valid (manifold, with duplicated
        /// vertices where the solids touch) but NotCleanReason reports it as "self-intersections" at the touching points:
        /// with ContactsResult &gt; 0 look at OnlyContacts and SelfIntersectingTriangles before treating "self-intersections" as a
        /// defect (it is the last check of NotCleanReason, so closed, bowties, degenerate triangles and orientation have passed;
        /// OnlyContacts tells a contact alone from a real crossing, with or without a contact next to it). An empty result is Status Success with NotCleanReason "empty" and Clean false
        /// </summary>
        public bool Clean { get { return NotCleanReason.Length == 0; } }
        /// <summary> why the reduction stopped (see SolidBooleanStopReason) </summary>
        public SolidBooleanStopReason StopReason = SolidBooleanStopReason.NotReduced;
        /// <summary> a sentence on the stop reason with the counts it is based on </summary>
        public string StopDetail = "";
        /// <summary>
        /// the edges left in the result whose last collapse attempt was refused, by cause: the self-intersection guard, MaxDeviation,
        /// flip / fold-over / triangle quality, topology (all other); 0 for all if the reduction reached its target or none ran.
        /// An edge that was never tried (the run stopped at the target) is in none of them
        /// </summary>
        public int BlockedByGuard, BlockedByDeviation, BlockedByQuality, BlockedByTopology;
        /// <summary> of the blocked edges, those with an end at a position where the result's solids touch (ContactsResult) </summary>
        public int BlockedAtContacts;
        /// <summary> with PairContacts: the collapses of an edge together with its twin edge (two edges each); 0 otherwise </summary>
        public int PairedCollapses;
        /// <summary>
        /// with SeparateSelfContacts: the positions of the result where one solid touches itself (two or more vertices of one
        /// solid at one position; a solid is an outer shell with its cavities), before and after the separation; 0 without the option
        /// </summary>
        public int SelfContactsFound, SelfContactsLeft;
        /// <summary> with SeparateSelfContacts: the vertices moved </summary>
        public int SelfContactVerticesMoved;
        /// <summary>
        /// with SeparateSelfContacts: the contact vertices not moved because the move would have been at or below 16 units in the
        /// last place of their coordinates (Skipped), and the moves put back because a triangle then crossed another one or was
        /// degenerate (UndoneCrossing) or turned over (UndoneFlipped)
        /// </summary>
        public int SelfContactVerticesSkipped, SelfContactMovesUndoneCrossing, SelfContactMovesUndoneFlipped;
        /// <summary>
        /// with SeparateSelfContacts: true if the moves were all put back because the final check made again after them found the result
        /// worse (Solid > SolidWithContacts > SolidNotClean, eg a triangle that a move shrank below the tolerance of NotCleanReason without
        /// making it exactly degenerate); the result is then the one without the option, SelfContactsLeft is SelfContactsFound and
        /// SelfContactVerticesMoved is 0
        /// </summary>
        public bool SelfContactMovesRevertedAsWorse;
        /// <summary> with SeparateSelfContacts: the largest move of a vertex (up to the distance, plus the rounding of the coordinates) </summary>
        public double SelfContactMaxMove;
        /// <summary>
        /// PairContactsMode Auto: the second reduction (pairing on) ran because the first result was not clean with contacts left; it
        /// is kept (PairPassKept) if its NotCleanReason is the same or empty and it has fewer triangles (or as many and fewer contacts). False if it did not run
        /// </summary>
        public bool PairPassRan, PairPassKept;
        /// <summary> with PairPassRan: triangles of the first (unpaired) reduction's result </summary>
        public int PairPassFirstTriangles;
        /// <summary> time of the second reduction (PairPassRan) with its final check, in milliseconds; part of TotalMilliseconds, not of ReductionMilliseconds </summary>
        public long PairPassMilliseconds;
        /// <summary> time per stage in milliseconds: the input checks, the input repairs, the boolean, the reduction, the final check (with SeparateSelfContacts including the separation), and the sum </summary>
        public long InputCheckMilliseconds, RepairMilliseconds, BooleanMilliseconds, ReductionMilliseconds, FinalCheckMilliseconds, TotalMilliseconds;
        /// <summary>
        /// Per-input O(V + T) diagnostics populated by <see cref="SolidBooleanPipeline.Diagnose"/>, and on
        /// <see cref="SolidBooleanPipeline.Compute"/> input refusals (empty on clean Compute() runs that did not call Diagnose()).
        /// </summary>
        public List<SolidBooleanInputDiagnosis> InputDiagnostics = new List<SolidBooleanInputDiagnosis>();
        /// <summary>
        /// Deterministic, strongly-typed remediations and actionable warnings populated at the end of
        /// <see cref="SolidBooleanPipeline.Compute"/> and <see cref="SolidBooleanPipeline.Diagnose"/>.
        /// Non-empty for every Status != Success and every actionable warning on Success.
        /// </summary>
        public List<SolidBooleanRemediation> Remediations = new List<SolidBooleanRemediation>();

        // the fields a reduction sets (to put back those of the first reduction if the second one is not kept)
        internal SolidBooleanReport ReductionState()
        {
            return new SolidBooleanReport {
                StopReason = StopReason, StopDetail = StopDetail, TargetTriangles = TargetTriangles, PairedCollapses = PairedCollapses,
                BlockedByGuard = BlockedByGuard, BlockedByDeviation = BlockedByDeviation, BlockedByQuality = BlockedByQuality,
                BlockedByTopology = BlockedByTopology, BlockedAtContacts = BlockedAtContacts
            };
        }

        // the four fields of the final check (FinalCheck), taken over from the report of another check
        internal void SetFinalCheck(SolidBooleanReport from)
        {
            ContactsResult = from.ContactsResult;
            NotCleanReason = from.NotCleanReason;
            SelfIntersectingTriangles = from.SelfIntersectingTriangles;
            OnlyContacts = from.OnlyContacts;
        }

        internal void SetReductionState(SolidBooleanReport s)
        {
            StopReason = s.StopReason; StopDetail = s.StopDetail; TargetTriangles = s.TargetTriangles; PairedCollapses = s.PairedCollapses;
            BlockedByGuard = s.BlockedByGuard; BlockedByDeviation = s.BlockedByDeviation; BlockedByQuality = s.BlockedByQuality;
            BlockedByTopology = s.BlockedByTopology; BlockedAtContacts = s.BlockedAtContacts;
        }
    }

    /// <summary>
    /// An opt-in pipeline for the workflow "exact boolean on triangle soups, then a clean, closed solid with few
    /// triangles" without a prophylactic MeshRobustRepair of the inputs. It chains existing parts and changes none of
    /// them:
    /// <list type="number">
    /// <item><description>Every input is checked with ExactMeshBoolean.IsWindingClosed (cheap; unwelded copies of a vertex count as one,
    /// so an STL-like soup of a closed solid is closed). An open input of a Difference that is not the first and has no entry in
    /// InputRoles is tried as a sheet first (ExactMeshBoolean.InputRole.Sheet: the first input is cut along it exactly, nothing is
    /// repaired); if the sheet role refuses, the run is done again with the inputs as solids, as described next, and Report.Route
    /// lists the steps and their reasons. An input that fails and that the boolean refuses as open fails the
    /// run with Status OpenInput by default (InputRepair = Refuse): a missing face is missing information, and no repair
    /// knows what the input means (a solid with a hole, or an open cutting surface). An input that is closed once its
    /// flipped triangles agree is not open: the boolean refuses it with InconsistentOrientation by default (see
    /// Orientation). Only on request is an open input repaired, on a copy: with InputRepair = AutoRepair by MeshAutoRepair,
    /// with AutoRepairThenRobust also by MeshRobustRepair (which can resolve, solidify or wrap, so it changes the geometry
    /// more) as the fallback, or with ThickenOpenSheet by MeshMiteredOffset (DoubleSided thickening into a closed mitered
    /// shell). RepairedInputs of the report names each repaired input and the method.</description></item>
    /// <item><description>ExactMeshBoolean of all inputs (Union, Intersection or Difference: first minus the others), with AllowOpenMeshes = false,
    /// StrictRounding = true, and (whenever AllowInsideOutInputs is false) CountInsideOutCells = true (ConfigureBoolean runs before these are forced;
    /// SafeRounding remains configurable via ConfigureBoolean): the result is exact up to the
    /// rounding of the new vertices, within the relative bound of StrictRounding, or the run fails with BooleanFailed. One
    /// exception: a strict refusal whose only cause is components thinner than the bound (no intersection, degenerate
    /// triangle or false contact left) keeps the rounded result and counts them (Report.ThinComponentsKept). Then, with
    /// MinThickness, the solids thinner than it are removed (Report.RemovedThinSolids).</description></item>
    /// <item><description>One reduction with Reducer (PreventSelfIntersections, MaxDeviation if set, MinCollapseTriangleQuality =
    /// MinTriangleQuality): to a triangle count (TargetTriangleCount, or TargetFraction of the boolean result), to the
    /// edge length MinEdgeLength, or to the quadric error MaxQuadricError; at most one of them. Every collapse is
    /// checked exactly against all other triangles, so the reduction creates no intersection and no new contact; it can
    /// remove a contact of the boolean result (a contact vertex moved off the touching sheet), which ContactsResult
    /// shows. Vertices of the contacts are not frozen: they only block the collapses that would keep the surface on the
    /// touching sheet, and measured on touching boxes, spheres and cylinders that left the target reachable (the report
    /// counts the refusals at contacts).</description></item>
    /// <item><description>MeshRobustRepair.NotCleanReason of the returned mesh (Report.NotCleanReason, Report.Clean), and, if the target was
    /// not reached, the cause (Report.StopReason, StopDetail). Every refusal and actionable warning populates
    /// Report.Remediations; Diagnose() runs a fast non-mutating O(V + T) pre-flight scan (with InputGrid also the self-intersection check
    /// of the snapped copies) populating Report.InputDiagnostics
    /// and Report.Remediations without running the boolean.</description></item>
    /// </list>
    /// Compute() and Diagnose() can be called again (also after changing the settings); Result and Report belong to the last call.
    /// Inputs are not modified.
    /// </summary>
    public partial class SolidBooleanPipeline
    {
        /// <summary> what happens to an input that is not closed in the winding number sense </summary>
        public enum InputRepairModes
        {
            /// <summary> no repair: Compute() fails with Status OpenInput (default) </summary>
            Refuse = 0,
            /// <summary>
            /// MeshAutoRepair on a copy of the input. It fills holes by its own rules, without knowing the other inputs or what
            /// the open input means. For a solid with a small hole that is usually right; for an open cutting surface (a sheet
            /// used as the tool of a Difference) it is about never where the missing face was: the closed copy can enclose
            /// almost nothing, and the cut would remove almost nothing (#1211). Where that fill crosses the input (an open sheet whose
            /// surface crosses the fill of its boundary loop, eg a non-planar or wavy sheet), the closed copy self-intersects: the
            /// pipeline checks every MeshAutoRepair copy exactly for self-intersections and fails
            /// with Status OpenInput if the copy has some and the input as given has none (an input that self-intersects already
            /// is used as before; the check runs only for repaired inputs). That also refuses a flat sheet, whose fill lies on it
            /// (coincident faces count). A sheet whose fill neither crosses nor touches it (eg a U-shaped sheet, whose fill closes
            /// its opening) still gives a closed copy that encloses the wrong solid, with Status Success. Use it only for
            /// inputs known to be solids with small holes. MeshAutoRepair orients every component outward; the pipeline turns the walls of
            /// hollow spaces back as the input as given has them, and counts those of which too little is left to say what they were (SolidBooleanInputRepair.UnclearHollowSpaces). Each copy is compared with the input
            /// by sample points: one that clearly lost or added more than RepairOnRefusalMaxResultError of the solid is used only if no wider weld gives a better one. The result is compared so with the inputs as given: OpenInput where it is clearly wrong (#3414)
            /// </summary>
            AutoRepair = 1,
            /// <summary>
            /// MeshAutoRepair, and if the copy is still not closed, or lost a part of the solid and the run with it fails, MeshRobustRepair of the input (it may solidify or wrap: the geometry
            /// can change). A MeshRobustRepair result is used only if its Apply() is true: a refused one (false, eg an unclean solidify or wrap such as self-intersections, ThinShellWrap, a lost part,
            /// NestingAmbiguous, ScaleDisparity (a clean mesh flagged only by the degenerate-area diagnostic, components far apart compared with their size); the mesh may be closed but is not a clean repair of the input) is not used and the run fails with Status OpenInput,
            /// Error naming the ResultReason. A MeshAutoRepair copy that self-intersects where the input does not is refused as with AutoRepair
            /// (Status OpenInput), without falling back to MeshRobustRepair
            /// </summary>
            AutoRepairThenRobust = 2,
            /// <summary>
            /// Thicken open inputs into closed mitered solids of thickness 2 * halfThickness using <see cref="MeshMiteredOffset"/>
            /// (<see cref="MeshMiteredOffset.OffsetModes.DoubleSided"/>, Cao et al. SIGGRAPH 2026) instead of hole-filling or alpha wrapping.
            /// Designed for intentionally open CAD / sheet-metal shells in Union, Intersection, or Difference where planar faces and
            /// sharp creases should stay crisp with low triangle count. Closed inputs, closed parts of an open input and inputs with explicit role
            /// <see cref="ExactMeshBoolean.InputRole.Sheet"/> are left untouched; one that is closed once its flipped triangles agree counts as closed (Orientation decides about it).
            /// Where the thickened surface encloses a hollow space, the input may be meant as a solid: RepairVolumeNotConfirmed.
            /// Note: <see cref="MinThickness"/> evaluates unthickened inputs before repair (open sheets have thickness 0), and
            /// <see cref="VerificationModes.NoInventedSurface"/> compares against the original unthickened inputs (so offset faces count as invented surface).
            /// </summary>
            ThickenOpenSheet = 3
        }

        /// <summary> when the reduction collapses the edges of a contact line together with their twin edges (PairContactsMode) </summary>
        public enum PairContactsModes
        {
            /// <summary> never (unless PairContacts is true) </summary>
            Off = 0,
            /// <summary> always: the same as PairContacts = true </summary>
            On = 1,
            /// <summary>
            /// reduce as with Off. Only if that result keeps contacts (ContactsResult &gt; 0) and is not clean, reduce the boolean result a
            /// second time with pairing and keep the paired result if its NotCleanReason is the same or empty and it has fewer
            /// triangles (or as many and fewer contacts). A result that is clean, or whose boolean result has no contacts, is bit for bit the one of Off
            /// </summary>
            Auto = 2
        }

        /// <summary> result code of Compute() </summary>
        public enum PipelineStatus
        {
            /// <summary> Result and Report are set </summary>
            Success = 0,
            /// <summary> no input, a null input, non-finite coordinates, or more than one reduction criterion (see Error) </summary>
            InvalidInput = 1,
            /// <summary> an input is not closed and InputRepair is Refuse, or no allowed repair closed it, or MeshAutoRepair closed it into a self-intersecting mesh (see Error and InputRepairModes.AutoRepair) </summary>
            OpenInput = 2,
            /// <summary> the boolean failed (BooleanStatus and Error), eg RoundingNotClean or BudgetExceeded; Result is null </summary>
            BooleanFailed = 3,
            /// <summary> Cancellation was cancelled; Result is null </summary>
            Cancelled = 4,
            /// <summary> Compute() was not called yet </summary>
            NotComputed = 5,
            /// <summary> an input is thinner than MinThickness and ThinInputs is Refuse (Report.ThinInputs lists them); Result is null </summary>
            ThinInput = 6,
            /// <summary>
            /// an input is closed only after flipping some of its triangles and Orientation is Refuse (see
            /// ExactMeshBoolean.OrientationModes and Error); Result is null
            /// </summary>
            InconsistentOrientation = 7,
            /// <summary>
            /// a closed input is inside-out (the winding number in front of a component of it is negative: its solid is
            /// empty or reversed) and AllowInsideOutInputs is false (Report.InsideOutCells counts the components); Result is null
            /// </summary>
            InsideOutInput = 8,
            /// <summary>
            /// Verification refused the result (NoInventedSurface, RoundingVolume, ExactQuantities, TopologyPreservation, or InputIntentGuard);
            /// Result is null, Error names the check(s), measured values and limits, and Report keeps the run (the route with its Verification step and measurements)
            /// </summary>
            VerificationFailed = 9,
            /// <summary> an input has solid parts stored with both sides of every triangle and DoubledPartsMode is Refuse (Report.DoubledInputs lists them); Result is null </summary>
            DoubledInput = 10
        }

        /// <summary> the checks of a finished result that Verification switches on (opt-in; combine with |) </summary>
        [Flags]
        public enum VerificationModes
        {
            /// <summary> no check: nothing is built or measured, and the run is the one without the option, bit for bit (default) </summary>
            None = 0,
            /// <summary>
            /// the boolean result lies on the surfaces of the inputs as the caller passed them, up to what the pipeline itself may move a point by. A
            /// Boolean only keeps pieces of the inputs' surfaces, so surface that lies on none of them was made up: the hole fill of an input repair that
            /// closed an open tool, a wrap of MeshRobustRepair, or a defect. Measured by sampling (see Verification); the share of the result's area
            /// that is invented is limited by MaxInventedSurfaceShare
            /// </summary>
            NoInventedSurface = 1,
            /// <summary>
            /// the volume that the rounding repair moved (Report.RoundingVolumeBefore, RoundingVolumeAfter) stays within MaxRoundingVolumeChange of the
            /// volume before it, unless the change is below a floor for slivers (see Verification)
            /// </summary>
            RoundingVolume = 2,
            /// <summary>
            /// computes certified double interval enclosures [Report.ExactVolumeMin, ExactVolumeMax] and [ExactAreaMin, ExactAreaMax]
            /// directly from the exact unrounded surface E_s (before rounding and before reduction), and checks the per-component shifted
            /// post-rounding volume against that interval plus MaxRoundingVolumeChange (immune to UTM / distant-component cancellation)
            /// </summary>
            ExactQuantities = 4,
            /// <summary>
            /// compares connected-component counts, Euler characteristics (V - E + F), closedness, and per-component ExactPredicates.VolumeSign
            /// between the pre-rounding assembled mesh E_s (exact topology, double-rounded coordinates for VolumeSign), the post-rounding result
            /// (accounting for documented RoundingRemoved drops), and the post-reduction result (accounting for MinThickness removed shells).
            /// Reports topological invariants honestly; does not claim ambient isotopy below the rounding bound
            /// </summary>
            TopologyPreservation = 8,
            /// <summary>
            /// fails closed (VerificationFailed) when any closed input has winding number outside {0, 1} (Report.InputsWithWindingOutsideZeroOne,
            /// eg an outward-pointing cavity wall or self-overlapping input) or when a non-empty exact result becomes EmptyAfterRounding
            /// </summary>
            InputIntentGuard = 16,
            /// <summary> convenience preset combining NoInventedSurface, RoundingVolume, ExactQuantities, and TopologyPreservation </summary>
            Standard = NoInventedSurface | RoundingVolume | ExactQuantities | TopologyPreservation
        }

        /// <summary>
        /// false (default): an input that is closed and consistently oriented but inside-out (eg a cube whose faces all point
        /// inward, an empty solid for the boolean) fails the run with Status InsideOutInput instead of being taken as an empty
        /// solid silently. true: such an input is used as it is (Report.InsideOutCells still counts it). Orientation = ByNesting
        /// derives the solid the surface encloses instead for an input that is embedded (no self-intersections); a closed input
        /// that self-intersects keeps its given orientation under ByNesting (see ExactMeshBoolean.OrientationModes), so a part of it
        /// that is inside-out stays so and is refused again: the Error then names the self-intersections, and a closed copy that
        /// the input repair produced (Report.RepairedInputs).
        /// One exception (owner 2026-11-25, #1555): with AllowInsideOutInputs false and Orientation not ByNesting, a closed component
        /// of a closed input (closed and consistently oriented by its edges) whose exact volume is negative, whose thickness 2 |Volume| / Area is below the
        /// bound (1e-5, the default ExactMeshBoolean.RoundingMaxDisplacement, times the extent of the component itself (SolidBooleanDroppedComponent.Extent):
        /// two nearly coincident sheets, thin by their own extent; fixed, ConfigureBoolean does not change it; #1567) and that lies outside the rest of its input
        /// at a vertex (exact winding number; a cavity, every vertex inside, stays, a thin one too) is
        /// dropped from a copy of the input before the boolean and listed in Report.DroppedInsideOutComponents: two nearly
        /// coincident sheets of the wrong orientation, a residue that the rounding cannot resolve; the run is not refused for it.
        /// The same for a residue that is stored several times, or as loose triangles (joined by the positions of its corners). Never all of an input: an input that is nothing but such components is used as it is. The bound does not depend on the
        /// other inputs or on the other components of the input (until #1567 it was relative to the largest component of all closed
        /// inputs, so a real 10 x 10 x 0.01 plate of one input could be dropped next to a large other input): a flipped part that is
        /// not a sheet-like residue by its own size is refused (InsideOutInput) whatever the inputs around it. Check
        /// Report.DroppedInsideOutComponents (Status and Report.Clean do not show a drop)
        /// </summary>
        public bool AllowInsideOutInputs = false;

        /// <summary>
        /// what the boolean does with an input whose triangles are inconsistently oriented (ExactMeshBoolean.Orientation; set
        /// before ConfigureBoolean runs). Default Refuse: Status InconsistentOrientation
        /// </summary>
        public ExactMeshBoolean.OrientationModes Orientation = ExactMeshBoolean.OrientationModes.Refuse;

        /// <summary> what happens to an input thinner than MinThickness (Report.ThinInputs) </summary>
        public enum ThinInputModes
        {
            /// <summary> it is listed in the report and used as it is (default) </summary>
            Keep = 0,
            /// <summary>
            /// it counts as an empty solid: left out of a union and as a tool of a difference; the result is empty if it is the
            /// first operand of a difference, any operand of an intersection, or if every input of a union is thin
            /// </summary>
            TreatAsEmpty = 1,
            /// <summary> Compute() fails with Status ThinInput </summary>
            Refuse = 2
        }

        /// <summary> the input meshes (not modified) </summary>
        public List<DMesh3> Inputs;
        /// <summary> Difference is the first input minus all others, see ExactMeshBoolean.Operations </summary>
        public ExactMeshBoolean.Operations Operation;

        /// <summary> what to do with an input that is not closed (default Refuse: Status OpenInput; see InputRepairModes.AutoRepair before choosing a repair) </summary>
        public InputRepairModes InputRepair = InputRepairModes.Refuse;
        /// <summary>
        /// Half-thickness (offset distance on each side; total wall thickness 2 * OpenSheetHalfThickness) used when
        /// <see cref="InputRepair"/> is <see cref="InputRepairModes.ThickenOpenSheet"/>. Must be finite and &gt;= 0.
        /// When 0 (default), <see cref="RelativeOpenSheetHalfThickness"/> times the open input's bounding-box diagonal is used.
        /// </summary>
        public double OpenSheetHalfThickness = 0;
        /// <summary>
        /// Half-thickness as a fraction of the open input's bounding-box diagonal when <see cref="InputRepair"/> is
        /// <see cref="InputRepairModes.ThickenOpenSheet"/> and <see cref="OpenSheetHalfThickness"/> == 0 (default 0.01, i.e., 2% wall thickness; must be finite and &gt; 0).
        /// </summary>
        public double RelativeOpenSheetHalfThickness = 0.01;
        /// <summary> Miter limit forwarded to <see cref="MeshMiteredOffset.MiterLimit"/> when <see cref="InputRepair"/> is <see cref="InputRepairModes.ThickenOpenSheet"/> (default 4.0; must be finite and in [1, 1e4]). </summary>
        public double OpenSheetMiterLimit = 4.0;
        /// <summary>
        /// the role of each input (entry i for Inputs[i]; null or a shorter list: the others are Solid). An input with the role Sheet
        /// (<see cref="ExactMeshBoolean.InputRole.Sheet"/>) is an open, oriented cutting surface, the tool of a Difference: it is handed to the boolean
        /// as given (never repaired, reoriented, or counted as an open input), the boolean cuts the first input along it exactly, and refuses
        /// (BooleanStatus SheetRefused, SheetReason) where the sheet does not define the sides; see <see cref="ExactMeshBoolean.SheetRefusal"/>.
        /// A sheet in a Union or Intersection, or as the first input, is refused. InputGrid still snaps its coordinates.
        /// An entry here is a statement and is used as it is. An open input of a Difference without an entry (not the first) is tried as a sheet
        /// and, if the sheet role refuses, first tried once more on the data grid when the refusal is RimInsideWorkpiece (AutomaticSteps), then used as a solid
        /// (see Compute and Report.Route); the entry Solid switches that off for an input.
        /// </summary>
        public List<ExactMeshBoolean.InputRole> InputRoles;
        /// <summary> the side of the sheets that a part of the first input is on that no sheet touches (see <see cref="ExactMeshBoolean.SheetUncutSide"/>; default Refuse) </summary>
        public ExactMeshBoolean.SheetUncutSides UncutSide = ExactMeshBoolean.SheetUncutSides.Refuse;
        /// <summary>
        /// the reason of a refused sheet (BooleanStatus SheetRefused), else None; the witness is in Error. A sheet that the route tried and that
        /// refused is not the run's result: its reason is in the Fallback step (or, with AutomaticSteps, the Grid step: its SheetReason field and Reason text) of Report.Route
        /// </summary>
        public ExactMeshBoolean.SheetRefusal SheetReason = ExactMeshBoolean.SheetRefusal.None;
        /// <summary>
        /// Default 0 (off: the inputs are used as given, and the result is the one without this option, bit for bit). Otherwise a
        /// power of two (eg 2^-20, about 1e-6 in metres): every coordinate of every input is moved to the nearest multiple of it,
        /// on copies, before the input check (ties to even). With a power of two the snap is exact, so the snapped
        /// inputs are the grid points themselves at any distance from the origin, and scaling the inputs and the grid by
        /// 2^k scales the result, bit for bit. What it is for: faceted CAD solids whose shared faces are nearly but not exactly
        /// coincident (the vertices of the two sides differ by noise far below the model's tolerance, eg 1e-8 at coordinates
        /// of 1e6). The exact boolean resolves such noise faithfully into slivers below the double grid of the coordinates,
        /// and far from the origin their rounding can be beyond repair within the strict bound (Status BooleanFailed,
        /// BooleanStatus RoundingNotClean); on the grid, vertices of the two sides that lie within it of each other become one
        /// point, and faces through the same grid points coincide exactly, which the exact boolean handles without slivers.
        /// Vertices move by at most half the grid per coordinate (Report.InputSnappedVertices counts those that moved; a
        /// multiple that would overflow is replaced by its neighbour towards zero); a feature thinner than the grid that collapses
        /// makes faces touch, which leads to the run without the snap (below). The input check and the repair see the snapped copies; a repaired input is not snapped again (a hole fill
        /// can add vertices off the grid). The limit: a face that is not parallel to a coordinate plane does not stay a plane
        /// (each vertex moves on its own), so in a rotated frame the snap of a Boolean result fed into the next step can fold
        /// its thin triangles. Where the snapped copy of an input has a triangle pair that intersects or touches and does not in
        /// the input as given, the run uses all inputs as given, unsnapped (Report.InputsUsedUnsnapped, #1805); for a chain, snap
        /// the original parts once. A triangle that is not degenerate in the input and is in its snapped copy counts as a fold too. The check is a scan
        /// of the triangles with a moved vertex and one exact self-intersection test per input, of the pairs with a moved vertex; it stops at the first
        /// new pair and polls Cancellation. The snap of an extended sheet's strip (SheetExtension) has no
        /// such check. Not a power of two, negative or not finite: InvalidInput
        /// </summary>
        public double InputGrid = 0;
        /// <summary>
        /// The automatic steps of a run (AutomaticSteps); combine with |. The default is GridBeforeFallback | GridAfterRoundingNotClean; Grid, which
        /// includes both and also answers a stated sheet, is opt-in
        /// </summary>
        [Flags]
        public enum AutomaticStepModes
        {
            /// <summary> no automatic step on a grid (the repair of refused inputs has a switch of its own, RepairOnRefusal) </summary>
            None = 0,
            /// <summary>
            /// everything: a run that fails with RoundingNotClean or the sheet refusal RimInsideWorkpiece (of a sheet that the pipeline routed or
            /// that the caller stated) is done once more on a grid taken from the data. It includes GridBeforeFallback and GridAfterRoundingNotClean
            /// and adds the retry of a stated sheet
            /// </summary>
            Grid = 1,
            /// <summary>
            /// only the sheet route: an open tool of a Difference that the pipeline routes to the sheet role by itself (no entry in InputRoles) and
            /// that the sheet role refuses with RimInsideWorkpiece is done once more on the grid taken from the data, before the Fallback to solids
            /// (one extra boolean at most, none on a success). Other refusals, and a sheet that the caller stated, are not retried by this value; Grid
            /// retries a stated sheet. The snap closes any gap or skin up to about one cell between a rim and a face (see AutomaticSteps)
            /// </summary>
            GridBeforeFallback = 2,
            /// <summary>
            /// a run that fails with RoundingNotClean is done once more on the grid taken from the data (one extra boolean on the snapped inputs, none
            /// on a success). A sheet refusal is not retried by this value, so a sheet that the caller stated behaves as without the step. The result
            /// of a retry is the boolean of the SNAPPED inputs (within one cell of the given ones), see AutomaticSteps
            /// </summary>
            GridAfterRoundingNotClean = 4
        }
        /// <summary>
        /// Default GridBeforeFallback | GridAfterRoundingNotClean (owner 2026-11-24: the runs that the first default still refused with RoundingNotClean
        /// succeeded with the grid retry on private inputs, nearly all with the right volume). A default Success can therefore come with Report.Clean == false and
        /// Report.OnlyContacts == true (a solid whose parts touch): a caller who needs a clean solid checks Report.Clean, not only Status. GridBeforeFallback: an open tool of a Difference that the pipeline routed to the sheet role by itself (no entry in InputRoles) and that
        /// the sheet role refuses with RimInsideWorkpiece (a rim meant to lie in a face of the first input that sits a little inside it) is done once more
        /// on the grid of the data before the Fallback (LIMIT: it helps where the rim lies in a face parallel to a coordinate plane, or where every rim
        /// vertex coincides with a vertex of the workpiece, which the snap makes identical in any orientation; a rim vertex in the interior of a slanted
        /// face or on an edge of the workpiece that is not a vertex keeps its refusal, because the snap rounds each coordinate on its own), whatever InputRepair is; Report.Route shows SheetRole, Grid, SheetRole on success. A run
        /// without such a refusal is the run without this option, bit for bit; a refused sheet costs one more boolean at most. None: no automatic
        /// step (a refused sheet goes to the Fallback at once). GridAfterRoundingNotClean: a run that ends with the boolean's RoundingNotClean (any
        /// route, also after the fallback) is done once more on the grid, one extra boolean on the snapped inputs, and nothing on a run that does not fail
        /// that way. Grid includes both and also answers a sheet stated in InputRoles; it is not in the default, so that a caller who states roles keeps
        /// the refusal of a stated sheet as before. A RESULT OF THE RETRY IS THE BOOLEAN OF THE SNAPPED INPUTS: it can differ from the exact one by
        /// up to about one cell of the data (see CAPTURE DISTANCE), the route says so (Grid step: cell, vertices moved, size change), Report.RoundingVolumeBefore
        /// and RoundingVolumeAfter are those of the run that is the result, and the result can be reported as only contacts (Report.OnlyContacts).
        /// AutomaticSteps = None gives the exact run and its refusal; GridBeforeFallback keeps the sheet retry alone.
        /// The retry snaps all inputs as InputGrid does. The cell is a power of two, 2^12 times the rounding unit (ulp) of the largest absolute
        /// coordinate of the vertices that triangles use (about 4.5e-13 of that coordinate; 3.8e-6 at 5.7e6, 7.6e-6 at 1.2e7), so it scales with the
        /// inputs, and a vertex moves by at most half a cell per coordinate. CAPTURE DISTANCE: the faces of the first input move too, so a rim,
        /// gap or skin of up to about one cell between a tool and a face is closed. That is meant for a rim a few ulps inside a face, and it can
        /// change the topology of a result where the gap was by design: a tool that stops one micro-unit short of a face, far from the origin, then
        /// cuts through it, and an open bucket that leaves a thin skin under the top face gives an open pocket instead of an enclosed cavity (which
        /// the repair of the open tool would give). Features thinner than the cell can collapse, as with InputGrid. Set AutomaticSteps = None to
        /// switch the step off. The step is not run where the cell is more than 1/64 of the size of any input (thickness 2V/A of a closed
        /// input, width 2A/L of an open one, L the length of its boundary edges; the step says which input and the first failure is the result), and a
        /// retry with an empty result of a first input that is not empty is rejected the same way. These guards apply to the opt-in Grid retries too. It runs once, never on a success, and not when InputGrid is set (the caller's
        /// grid is used as stated). Its result is checked like any other. Report.Route gets a step "Grid" with the failure it answers, the cell,
        /// the number of vertices the snap moved and the largest relative change of an input's size (volume of a closed input, area of an open one);
        /// SheetReason is the refusal the step answers. If the retry fails too, the first failure is the
        /// result and the step says so; inputs that are on the cell already are not run again (the step says that). A snap makes coordinates
        /// equal: it cures contacts on axis-parallel faces and vertices meant to coincide, not a rim a little inside a slanted face.
        /// ConfigureBoolean runs once more for the retry (three times, not twice, for a refused rim that the grid does not cure). A value with
        /// other bits than those of AutomaticStepModes: InvalidInput
        /// </summary>
        public AutomaticStepModes AutomaticSteps = AutomaticStepModes.GridBeforeFallback | AutomaticStepModes.GridAfterRoundingNotClean;

        /// <summary> which sheets SheetExtension continues up to the workpiece's surface when the sheet role refuses them with RimInsideWorkpiece </summary>
        public enum SheetExtensionModes
        {
            /// <summary> no extension: the run is the run without this option, bit for bit (the default) </summary>
            Off = 0,
            /// <summary> only a sheet the caller stated in InputRoles (the caller's word that the tool is a cutting surface) </summary>
            StatedSheets = 1,
            /// <summary>
            /// also an open tool that the pipeline routed to the sheet role by itself (no entry in InputRoles). Such a tool may be a closed body that lost a face near
            /// the surface, which shape cannot tell from a sheet, and it is then continued and cut as an open surface, with Success, instead of being repaired by InputRepair
            /// (eg a box tool [3,7]^2 x [2,9.95] without its lid in the cube [0,10]^3: AutoRepair without the option gives a closed cavity of volume 872.8; with this mode the
            /// walls are continued to the surface and the cut is an open pocket of volume 872.0, a clean Solid, and nothing in Status or ResultKind says so). The only signals are
            /// Report.SheetExtensions: Stated == false and AddedArea. Use StatedSheets where a tool may be such a body
            /// </summary>
            AlsoAutoRoutedTools = 2
        }

        /// <summary>
        /// Experimental, as <see cref="MeshSheetExtension"/>. Default Off (nothing changes, nothing extra is computed: bit for bit the run without this option). A sheet meant as a through cut can end a
        /// little short of the workpiece's surface (by about 0.1 % to 1 % of its size): the sheet role then refuses it with RimInsideWorkpiece. With
        /// StatedSheets (or AlsoAutoRoutedTools) the pipeline continues the rim of the refused sheet straight up to the first input's surface with
        /// <see cref="MeshSheetExtension"/> (limit: 5 % of the sheet's bounding box diagonal, the helper's default; its refusals are respected, among them a strip
        /// that meets another tool, CutNotClean and GapBelowResolution) and cuts again. The order of a run: the direct sheet cut, the grid retry
        /// (AutomaticSteps; it answers a rim that is meant to lie in a face, exactly and without a convention), then the extension, then the fallback
        /// to solids. The extension works on the inputs as given (not the snapped copies of the grid retry; with InputGrid the extended sheet is snapped like
        /// the other inputs, which can spoil the strip, and the cut is then refused as before). The sheet role names one refused sheet at a time: that sheet is
        /// continued and the cut tried again, each sheet at most once per Compute (n sheets: at most n + 1 cuts). MinThickness and ThinInputs measure the inputs as given,
        /// before the strip is added; UncutSide is passed through. If the helper refuses, or the run with the extended sheet fails, the run goes on exactly as without
        /// the option (the fallback to solids runs); the helper's reason is in the route step "SheetExtension" and in Report.SheetExtensions. A result with an
        /// extended sheet is a cut along a surface that the caller did not give: Report.SheetExtensions says where, how deep and how much area the strip adds inside the
        /// workpiece, and NoInventedSurface counts the extended sheet as a reference surface (the strip is not invented surface of a repair). The outcome near the depth limit
        /// can depend on the frame (the limit is a share of the sheet's bounding box diagonal, which a rotation changes by up to a factor of sqrt(3)): a rim between
        /// about 3 % and 9 % of the diagonal can be continued in one orientation of the inputs and refused in another; scalings by powers of two give the same result bit for bit.
        /// A run with an extended sheet that fails (the boolean refuses it, RoundingNotClean: no grid retry on extended inputs) is dropped and the run goes on as without the option; a
        /// result that the Verification then refuses stays that refusal (no fallback). Only Difference. Not a defined value: InvalidInput
        /// </summary>
        public SheetExtensionModes SheetExtension = SheetExtensionModes.Off;

        /// <summary>
        /// controls whether a multi-input Union runs as a single exact arrangement (Off) or as a Morton-ordered batched
        /// union tree (Auto / ForceBatched) to avoid dense n-ary classification blow-up
        /// </summary>
        public enum BatchUnionModes
        {
            /// <summary> single-pass ExactMeshBoolean (default; bit-identical to runs without this option) </summary>
            Off = 0,
            /// <summary>
            /// stays single-pass unless Operation is Union, all active inputs are closed, TrackFaceProvenance is false,
            /// active input count is at least 24, and the mean Sphere ∧ PCA-OBB overlap degree is at least 11.0;
            /// otherwise runs Morton-ordered batches of 16 followed by a balanced binary merge tree
            /// </summary>
            Auto = 1,
            /// <summary>
            /// always runs the Morton-ordered batched union tree when Operation is Union, all active inputs are closed,
            /// TrackFaceProvenance is false, and there are at least 3 active inputs
            /// </summary>
            ForceBatched = 2
        }

        /// <summary>
        /// Default Off (nothing changes, bit for bit the run without this option). For dense multi-input Unions,
        /// Auto uses a power-of-two-normalized bounding-sphere and PCA-OBB (ContOrientedBox3 + 15-axis SAT) overlap
        /// degree predictor to keep sparse/chain/lattice/diagonal-rod inputs on the exact single-pass path and route
        /// dense packings (N &gt;= 24 and mean degree &gt;= 11.0) to Morton-ordered batches of 16 followed by a balanced
        /// binary merge tree. Batched unions perform multi-pass double rounding between tree levels, so the output
        /// triangulation and triangle count can differ from a single-pass union (while preserving volume and cleanliness;
        /// Report.Route records a "BatchUnion" step with mode, batch size, and mean degree). With PreserveTriangleGroups the
        /// batches keep the input order instead of the Morton order, so that a coplanar overlap takes the group of the lowest input. Under Verification,
        /// NoInventedSurface checks the final mesh against all caller inputs using the summed per-level rounding bound,
        /// RoundingVolume aggregates the net signed rounding volume delta across all levels, and ExactQuantities /
        /// TopologyPreservation check every leaf and merge op against its own exact unrounded surface (failing with
        /// VerificationFailed on any mismatch at any level; Report.Exact* and Report.Rounded* record the root merge).
        /// Report.ThinComponentsKept sums kept thin components per level across all leaves and merges (a thin component
        /// kept across more than one level is counted per level). ConfigureBoolean runs on every leaf and merge
        /// ExactMeshBoolean (global settings apply to every node; per-input arrays such as GroupOffsets / Roles are
        /// managed by the pipeline per leaf/merge). Power-of-two scalings of all inputs take
        /// the exact same route and produce bit-identical results. Ignored for non-Union operations, open inputs,
        /// non-Solid InputRoles, or when TrackFaceProvenance is true (which requires a single arrangement over the
        /// caller's inputs). Not a defined value: InvalidInput
        /// </summary>
        public BatchUnionModes BatchUnion = BatchUnionModes.Off;
        /// <summary>
        /// Default 0 (off). Otherwise a length: every solid of the boolean result (an outer shell with the cavities inside it)
        /// whose thickness 2 Volume / Area is below it is removed before the reduction and listed in Report.RemovedThinSolids.
        /// For a flat slab or wall the measure is its thickness; compact solids measure less than their size (a cube of edge
        /// a: a / 3), so a value is chosen for sheets, eg the model tolerance of a CAD system (1e-3 in metres). What it is for:
        /// solids that are in practice surfaces, two nearly coincident sheets some 1e-5 to 1e-3 apart (eg left by a previous
        /// boolean of coincident faces); the exact boolean keeps them, correctly, and a caller that treats them as
        /// artifacts removes them here. A whole solid is removed or kept, so the result stays closed; if nothing is left the
        /// result is empty (Status Success, Report.NotCleanReason "empty"). The cavities are assigned to the smallest outer
        /// shell around them by its winding number at a point of the cavity. Negative or not finite: InvalidInput
        /// </summary>
        public double MinThickness = 0;
        /// <summary>
        /// With MinThickness: every input is measured by 2 |Volume| / Area (the volume relative to the centre of its bounding
        /// box) before the boolean, and an input below MinThickness is listed in Report.ThinInputs and handled as this says
        /// (default Keep: only listed). For a closed input the measure is that of the solids (all of them together); for an
        /// open one it is an estimate (the volume through a hole is not defined), good where the hole has little area, eg a
        /// sheet or a wedge whose top and bottom meet in a flap of zero thickness, the typical faceting of a layer that is in
        /// practice a surface. Invalid values: InvalidInput
        /// </summary>
        public ThinInputModes ThinInputs = ThinInputModes.Keep;
        /// <summary>
        /// Default None (nothing is built or measured; the run is the one without this option, bit for bit). The checks of VerificationModes run on
        /// the run that is the result (after a Grid retry or the fallback) and fill the Report (InventedSurfaceShare, InventedSurfaceMaxDistance,
        /// InventedSurfaceTolerance, RoundingVolumeChange) also when they pass; a Route step "Verification" says which checks ran and their numbers. A
        /// result that exceeds a limit is refused: Status VerificationFailed, Result null. Bits other than those of VerificationModes: InvalidInput.
        /// NoInventedSurface: every triangle of the boolean's result (after MinThickness, before the reduction: the reduction is guarded by MaxDeviation
        /// and is no repair that adds surface) is sampled at its three vertices, its centroid and its three edge midpoints; it counts as invented when
        /// a sample is farther than InventedSurfaceTolerance from every input as the caller passed it (before the input repair, the grid snap and any
        /// reorientation; sheets and open inputs too). InventedSurfaceShare is the area of the invented triangles over the area of the result. The
        /// tolerance is 3 times (the bound the rounding repair applied, MeshRoundingRepair.MaxLength, or 256 ulp of the largest coordinate of the result and
        /// the inputs if that is more, plus the diagonal of the grid cell if a grid step or InputGrid snapped the inputs); it scales with the inputs.
        /// It costs one AABB tree per input and, per result triangle, seven nearest-triangle queries. It is a sampled check, not a proof: it misses an
        /// invented region whose samples all lie within the tolerance of some input surface (the spacing of the samples is the size of a triangle of
        /// the result, so a point inside a triangle can be farther than the tolerance while all of its samples pass; the share counts whole triangles; or
        /// a region that coincides with another input's surface). A correct result is not flagged: every point of it lies on an input surface up to the moves of the
        /// grid snap and the rounding, which the tolerance covers. A repair that closes a hole of a solid adds surface by design: its share is measured
        /// too. RoundingVolume: dV = |RoundingVolumeAfter - RoundingVolumeBefore| fails when it exceeds both MaxRoundingVolumeChange times
        /// |RoundingVolumeBefore| and a floor: RoundingVolumeFloorShare of the smallest |volume| of the closed inputs as passed (without a closed input,
        /// RoundingVolumeFloorDiagonal of the cubed diagonal of the inputs), a loss that is immaterial against the inputs. The change of a PART that is thinner
        /// than its own rounding length before and after the repair (RoundingVolumeThinChangeOf: 2 |volume| / area at most MaxDisplacement times the diagonal
        /// of the part, or 256 ulp) is taken out of dV first, each part by its own change: a rounding that moves every vertex by at most that length changes
        /// the volume of a component of area A by at most length * A, so a slab thinner than the length may lose or gain all of its volume legitimately (the
        /// repair removes such a component), which a purely relative rule would refuse. The parts that are thicker are judged by their own change alone, so a
        /// thin part never hides a loss of a thick one. A volume or floor that is not finite fails. Report.RoundingVolumeChange is
        /// dV / |RoundingVolumeBefore| of the whole result (0 when that is 0, or when no rounding repair ran).
        /// ExactQuantities: encloses the exact unrounded surface E_s in certified intervals [ExactVolumeMin, ExactVolumeMax] and
        /// [ExactAreaMin, ExactAreaMax] and checks the per-component shifted post-rounding volume against MaxRoundingVolumeChange and the floor.
        /// TopologyPreservation: verifies connected components, Euler characteristic (V - E + F), closedness, and per-component VolumeSign across
        /// exact E_s, post-rounding (accounting for RoundingRemoved), post-MinThickness (accounting for RemovedThinSolids shells), and post-reduction.
        /// InputIntentGuard: refuses (VerificationFailed) when InputsWithWindingOutsideZeroOne is non-empty or ResultKind would be EmptyAfterRounding.
        /// Standard combines NoInventedSurface | RoundingVolume | ExactQuantities | TopologyPreservation
        /// </summary>
        public VerificationModes Verification = VerificationModes.None;
        /// <summary> NoInventedSurface: the share of the result's area that may be invented (default 0: a tolerance that is a real bound makes the share of a correct result exactly 0, so any invented triangle is evidence); PositiveInfinity measures and reports only. Negative or NaN: InvalidInput </summary>
        public double MaxInventedSurfaceShare = 0;
        /// <summary> RoundingVolume: the relative change of the volume that the rounding may make (default 1e-3); PositiveInfinity measures and reports only. Negative or NaN: InvalidInput </summary>
        public double MaxRoundingVolumeChange = 1e-3;
        // RoundingVolume: the floor of dV as a share of the smallest closed input's |volume|: a change of the volume that is immaterial against the
        // inputs is not refused however large its share of a tiny result (the share of the result is the check's reading, this is its scale). It does NOT
        // cover a sliver result: a sliver thinner than the rounding bound has a volume of up to (bound * area), which is not below a share of the
        // inputs (a thin plate input makes the share small); the thin parts' own change is taken out of dV instead (RoundingVolumeThinChangeOf)
        internal const double RoundingVolumeFloorShare = 1e-6;
        // RoundingVolume: the floor of dV as a share of the cubed diagonal of the inputs when no input is a closed solid with volume
        internal const double RoundingVolumeFloorDiagonal = 1e-9;
        // NoInventedSurface: the safety factor of the tolerance (the tolerance adds the legitimate moves, which are bounds; a rare worst case of a
        // few of them at one point, or a diagonal taken from the box of the result instead of the largest component, stays inside)
        internal const double InventedSurfaceSafety = 3;
        // NoInventedSurface: the ulps of the largest coordinate that rounding the boolean's exact points to doubles may move a point by (the ulp term
        // of the rounding bound, MeshRoundingRepair.UlpFactor)
        internal const double InventedSurfaceUlps = 256;

        /// <summary>
        /// configures the boolean (eg MaxPieces, SafeRounding); runs before AllowOpenMeshes = false, StrictRounding = true, SkipMeshOutput = false, and
        /// (when AllowInsideOutInputs is false) CountInsideOutCells = true are set, which stay. SafeRounding stays configurable. It runs once for
        /// every boolean of a run: again after an input repair, again for the run without the route after a refused sheet, and again for the retry of the Grid
        /// step (AutomaticSteps; a refused rim that the grid does not cure runs the boolean three times: the sheet, the grid, the fallback) (Report.Route)
        /// </summary>
        public Action<ExactMeshBoolean> ConfigureBoolean;
        /// <summary>
        /// When true (default false), forwarded to <see cref="ExactMeshBoolean.PreserveTriangleGroups"/> and group
        /// boundaries are pinned during optional reduction (<see cref="MeshConstraints"/>) so material/CAD face seams
        /// survive both the exact boolean and the reducer (note: Reducer does not combine PairCoincidentVertices with
        /// MeshConstraints, so PairCoincidentVertices is disabled whenever group boundary edges exist).
        /// Bit-identical to the default path when false.
        /// </summary>
        public bool PreserveTriangleGroups = false;
        /// <summary> optional per-input group id offsets forwarded to <see cref="ExactMeshBoolean.GroupOffsets"/> (indexed by Inputs) </summary>
        public int[] GroupOffsets;
        /// <summary>
        /// When true (default false), forwarded to <see cref="ExactMeshBoolean.TrackFaceProvenance"/> and exposed in
        /// <see cref="ResultProvenance"/> (with MeshIndex mapped back to the caller's <see cref="Inputs"/> index).
        /// Triangles originating from an input that required <see cref="SolidBooleanReport.RepairedInputs"/> (which
        /// remeshes its copy) report <see cref="TriangleProvenance.None"/>; left null when reduction runs.
        /// </summary>
        public bool TrackFaceProvenance = false;
        /// <summary>
        /// Per-triangle provenance of Result, indexed by Result triangle id (compacted), or null unless
        /// <see cref="TrackFaceProvenance"/> is true, Compute() succeeded, and no reduction ran.
        /// Triangles from inputs repaired by InputRepair carry <see cref="TriangleProvenance.None"/>, and so do those of the strip
        /// that <see cref="SheetExtension"/> adds. <see cref="TriangleProvenance.Reversed"/> is about the triangle as the caller passed it.
        /// </summary>
        public TriangleProvenance[] ResultProvenance { get; private set; }
        // (tests) runs before the reduction
        internal Action BeforeReduction;
        // (tests) runs before the second reduction of PairContactsMode Auto
        internal Action BeforePairPass;
        /// <summary> cancels the boolean and the reduction; Status Cancelled and no Result </summary>
        public CancellationToken Cancellation;

        /// <summary> reduction criterion: at most this many triangles (0: not used) </summary>
        public int TargetTriangleCount = 0;
        /// <summary> reduction criterion: this fraction of the boolean result's triangles, in (0, 1) (0: not used); at least 4 triangles </summary>
        public double TargetFraction = 0;
        /// <summary> reduction criterion: collapse all edges shorter than this that can be collapsed (0: not used) </summary>
        public double MinEdgeLength = 0;
        /// <summary> reduction criterion: collapse until the Reducer's quadric error (Reducer.ReduceToMaxQuadricError: area-weighted squared distances) would exceed this (0: not used) </summary>
        public double MaxQuadricError = 0;
        /// <summary>
        /// the reduced surface stays within this distance of the boolean result (Reducer.MaxDeviation, certified); 0: no bound
        /// (the quadric error and the checks below still apply)
        /// </summary>
        public double MaxDeviation = 0;
        /// <summary> with MaxDeviation: also every point of the boolean result is within it of the reduced mesh (Reducer.MaxDeviationTwoSided; about 1.4 times the time) </summary>
        public bool MaxDeviationTwoSided = false;
        /// <summary>
        /// every collapse is checked exactly against the other triangles (Reducer.PreventSelfIntersections, 2-3 times the reduction
        /// time). Default true: it is what keeps the reduced result free of self-intersections. Switch it off only for a quick
        /// look: the final check then finds what the reduction broke
        /// </summary>
        public bool PreventSelfIntersections = true;
        /// <summary>
        /// Reducer.MinCollapseTriangleQuality: a collapse is refused if it makes a triangle with 4 sqrt(3) area / (sum of squared edge lengths)
        /// below this. Default 0.02: without it, the reduction of flat faces (boxes, plates) leaves zero-area triangles on
        /// the creases (NotCleanReason "degenerate triangles", measured on a subdivided box at 25 % and 10 %); 0 switches it off (and
        /// the area floor Reducer.MinCollapseTriangleAreaRelative with it)
        /// </summary>
        public double MinTriangleQuality = 0.02;
        /// <summary>
        /// Default false (the result is then the one without this option, bit for bit). Where the solids touch, the boolean result
        /// holds the contact as sheets with duplicated vertices at one position (Report.ContactsBoolean); without this option the
        /// reduction cannot collapse a contact line (about 12 triangles per vertex of it stay, SolidBooleanStopReason.Contacts). With it
        /// the reduction collapses each edge of a contact line together with its twin edge (Reducer.PairCoincidentVertices): both
        /// sheets move to the same new position, so the contact stays exactly coincident (no gap, no crossing), and every collapse is
        /// still checked as before (PreventSelfIntersections with the sheets touching, not intersecting, along the contact;
        /// MaxDeviation; fold-over; MinTriangleQuality). NotCleanReason is unchanged: a result that keeps contacts
        /// (Report.ContactsResult &gt; 0) is still reported as "self-intersections" at them (see SolidBooleanReport.Clean).
        /// Not combined with MaxDeviationTwoSided (InvalidInput).
        /// </summary>
        public bool PairContacts = false;
        /// <summary>
        /// Default Off. PairContacts = true is the same as On. Auto: a second reduction with pairing, only for a result that keeps
        /// contacts and is not clean (see PairContactsModes.Auto, Report.PairPassRan / PairPassKept); costs up to one more reduction
        /// for those results and nothing for the others (a copy of the boolean result is made if it has contacts). With
        /// MaxDeviationTwoSided Auto does nothing (pairing does not support it), On is InvalidInput as PairContacts
        /// </summary>
        public PairContactsModes PairContactsMode = PairContactsModes.Off;
        /// <summary>
        /// Default 0 (off: the result is the one without this option, bit for bit). Otherwise a length: where a solid of the
        /// result touches itself at a vertex (two or more vertices of one solid at one position; a solid is an outer shell with
        /// the cavities inside it, so a cavity that touches its outer shell or another of its cavities counts; eg a difference
        /// whose tools touch each other at an edge or a corner inside the body), every vertex there moves into its own part of
        /// the solid by up to this distance (back into its own fan of triangles, along the area-weighted direction to their
        /// centroids; at most a quarter of its shortest edge; plus the rounding of the new coordinates, a few units in their last
        /// place; a move at or below 16 units in the last place of the largest coordinate of the vertex is skipped), so the solid no longer touches
        /// itself there. Such a result is a valid closed, manifold mesh, but a boundary representation that merges coincident
        /// vertices (a mesh-to-solid conversion of a CAD system) sees a non-manifold vertex there and refuses it. Only contacts at
        /// coincident vertices are found: a vertex that lies on an edge or a face of the same solid without a vertex there is not
        /// (NotCleanReason still reports it). A move is put back if a triangle of the vertex then crosses another triangle beyond
        /// what they share (an exact test; vertices at one position count as one), is degenerate (exact), or turns over (its
        /// normal against the one before, in floating point); putting back repeats until a check finds nothing, so the result
        /// is the state that was checked. A vertex put back stays put back, so a contact can be left although another choice of
        /// moves would separate it (Report.SelfContactsLeft). A contact of another solid at the same position is separated as well (the vertices of this solid move away from it); contacts elsewhere between different solids are not touched. The
        /// volume changes by about the moved distance times the area of the triangles around the moved vertices. The step runs
        /// after the reduction and the pair pass; if a vertex moved, the final check is made again (Report.Clean, NotCleanReason,
        /// ContactsResult, OnlyContacts, ResultKind): a result whose self-contacts are all separated and that is otherwise clean
        /// is a Solid, one with contacts left stays SolidWithContacts (also one whose moves are all put back because the check made again after them was worse than before, eg a triangle shrunk below its tolerance: Report.SelfContactMovesRevertedAsWorse; the result is then the one without the option). Verification does not see the moves (NoInventedSurface measures the boolean result before the reduction, RoundingVolume is that of the rounding); they are bounded by the distance. FinalCheckMilliseconds includes the time of this step.
        /// Report.SelfContactsFound / SelfContactsLeft / SelfContactVerticesMoved / SelfContactMaxMove /
        /// SelfContactVerticesSkipped / SelfContactMovesUndoneCrossing / SelfContactMovesUndoneFlipped say what was done.
        /// Negative or not finite: InvalidInput
        /// </summary>
        public double SeparateSelfContacts = 0;

        /// <summary> the returned solid, or null if Status is not Success </summary>
        public DMesh3 Result;
        /// <summary> the code of the last Compute() </summary>
        public PipelineStatus Status = PipelineStatus.NotComputed;
        /// <summary> the reason of a Status that is not Success </summary>
        public string Error;
        /// <summary> if Status is BooleanFailed: the boolean's status </summary>
        public ExactMeshBoolean.BooleanStatus BooleanStatus = ExactMeshBoolean.BooleanStatus.NotComputed;
        /// <summary> what the last Compute() did (set also when it failed, as far as it got) </summary>
        public SolidBooleanReport Report = new SolidBooleanReport();

        // the Error of ExactMeshBoolean for an open input names AllowOpenMeshes, which this pipeline sets itself and does not expose;
        // its own text names the options it has (InputRoles, InputRepair) (#2651; a constant, like ExactMeshPartition's, #2291)
        const string OpenInputText = "an input mesh is not closed (every edge used equally often in both directions). State what the input is: an open cutting surface used as the tool of a Difference gets the role Sheet (InputRoles); a solid with holes can be repaired (InputRepair = AutoRepair or AutoRepairThenRobust); a repair of a cutting surface cuts nothing";

        public SolidBooleanPipeline(IEnumerable<DMesh3> inputs, ExactMeshBoolean.Operations op)
        {
            Inputs = new List<DMesh3>(inputs ?? new DMesh3[0]);
            Operation = op;
        }

        public SolidBooleanPipeline(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
            : this(new[] { a, b }, op)
        {
        }

        bool fail(PipelineStatus status, string error, Stopwatch total)
        {
            Result = null;
            ResultProvenance = null;
            Sources = null;
            Status = status;
            Error = error;
            Report.TotalMilliseconds = total.ElapsedMilliseconds;
            return false;
        }

        // the open tools of a Difference without a stated role that this run hands to the boolean as sheets (null: none)
        bool[] autoSheet;
        // the sheet role refused such a tool: the reason and the boolean's text (None: it did not, and the text is not read)
        ExactMeshBoolean.SheetRefusal autoRefusal;
        string autoRefusalText;
        // the refused sheet is one that this run routed (the boolean's witness mesh is an auto-routed tool), not one the caller stated
        bool autoRefusalRouted;
        // the sheet that the boolean named when it refused (the pipeline's index of the boolean's SheetWitnessMesh), -1 if it did not refuse a sheet
        int refusedInput;
        // the open tool that the last route tried as a sheet and that is no surface by its own triangles (NotSurface, OrientationInconsistent: they do not depend on the first input), and
        // the boolean's text; -1: none
        int noSurfaceInput;
        string noSurfaceText;
        // SheetExtension: the extended sheets that the current run uses in place of the inputs (by the input's index; null: none), the tries of this Compute and their time
        SortedDictionary<int, DMesh3> extended;
        List<SolidBooleanSheetExtension> sheetExt = new List<SolidBooleanSheetExtension>();
        long sheetExtMs;
        // the sheets whose own rim is inside the workpiece, by input (the probe of ExtendSheet), for this Compute
        Dictionary<int, bool> pendingProbe = new Dictionary<int, bool>();
        // the steps of the run so far (they outlive the report of a refused sheet route)
        List<SolidBooleanRouteStep> route;
        // the first step of the current run in route (the steps before it belong to an earlier run of this Compute)
        int runStart;
        // the grid of the current run: InputGrid, or the cell of the Grid step
        double grid;
        // per-run diagnostic context for typed remediations (reset at every Compute() / Diagnose() / compute())
        int nonFiniteInputIndex;
        int nonFiniteVertexId;
        string invalidOptionTag;
        int invalidInputSlot;
        bool lastRoundingOutsideRange;
        bool lastRoundingScaleNotFinite;
        bool lastRoundingHasDefectAt;
        Vector3d lastRoundingDefectAt;
        int lastRoundingRemainingIntersections;
        int lastRoundingRemainingDegenerate;
        int lastRoundingRemainingFalseContacts, lastRoundingRemainingCrossedContacts;
        List<int> lastInsideOutInputs;
        VerificationModes failedVerificationChecks;
        bool failedIntentEmptyAfterRounding;
        bool lastSheetHasWitnessPoint;
        Vector3d lastSheetWitnessPoint;
        int lastOpenRepairFailedInput;
        List<int> lastAutoSheetDiagInputs;

        void resetRemediationContext()
        {
            nonFiniteInputIndex = -1;
            nonFiniteVertexId = -1;
            invalidOptionTag = "";
            invalidInputSlot = -1;
            lastRoundingOutsideRange = false;
            lastRoundingScaleNotFinite = false;
            lastRoundingHasDefectAt = false;
            lastRoundingDefectAt = Vector3d.Zero;
            lastRoundingRemainingIntersections = 0;
            lastRoundingRemainingDegenerate = 0;
            lastRoundingRemainingFalseContacts = lastRoundingRemainingCrossedContacts = 0;
            lastInsideOutInputs = null;
            failedVerificationChecks = VerificationModes.None;
            failedIntentEmptyAfterRounding = false;
            lastSheetHasWitnessPoint = false;
            lastSheetWitnessPoint = Vector3d.Zero;
            lastOpenRepairFailedInput = lastClosedInput = -1;
            newSurface = false;
            lossyCopy = null;
            lastAutoSheetDiagInputs = null;
        }

        struct RemediationSnapshot
        {
            public bool RoundingOutsideRange, RoundingScaleNotFinite, RoundingHasDefectAt, SheetHasWitnessPoint;
            public Vector3d RoundingDefectAt, SheetWitnessPoint;
            public int RoundingIntersections, RoundingDegenerate, RoundingFalseContacts, RoundingCrossedContacts, RefusedInput;
        }

        RemediationSnapshot captureRemediationContext()
        {
            return new RemediationSnapshot {
                RoundingOutsideRange = lastRoundingOutsideRange,
                RoundingScaleNotFinite = lastRoundingScaleNotFinite,
                RoundingHasDefectAt = lastRoundingHasDefectAt,
                RoundingDefectAt = lastRoundingDefectAt,
                RoundingIntersections = lastRoundingRemainingIntersections,
                RoundingDegenerate = lastRoundingRemainingDegenerate,
                RoundingFalseContacts = lastRoundingRemainingFalseContacts,
                RoundingCrossedContacts = lastRoundingRemainingCrossedContacts,
                SheetHasWitnessPoint = lastSheetHasWitnessPoint,
                SheetWitnessPoint = lastSheetWitnessPoint,
                RefusedInput = refusedInput
            };
        }

        void restoreRemediationContext(RemediationSnapshot s)
        {
            lastRoundingOutsideRange = s.RoundingOutsideRange;
            lastRoundingScaleNotFinite = s.RoundingScaleNotFinite;
            lastRoundingHasDefectAt = s.RoundingHasDefectAt;
            lastRoundingDefectAt = s.RoundingDefectAt;
            lastRoundingRemainingIntersections = s.RoundingIntersections;
            lastRoundingRemainingDegenerate = s.RoundingDegenerate;
            lastRoundingRemainingFalseContacts = s.RoundingFalseContacts;
            lastRoundingRemainingCrossedContacts = s.RoundingCrossedContacts;
            lastSheetHasWitnessPoint = s.SheetHasWitnessPoint;
            lastSheetWitnessPoint = s.SheetWitnessPoint;
            refusedInput = s.RefusedInput;
        }

        void captureRoundingDiagnostics(MeshRoundingRepair r)
        {
            if (r == null)
                return;
            lastRoundingOutsideRange = r.OutsideRange;
            lastRoundingScaleNotFinite = r.ScaleNotFinite;
            lastRoundingRemainingIntersections = r.RemainingIntersections;
            lastRoundingRemainingDegenerate = r.RemainingDegenerate;
            lastRoundingRemainingFalseContacts = r.RemainingFalseContacts;
            lastRoundingRemainingCrossedContacts = r.RemainingCrossedContacts;
            // (a repair that stopped at its effort limit never comes to the search: the run with it would be this one again, bit for bit)
            conflictLeft |= (r.RemainingIntersections > 0 || r.RemainingFalseContacts > 0) && !r.EvaluationLimitReached;
            crossedLeft |= r.crossed_left() > 0;
            lastRoundingHasDefectAt = IsFiniteVec(r.RemainingDefectAt) && (r.RemainingIntersections > 0 || r.RemainingDegenerate > 0 || r.RemainingFalseContacts > 0 || r.crossed_left() > 0);
            lastRoundingDefectAt = lastRoundingHasDefectAt ? r.RemainingDefectAt : Vector3d.Zero;
        }

        void captureSheetWitness(ExactMeshBoolean op)
        {
            if (op == null || op.Status != ExactMeshBoolean.BooleanStatus.SheetRefused)
                return;
            lastSheetHasWitnessPoint = IsFiniteVec(op.SheetWitnessPoint)
                && (op.SheetReason == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece || op.SheetWitnessPoint != Vector3d.Zero);
            lastSheetWitnessPoint = lastSheetHasWitnessPoint ? op.SheetWitnessPoint : Vector3d.Zero;
        }

        void step(string name, int input, string reason, string change, ExactMeshBoolean.SheetRefusal sheetReason = ExactMeshBoolean.SheetRefusal.None)
        {
            route.Add(new SolidBooleanRouteStep { Name = name, Input = input, Reason = reason, Change = change, SheetReason = sheetReason });
        }

        /// <summary>
        /// runs the pipeline; true if Result is set (Status Success). An open input of a Difference that is not the first and has no entry in InputRoles
        /// goes to the sheet role first (unless InputRepair is ThickenOpenSheet; the first input is cut along it exactly, nothing is repaired). If the sheet role refuses with RimInsideWorkpiece, the run is done once more on a
        /// grid taken from the data first (AutomaticSteps, default GridBeforeFallback | GridAfterRoundingNotClean; see there for what the snap can change). If the sheet role refuses
        /// otherwise, or the grid does not help, the run is done again with the inputs as solids, as without this route: InputRepair decides
        /// (Refuse: Status OpenInput, with the sheet's refusal in Error).
        /// Report.Route lists the steps taken and why. A stated role (an entry in InputRoles, Solid or Sheet) is used as stated.
        /// The sheet's orientation is taken as given: the part of the first input behind it is removed, so an open tool whose normals point
        /// inward removes the other part than its repaired, reoriented copy would; state the role Solid for a tool that is a solid with a hole
        /// and may be oriented either way. Only a refusal of the sheet falls back: any other failure of the boolean with the sheet (a budget,
        /// a strict rounding refusal) is the result. With MinThickness a tool without a stated role is measured as before, and one that is
        /// left out as thin is not routed. ConfigureBoolean runs once more for the run after a refused sheet. With AutomaticSteps = Grid a run
        /// that fails with RoundingNotClean or a stated sheet's refusal RimInsideWorkpiece is done once more on a grid taken from the data too (see there).
        /// With SheetExtension (default Off) a sheet that the sheet role still refuses with RimInsideWorkpiece after the grid step is continued up to the first input's
        /// surface (MeshSheetExtension) and the run is done again, before the fallback; Report.SheetExtensions and the route step SheetExtension say what was added.
        /// </summary>
        public bool Compute()
        {
            var total = Stopwatch.StartNew();
            // (kept apart: a retry may run the boolean on copies that stand in for Inputs)
            callerInputs = TrackSources && Inputs != null ? new List<DMesh3>(Inputs) : null;
            Sources = null;
            bool done = computeRoute(total);
            if (done && Verification != VerificationModes.None)
                done = verify(total);
            callerInputs = null;
            if (Result == null)
                Sources = null;
            Report.ResultKind = KindOf(Status, Result, Report, ThinInputs, Operation);
            populateRemediations();
            return done;
        }

        /// <summary>
        /// Fast, non-mutating O(V + T) pre-flight diagnosis (with <see cref="InputGrid"/>: plus the self-intersection check of the
        /// snapped copies, a box-tree self-join) of the configured options and <see cref="Inputs"/> without
        /// running the exact boolean or modifying any input mesh. Populates <see cref="Report"/> (<c>InputDiagnostics</c>,
        /// <c>Remediations</c>, <c>InputTriangles</c>, <c>InputClosed</c>, <c>InputSnappedVertices</c> when <see cref="InputGrid"/> &gt; 0,
        /// <c>DroppedInsideOutComponents</c> when thin inside-out components are dropped, and <c>ThinInputs</c> when <see cref="MinThickness"/> &gt; 0)
        /// and sets <see cref="Status"/> and <see cref="Error"/>. Returns true when no pre-flight refusal is detected
        /// (<see cref="Result"/> remains null because no boolean ran); returns false with structured remediations otherwise.
        /// Note: applies <see cref="InputGrid"/> snapping (on copies) and runs <c>DropThinInsideOut</c> on every closed non-sheet
        /// input (matching <see cref="Compute"/>; when components are dropped, <c>Report.InputDiagnostics[i]</c> holds the post-drop
        /// diagnosis and <c>Report.DroppedInsideOutComponents</c> lists what was removed). Unstated open tools of a <c>Difference</c>
        /// (when <see cref="InputRepair"/> != <c>ThickenOpenSheet</c>) follow <see cref="Compute"/>'s automatic sheet route instead of
        /// failing with <see cref="PipelineStatus.OpenInput"/> and emit an advisory <c>set_input_role_sheet</c> remediation.
        /// Solids stored with both sides of every triangle are diagnosed as <see cref="DoubledPartsMode"/> reads them.
        /// It judges the inputs as given: where it returns false, <see cref="Compute"/> can still answer with repaired copies (<see cref="RepairOnRefusal"/>, on by default).
        /// Does not run <see cref="ExactMeshBoolean"/>'s per-cell winding check or sheet-rim test.
        /// </summary>
        public bool Diagnose()
        {
            return diagnoseRoute();
        }

        bool diagnoseAsRead(List<SolidBooleanDoubledInput> doubled)
        {
            var total = Stopwatch.StartNew();
            Result = null;
            ResultProvenance = null;
            Sources = null;
            Error = null;
            BooleanStatus = ExactMeshBoolean.BooleanStatus.NotComputed;
            SheetReason = ExactMeshBoolean.SheetRefusal.None;
            route = new List<SolidBooleanRouteStep>();
            Report = new SolidBooleanReport { Route = route };
            resetRemediationContext();

            if (!validateOptions(total)) {
                if (Inputs != null) {
                    Report.InputTriangles = new int[Inputs.Count];
                    Report.InputClosed = new bool[Inputs.Count];
                    for (int i = 0; i < Inputs.Count; ++i) {
                        if (Inputs[i] == null) {
                            Report.InputDiagnostics.Add(new SolidBooleanInputDiagnosis { Index = i, IsNull = true, Finite = false });
                        } else {
                            Report.InputTriangles[i] = Inputs[i].TriangleCount;
                            SolidBooleanInputDiagnosis diag = DiagnoseInput(Inputs[i], i);
                            Report.InputClosed[i] = diag.Closed;
                            Report.InputDiagnostics.Add(diag);
                        }
                    }
                }
                Report.ResultKind = SolidBooleanResultKind.None;
                populateRemediations();
                return false;
            }

            var clock = Stopwatch.StartNew();
            int n = Inputs.Count;
            Report.InputTriangles = new int[n];
            Report.InputClosed = new bool[n];

            // 1. Check non-finite upfront before InputGrid snapping (matching Compute() order), then snap copies when InputGrid > 0
            List<DMesh3> given = Inputs;
            if (InputGrid > 0) {
                bool anyNonFinite = false;
                for (int i = 0; i < n; ++i) {
                    if (Cancellation.IsCancellationRequested) {
                        Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                        fail(PipelineStatus.Cancelled, "cancelled", total);
                        Report.ResultKind = SolidBooleanResultKind.None;
                        populateRemediations();
                        return false;
                    }
                    if (FindFirstNonFiniteVertex(Inputs[i]) >= 0) {
                        anyNonFinite = true;
                        break;
                    }
                }
                if (!anyNonFinite) {
                    given = new List<DMesh3>(n);
                    for (int i = 0; i < n; ++i) {
                        if (Cancellation.IsCancellationRequested) {
                            Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                            fail(PipelineStatus.Cancelled, "cancelled", total);
                            Report.ResultKind = SolidBooleanResultKind.None;
                            populateRemediations();
                            return false;
                        }
                        int moved;
                        given.Add(snapInputToGrid(i, out moved));
                        Report.InputSnappedVertices += moved;
                    }
                    given = unsnapIfFolded(given);
                }
            }

            for (int i = 0; i < n; ++i) {
                if (Cancellation.IsCancellationRequested) {
                    Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                    fail(PipelineStatus.Cancelled, "cancelled", total);
                    Report.ResultKind = SolidBooleanResultKind.None;
                    populateRemediations();
                    return false;
                }
                Report.InputTriangles[i] = Inputs[i].TriangleCount;
                SolidBooleanInputDiagnosis diag = DiagnoseInput(given[i], i);
                Report.InputClosed[i] = diag.Closed;
                Report.InputDiagnostics.Add(diag);
            }

            // 1b. Non-finite coordinates always fail upfront as InvalidInput
            for (int i = 0; i < n; ++i) {
                SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                if (!diag.Finite) {
                    nonFiniteInputIndex = i;
                    nonFiniteVertexId = diag.NonFiniteVertexId;
                    Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                    fail(PipelineStatus.InvalidInput, "input " + i + " has a non-finite coordinate at vertex " + diag.NonFiniteVertexId, total);
                    Report.ResultKind = SolidBooleanResultKind.None;
                    populateRemediations();
                    return false;
                }
            }

            // 1c. Parity with Compute()'s DropThinInsideOut: run on every closed non-sheet input so Report.DroppedInsideOutComponents
            // and post-drop Report.InputDiagnostics match Compute() identically (including positive-net-volume inputs with an external sliver).
            if (!AllowInsideOutInputs && Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                bool[] solid = null;
                for (int i = 0; i < n; ++i) {
                    SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                    if (diag.Closed && !statedSheet(i)) {
                        if (solid == null)
                            solid = new bool[n];
                        solid[i] = true;
                    }
                }
                if (solid != null) {
                    List<DMesh3> afterDrop = DropThinInsideOut(given, solid, Report.DroppedInsideOutComponents);
                    for (int i = 0; i < n; ++i) {
                        if (!object.ReferenceEquals(afterDrop[i], given[i])) {
                            // (Report.InputClosed keeps the value before the drop, like Compute(): dropping whole closed components leaves a closed input closed)
                            Report.InputDiagnostics[i] = DiagnoseInput(afterDrop[i], i);
                        }
                    }
                }
            }

            // 2. Thin inputs measurement & refusal / TreatAsEmpty (matches Compute() priority before orientation/open/inside-out)
            bool[] droppedAsThin = null;
            if (MinThickness > 0) {
                if (ThinInputs == ThinInputModes.TreatAsEmpty)
                    droppedAsThin = new bool[n];
                int activeCount = n;
                for (int i = 0; i < n; ++i) {
                    if (statedSheet(i))
                        continue;
                    SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                    double t = diag.VolumeThickness;
                    if (t < MinThickness) {
                        Report.ThinInputs.Add(new SolidBooleanThinInput { Index = i, Volume = diag.SignedVolume, Area = diag.SurfaceArea, Thickness = t, Closed = diag.Closed });
                        if (droppedAsThin != null) {
                            droppedAsThin[i] = true;
                            activeCount--;
                        }
                    }
                }
                if (Report.ThinInputs.Count > 0 && ThinInputs == ThinInputModes.Refuse) {
                    Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                    fail(PipelineStatus.ThinInput, Report.ThinInputs.Count + " input(s) thinner than MinThickness, the first: input " + Report.ThinInputs[0].Index, total);
                    Report.ResultKind = SolidBooleanResultKind.None;
                    populateRemediations();
                    return false;
                }
                if (droppedAsThin != null && Report.ThinInputs.Count > 0
                    && (Operation == ExactMeshBoolean.Operations.Intersection || (Operation == ExactMeshBoolean.Operations.Difference && droppedAsThin[0]) || activeCount == 0)) {
                    Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                    Status = PipelineStatus.Success;
                    Report.ResultKind = SolidBooleanResultKind.None;
                    Report.TotalMilliseconds = total.ElapsedMilliseconds;
                    populateRemediations();
                    return true;
                }
            }

            Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;

            // 3. Inconsistent orientation on closed-ignoring-orientation non-sheet active inputs
            if (Orientation == ExactMeshBoolean.OrientationModes.Refuse) {
                for (int i = 0; i < n; ++i) {
                    if (statedSheet(i) || (droppedAsThin != null && droppedAsThin[i]))
                        continue;
                    SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                    if (diag.HasInconsistentOrientation) {
                        string detail = diag.InconsistentOrientationFlipCount > 0
                            ? diag.InconsistentOrientationFlipCount + " triangle(s) disagree across manifold edges; Orientation = Refuse"
                            : "disagreeing orientation across edges; Orientation = Refuse";
                        fail(PipelineStatus.InconsistentOrientation, "input mesh " + i + " is inconsistently oriented (" + detail + ")", total);
                        Report.ResultKind = SolidBooleanResultKind.None;
                        populateRemediations();
                        return false;
                    }
                }
            }

            // 4. Open non-sheet active inputs (matching Compute()'s automatic sheet route for unstated open Difference tools)
            var autoSheetDiag = new List<int>();
            var openIdx = new List<int>();
            for (int i = 0; i < n; ++i) {
                if (statedSheet(i) || (droppedAsThin != null && droppedAsThin[i]))
                    continue;
                SolidBooleanInputDiagnosis diag = Report.InputDiagnostics[i];
                if (!diag.Closed && !(Orientation != ExactMeshBoolean.OrientationModes.Refuse && diag.ClosedIgnoringOrientation)) {
                    bool autoRoutedSheet = InputRepair != InputRepairModes.ThickenOpenSheet
                        && Operation == ExactMeshBoolean.Operations.Difference
                        && i > 0
                        && (InputRoles == null || i >= InputRoles.Count);
                    if (autoRoutedSheet)
                        autoSheetDiag.Add(i);
                    else if (InputRepair == InputRepairModes.Refuse)
                        openIdx.Add(i);
                }
            }
            if (openIdx.Count > 0) {
                var inv = System.Globalization.CultureInfo.InvariantCulture;
                var labels = new List<string>(openIdx.Count);
                foreach (int idx in openIdx)
                    labels.Add(idx.ToString(inv));
                SolidBooleanInputDiagnosis firstOpen = Report.InputDiagnostics[openIdx[0]];
                fail(PipelineStatus.OpenInput, (openIdx.Count == 1 ? "input " : "inputs ") + string.Join(", ", labels) + (openIdx.Count == 1 ? " is" : " are") +
                    " not closed (InputRepair is Refuse; first open input " + firstOpen.Index + " has " + firstOpen.BoundaryEdgeCount + " boundary edge(s) in " +
                    firstOpen.BoundaryLoopCount + " loop(s)). State what the input is: an open cutting surface used as the tool of a Difference gets the role Sheet (InputRoles); " +
                    "a solid with holes can be repaired (InputRepair = AutoRepair or AutoRepairThenRobust; a repair of a cutting surface cuts nothing)", total);
                Report.ResultKind = SolidBooleanResultKind.None;
                populateRemediations();
                return false;
            }
            if (autoSheetDiag.Count > 0)
                lastAutoSheetDiagInputs = autoSheetDiag;

            // 5. Inside-out closed non-sheet active inputs (after DropThinInsideOut parity)
            if (!AllowInsideOutInputs && Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                var insideOut = new List<int>();
                for (int i = 0; i < n; ++i) {
                    if (statedSheet(i) || (droppedAsThin != null && droppedAsThin[i]))
                        continue;
                    if (Report.InputDiagnostics[i].IsInsideOut)
                        insideOut.Add(i);
                }
                if (insideOut.Count > 0) {
                    lastInsideOutInputs = insideOut;
                    Report.InsideOutCells = insideOut.Count;
                    fail(PipelineStatus.InsideOutInput, insideOut.Count + " closed input(s) are inside-out (first: input " + insideOut[0] + "; negative signed volume); set Orientation = ByNesting or AllowInsideOutInputs = true", total);
                    Report.ResultKind = SolidBooleanResultKind.None;
                    populateRemediations();
                    return false;
                }
            }

            // 6. Solids stored with both sides of every triangle (DoubledPartsMode)
            Report.DoubledInputs = doubled;
            if (DoubledPartsMode == DoubledPartsModes.Refuse && Report.DoubledInputs.Exists(d => d.Parts > 0)) {
                fail(PipelineStatus.DoubledInput, doubledError(Report.DoubledInputs), total);
                Report.ResultKind = SolidBooleanResultKind.None;
                populateRemediations();
                return false;
            }

            Status = PipelineStatus.Success;
            Report.ResultKind = SolidBooleanResultKind.None;
            Report.TotalMilliseconds = total.ElapsedMilliseconds;
            populateRemediations();
            return true;
        }

        // the kind of the result that a run returned (None without one)
        internal static SolidBooleanResultKind KindOf(PipelineStatus status, DMesh3 result, SolidBooleanReport report, ThinInputModes thinInputs,
            ExactMeshBoolean.Operations operation = ExactMeshBoolean.Operations.Union)
        {
            if (status != PipelineStatus.Success || result == null)
                return SolidBooleanResultKind.None;
            if (result.TriangleCount == 0)
                return RemovedSomething(report, thinInputs, operation) ? SolidBooleanResultKind.EmptyAfterRounding : SolidBooleanResultKind.EmptyExact;
            if (report.Clean)
                return SolidBooleanResultKind.Solid;
            return report.OnlyContacts ? SolidBooleanResultKind.SolidWithContacts : SolidBooleanResultKind.SolidNotClean;
        }
    }
}
