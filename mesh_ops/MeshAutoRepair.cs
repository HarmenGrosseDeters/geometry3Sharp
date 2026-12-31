// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using g3;

namespace gs
{
    /// <summary>
    /// Mesh Auto Repair top-level driver: tries to turn a broken triangle mesh (cracks, holes, inconsistent
    /// orientation, bowties, tiny edges) into a closed, consistently and outward oriented mesh while keeping
    /// the input triangles where possible. Steps: optional removal of interior/occluded triangles (RemoveMode),
    /// removal of repeated triangles (the same corners bit for bit, facing the same way) if they are the only fault,
    /// component orientation (MeshRepairOrientation; triangles that are not joined agree with their neighbours), crack closing (MergeCoincidentEdges), collapse of tiny
    /// boundary edges, hole filling (SimpleHoleFiller / MinimalHoleFill / SmoothedHoleFill), bowtie
    /// disconnection, and as a last resort repeated erosion of boundary triangles (ErosionIterations) before
    /// filling again. Finally tiny edges are collapsed (MinEdgeLengthTol), the global orientation is solved (walls of
    /// hollow spaces stay turned inward, see KeepHollowSpaces) and optionally MeshPostRepairCleanup runs.
    ///
    /// For a broken file, use MeshRobustRepair first: on 100 broken Thingi10K models, picked towards hard defects, it got 94 right and refused 3;
    /// this class with plain defaults got 27 right. This class is for a mesh that is mostly good and whose triangles should stay.
    ///
    /// Behaviour: the input mesh is modified in place, and at the end <see cref="Mesh"/> is replaced by a new,
    /// compacted copy with vertex normals, so always read the result from <see cref="Mesh"/>.
    /// Apply() returns false if Mesh is null or cancelled (see Progress); it returns true even if the mesh could
    /// not be closed, so check eg Mesh.IsClosed(). Self-intersections are not removed (CheckSelfIntersections reports them), and erosion can delete
    /// parts of the input (if erosion empties the mesh, the pre-erosion mesh is restored; ResultVolumeSamples measures what was lost). Tolerances are
    /// relative to the size of the mesh by default (see ToleranceMode).
    ///
    /// Use MeshRobustRepair to get a clean solid in all cases (it runs this class first and falls back to
    /// MeshWindingNumberSolidify, which remeshes); use MeshWindingNumberSolidify directly to rebuild any input
    /// as a closed surface at a grid resolution; use ExactMeshBoolean.Resolve to resolve self-intersections and
    /// nested shells of an already closed mesh exactly.
    ///
    /// TODO:
    ///   - remove degenerate *faces*  (which may still have all edges > length)
    ///       - this is tricky, in many CAD meshes these faces can't just be collapsed. But can often remove via flipping...?
    /// 
    /// </summary>
    public partial class MeshAutoRepair
    {
        /// <summary>
        /// Relative (default): the tolerances are fractions of the size of the mesh (RelativeRepairTolerance,
        /// RelativeMinEdgeLength times the diagonal of the axis-aligned bounds of the triangles at the start of
        /// Apply(), at most 1/100 of the median edge length, at least 16 rounding units of the largest coordinate),
        /// so a model gives the same result in mm, um or km, and far from the origin (a rotation can change the
        /// axis-aligned diagonal by up to sqrt(3)). RepairTolerance or MinEdgeLengthTol set to a value other than
        /// its 1.0.324 default is absolute and used as given in both modes (set to exactly the default, it counts
        /// as not set: use Absolute for that).
        /// Absolute: RepairTolerance and MinEdgeLengthTol are used as they are (with their defaults: as
        /// geometry3Sharp 1.0.324).
        /// </summary>
        public enum ToleranceModes { Relative = 0, Absolute = 1 }
        /// <summary> see ToleranceModes; default Relative </summary>
        public ToleranceModes ToleranceMode = ToleranceModes.Relative;

        /// <summary>
        /// Crack merging distance as a fraction of the diagonal of the triangles (ToleranceModes.Relative, if
        /// RepairTolerance is not set). 1e-8 gives the absolute 1e-6 of 1.0.324 for a model of diagonal 100. Also
        /// 0 keeps the floor of 16 rounding units of the largest coordinate (coincident edges are still merged).
        /// </summary>
        public double RelativeRepairTolerance = 1e-8;

        /// <summary>
        /// Final short edge collapse length as a fraction of the diagonal of the triangles (ToleranceModes.Relative,
        /// if MinEdgeLengthTol is not set); 0 disables. 1e-6 gives the absolute 1e-4 of 1.0.324 for a model of
        /// diagonal 100. On a closed, consistently oriented part, a collapse of that length is left out where it would change
        /// the volume of the part by more than 1e-4 of it: a part hardly thicker than that length, eg a plate of 1e-5 of the
        /// diagonal, keeps its short edges and its volume. (So does a speck, no larger than that length: it may lose short edges, but no more of its volume.) A length set with MinEdgeLengthTol, and ToleranceModes.Absolute,
        /// collapse every shorter edge.
        /// </summary>
        public double RelativeMinEdgeLength = 1e-6;

        /// <summary>
        /// Distance (absolute, model units) within which boundary edges are merged to close cracks (up to 2x this
        /// in the second round); boundary edges shorter than half of it are collapsed before that. A value other
        /// than the default 1e-6 (MathUtil.ZeroTolerancef) overrides RelativeRepairTolerance; the default itself
        /// counts as not set and is only used with ToleranceModes.Absolute (reading it does not give the relative
        /// value, see EffectiveRepairTolerance). It sets the merge distance only; the other small lengths
        /// (degenerate hole loops, occlusion test offset) stay relative.
        /// </summary>
		public double RepairTolerance = DefaultRepairTolerance;

        /// <summary>
        /// At the end, edges shorter than this (absolute, model units) are assumed degenerate and collapsed; 0
        /// disables. A value other than the default 1e-4 overrides RelativeMinEdgeLength; the default itself counts
        /// as not set and is only used with ToleranceModes.Absolute (reading it does not give the relative value,
        /// see EffectiveMinEdgeLength).
        /// </summary>
        public double MinEdgeLengthTol = DefaultMinEdgeLengthTol;

        // the 1.0.324 defaults: a field still at its default is "not set" (fields, not properties: binary
        // compatible with code compiled against 1.0.324)
        const double DefaultRepairTolerance = MathUtil.ZeroTolerancef, DefaultMinEdgeLengthTol = 0.0001;

        /// <summary> the crack merging distance the last Apply() used (model units) </summary>
        public double EffectiveRepairTolerance { get; private set; }
        /// <summary> the short edge collapse length the last Apply() used (model units) </summary>
        public double EffectiveMinEdgeLength { get; private set; }
        /// <summary> per-Apply FindInvertedComponents cache handed down by MeshRobustRepair (null: none) </summary>
        internal MeshPostRepairCleanup.InvertedComponentsCache InvertedCache;
        // the volume limits of the short edge collapse and of the cleanup step (#3423). MeshRobustRepair switches them off: it judges its result itself,
        // and with parts far apart its lengths are those of the scene
        internal bool KeepThinVolume = true;

        /// <summary>
        /// The tolerances for the current mesh: explicitly set or Absolute mode: the absolute values; otherwise
        /// the relative factors times the diagonal of the triangles, at most 1/100 of the median edge length (one
        /// far away or non-finite triangle would otherwise inflate the diagonal and collapse the whole mesh), but at
        /// least 16 rounding units of the largest coordinate, so that cracks of rounding noise far from the origin
        /// (UTM) still close. All terms scale exactly with the mesh under scaling by a power of two.
        /// </summary>
        void compute_tolerances()
        {
            double diag = 0, magnitude = 0, cap = double.PositiveInfinity;
            if (Mesh.TriangleCount > 0) {
                AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(Mesh);
                diag = box.DiagonalLength;
                magnitude = Math.Max(box.Min.MaxAbs, box.Max.MaxAbs);
                cap = 0.01 * median_edge_length();
            }
            double floor = MathUtil.IsFinite(magnitude) ? 16 * MathUtil.Epsilon * magnitude : 0;
            double relRepair = relative_tolerance(RelativeRepairTolerance, diag, cap, floor, MathUtil.ZeroTolerancef);
            double relMinEdge = (RelativeMinEdgeLength > 0)
                ? relative_tolerance(RelativeMinEdgeLength, diag, cap, floor, 0.0001) : 0;
            bool absolute = ToleranceMode == ToleranceModes.Absolute;
            EffectiveRepairTolerance = (absolute || RepairTolerance != DefaultRepairTolerance) ? RepairTolerance : relRepair;
            EffectiveMinEdgeLength = (absolute || MinEdgeLengthTol != DefaultMinEdgeLengthTol) ? MinEdgeLengthTol : relMinEdge;
            // the scale of the other small lengths (degenerate hole loops, the offset of the occlusion test points):
            // relative, also if RepairTolerance is set (it is the merge distance only); Absolute: as in 1.0.324
            sizeTolerance = absolute ? MathUtil.ZeroTolerancef : relRepair;
            // how far rounding to 32-bit numbers (an STL file) moves a corner off the edge it was on; only where all coordinates are such numbers, and at most 1/1000 of the
            // median edge length
            fileRounding = absolute == false && MathUtil.IsFinite(magnitude) && has_float_coordinates() ? Math.Min(magnitude / (1 << 22), 0.1 * cap) : 0;
            // (at least the floor: far from the origin 1/100 of it would round away)
            normalOffset = absolute ? 0.01 * MathUtil.ZeroTolerancef : Math.Max(0.01 * relRepair, floor);
        }
        double fileRounding, sizeTolerance = MathUtil.ZeroTolerancef, normalOffset = 0.01 * MathUtil.ZeroTolerancef;

        bool has_float_coordinates()
        {
            foreach (int vid in Mesh.VertexIndices()) {
                Vector3d v = Mesh.GetVertex(vid);
                if ((float)v.x != v.x || (float)v.y != v.y || (float)v.z != v.z)
                    return false;
            }
            return true;
        }

        // factor * diag, at most cap, at least floor; a mesh without a finite size gets the 1.0.324 value
        static double relative_tolerance(double factor, double diag, double cap, double floor, double fallback)
        {
            double t = factor * diag;
            if (!(t <= cap))
                t = cap;          // (also for a NaN or infinite diagonal)
            t = Math.Max(t, floor);
            return MathUtil.IsFinite(t) ? t : fallback;
        }

        // median length of the edges with a finite length (+inf if there are none)
        double median_edge_length()
        {
            var lengths = new List<double>(Mesh.EdgeCount);
            foreach (int eid in Mesh.EdgeIndices()) {
                Index2i ev = Mesh.GetEdgeV(eid);
                double len = Mesh.GetVertex(ev.a).Distance(Mesh.GetVertex(ev.b));
                if (MathUtil.IsFinite(len))
                    lengths.Add(len);
            }
            if (lengths.Count == 0)
                return double.PositiveInfinity;
            lengths.Sort();
            return lengths[lengths.Count / 2];
        }

        /// <summary>
        /// If the mesh is still open after the first two rounds, up to this many times all triangles touching
        /// the boundary are deleted and the repair is repeated. If erosion empties the mesh, the pre-erosion
        /// mesh is restored before the last-resort fill.
        /// </summary>
        public int ErosionIterations = 5;


        // [TODO] interior components?
        /// <summary>
        /// Which triangles to remove before the repair (see RemoveOccludedTriangles, per-vertex test: a
        /// triangle is removed if any of its vertices is classified as inside).
        /// None: keep all. Interior: fast winding number &gt; 0.5. Occluded: rays along all six axis
        /// directions hit the mesh. Both ask this of a copy with equal corners joined and every part facing the right
        /// way (OpenPartDirections.OrientedCopy), so that a part that is inside out keeps its outer faces.
        /// </summary>
        public enum RemoveModes {
			None = 0, Interior = 1, Occluded = 2
		};
        /// <summary> see RemoveModes; default None </summary>
		public RemoveModes RemoveMode = MeshAutoRepair.RemoveModes.None;

        /// <summary>
        /// If true, run MeshPostRepairCleanup at the end of Apply(). Removes duplicate triangles and
        /// bowties that the pipeline leaves behind, and fixes many of the degenerate triangles, folds
        /// and inside-out components it introduces (mostly during hole filling).
        /// </summary>
        public bool PostRepairCleanup = false;
        /// <summary>
        /// PostRepairCleanup: the diagonal of its degenerate area (MeshPostRepairCleanup.ReferenceDiagonal) instead of that of
        /// all triangles, if finite and positive; NaN (default): all triangles. For meshes with parts far apart compared to
        /// their size (MeshRobustRepair passes the diagonal of the largest component)
        /// </summary>
        internal double CleanupReferenceDiagonal = double.NaN;
        // PostRepairCleanup: MeshPostRepairCleanup.DisplacementDiagonal
        internal double CleanupDisplacementDiagonal = double.NaN;

        /// <summary>
        /// Non-orientable regions: if true (default), the orientation keeps a short seam
        /// (MeshRepairOrientation.KeepShortSeams), and the mesh is cut open along it before the hole filling, so that
        /// holes at the seam are filled instead of eroded, and once more at the end for closed non-orientable meshes
        /// (kept only if the mesh is closed again afterwards): the result is closed in the winding number sense
        /// (ExactMeshBoolean.IsWindingClosed) where possible. false: as geometry3Sharp 1.0.324 (depth-first
        /// orientation, holes at a seam are left to the erosion and the last-resort fill).
        /// </summary>
        public bool CutOrientationSeams = true;

        /// <summary>
        /// Minimal: MinimalHoleFill (falls back to SimpleHoleFiller).
        /// Smoothed: SmoothedHoleFill (fan fill, remesh to the average border edge length, laplacian
        /// smooth, boundary kept fixed) for holes with more than 4 vertices, falls back to Minimal.
        /// Liepa: LiepaHoleFill (Liepa 2003 O(n^3) dihedral-and-area dynamic programme; checked exactly for
        /// intersections and seam folds, O(M) scan per hole) for holes with 4 or more vertices, falls back to Minimal.
        /// </summary>
        public enum HoleFillModes { Minimal = 0, Smoothed = 1, Liepa = 2 }
        /// <summary> hole filling strategy for non-trivial holes (holes with 3 vertices always get one triangle; holes with 4
        /// vertices use the minimal fill unless the mode is Liepa) </summary>
        public HoleFillModes HoleFillMode = HoleFillModes.Minimal;

        bool fill_inconsistent_loops = false;





        /// <summary>
        /// Set this to be able to cancel the running repair (Apply() then returns false and the mesh is left
        /// partially repaired)
        /// </summary>
        public ProgressCancel Progress = null;

        /// <summary>
        /// if this returns true, abort computation. 
        /// </summary>
        protected virtual bool Cancelled()
        {
            return (Progress == null) ? false : Progress.Cancelled();
        }





        /// <summary>
        /// The mesh to repair. Modified in place during Apply(), and replaced by a compacted copy (with vertex
        /// normals) at the end of a successful Apply(): read the result from here.
        /// </summary>
        public DMesh3 Mesh;

        /// <summary> called after every pipeline step with its name and the current mesh (diagnostics) </summary>
        public Action<string, DMesh3> OnStage = null;
        void stage(string name) { OnStage?.Invoke(name, Mesh); }

        /// <summary> the mesh is repaired in place (see Mesh) </summary>
		public MeshAutoRepair(DMesh3 mesh3)
		{
			Mesh = mesh3;
		}


        readonly List<Exception> errors = new List<Exception>();

        /// <summary>
        /// exceptions of single steps (welding cracks, a smoothed hole fill) that the last Apply() went on from. Empty as a
        /// rule. Apply() does not fail for them: check the mesh
        /// </summary>
        public IReadOnlyList<Exception> Errors { get { return errors; } }

        /// <summary>
        /// number of hole fills of the last Apply() that went without their smoothing (<see cref="HoleFillModes.Smoothed"/>), because the solve failed
        /// (see <see cref="SmoothedHoleFill.SmoothingFailed"/>), also those that a later step changed or removed. 0 as a rule. Apply() does not fail for them
        /// </summary>
        public int UnsmoothedFillCount { get; private set; }
        /// <summary> output: the number of hole fills the last Apply() made. A hole that is filled again after erosion counts again; 3-sided fills count too </summary>
        public int HoleFillCount { get; private set; }
        /// <summary>
        /// output: the area of the largest of these fills (mesh units squared; 0 if there was none), measured when the filling pass that made it ended, after a fill that
        /// meets the mesh or covers an opening twice was replaced; later steps do not change it. A wide hole that was closed with a guess shows here
        /// </summary>
        public double LargestHoleFillArea { get; private set; }

        // the triangles of each fill of the running pass; a fill that is replaced changes its entry, and end_fill_pass() measures what the pass left
        readonly List<int[]> passFills = new List<int[]>();

        void note_fill(int[] triangles)
        {
            if (triangles != null)
                passFills.Add(triangles);
        }

        // the entry of the fill with these triangles (the ids of one fill are its own, so its first one names it); -1: none
        int pass_fill_of(int[] triangles)
        {
            return triangles.Length == 0 ? -1 : passFills.FindIndex(f => f.Length > 0 && f[0] == triangles[0]);
        }

        void end_fill_pass()
        {
            foreach (int[] fill in passFills) {
                double area = 0;
                foreach (int tid in fill)
                    if (Mesh.IsTriangle(tid))
                        area += Mesh.GetTriArea(tid);
                ++HoleFillCount;
                LargestHoleFillArea = Math.Max(LargestHoleFillArea, area);
            }
            passFills.Clear();
        }

        /// <summary>
        /// The last step turns every component outward, so the wall of a hollow space would become a second solid inside the first and the space would be filled. true (default): a wall that runs against
        /// the solid around it in the mesh as given is turned back (the solid is that of the input by the nonzero rule, as in <see cref="SolidBooleanPipeline.InputRepair"/>). false: every component stays outward
        /// </summary>
        public bool KeepHollowSpaces = true;
        /// <summary> output (KeepHollowSpaces): the components of the result that were turned back because they are walls of hollow spaces in the mesh as given </summary>
        public int KeptHollowSpaces { get; private set; }
        /// <summary>
        /// output (KeepHollowSpaces): of KeptHollowSpaces those that may be solids that are only turned wrong. All of them if parts of the mesh as given that lie in no other part run both ways, outward and inward: its
        /// directions are not reliable. Else those that reach out of the solid around them (more than a hundredth of their area): a hole modelled as a part of its own, or a solid that sticks out; those that were open to the outside and got a lid by the repair, eg a through-hole without the faces between its rims and the outer ones; and those that run outward like a solid, in a shell of which most, but not all, runs inward
        /// </summary>
        public int DoubtfulHollowSpaces { get; private set; }
        /// <summary>
        /// output (KeepHollowSpaces): the components that may be walls of hollow spaces, but of which the repair kept half or less, so that the mesh as given does not say what they are. They stay outward: the space is filled
        /// </summary>
        public int UnclearHollowSpaces { get; private set; }

        /// <summary> (tests) runs inside each step whose exception is collected </summary>
        internal Action StageHook;

        /// <summary>
        /// Report, changes neither the result nor the return value: Apply() also checks whether the result crosses itself (exactly, as <see cref="MeshRepairMetrics.HasSelfIntersections"/>)
        /// and says it in <see cref="ResultSelfIntersects"/>. The repair removes no crossings, and Apply() returns true for a mesh that has some. Default true: it takes mostly
        /// 5 to 20 % of the repair's time, several times the repair where many layers lie closer together than their triangles are long. It does not ask
        /// Progress: a cancel has no effect while it runs
        /// </summary>
        public bool CheckSelfIntersections = true;
        /// <summary> output (CheckSelfIntersections): true if the result crosses itself. null: not checked, because the last Apply() did not finish or a corner of the result is not finite, or not asked for </summary>
        public bool? ResultSelfIntersects { get; private set; }

        /// <summary>
        /// Report, changes neither the result nor the return value: with more than 0, Apply() measures how much volume the result lost and added, from this many random points (100000:
        /// about 0.001 of the solid): the figures of <see cref="MeshRepairMetrics.VolumeIoU(DMesh3, DMesh3, out double, out double, int, int)"/> for a copy of the mesh as given. Default 0: not measured, because it takes
        /// longer than the repair itself (a cancel while it runs has no effect, the repair is done then). Where the file joins triangles of different bodies, its solid is not clear, and a good result can show a difference
        /// </summary>
        public int ResultVolumeSamples = 0;
        /// <summary> output (ResultVolumeSamples): the volume common to input and result over the volume of both together. NaN, never 0 or 1: not measured, or the input encloses nothing, or no point met its solid, or a corner of the result is not finite </summary>
        public double MeasuredVolumeIoU { get; private set; } = double.NaN;
        /// <summary> output (ResultVolumeSamples): the share of the input's solid that the result lacks. NaN: as MeasuredVolumeIoU </summary>
        public double ResultVolumeMissing { get; private set; } = double.NaN;
        /// <summary> output (ResultVolumeSamples): the volume of the result outside the input's solid, relative to that solid. NaN: as MeasuredVolumeIoU, or not judged (see VolumeIoU) </summary>
        public double ResultVolumeExtra { get; private set; } = double.NaN;

        /// <summary>
        /// Run the repair pipeline (see class comment).
        /// </summary>
        /// <returns>false if cancelled, or if the repair removed every triangle of a mesh that had some (eg no triangle shares an edge with another one, or every triangle has a corner that is NaN or infinite; vertices with such a coordinate are dropped with their triangles first), otherwise true, also if the mesh could not be closed (check Mesh.IsClosed()) or crosses itself (see CheckSelfIntersections); throws ArgumentNullException if Mesh is null</returns>
        public bool Apply()
        {
            ResultSelfIntersects = null;
            MeasuredVolumeIoU = ResultVolumeMissing = ResultVolumeExtra = double.NaN;
            KeptHollowSpaces = DoubtfulHollowSpaces = UnclearHollowSpaces = 0;
            DMesh3 given = (ResultVolumeSamples > 0 || KeepHollowSpaces) && Mesh != null ? new DMesh3(Mesh, false, MeshComponents.None) : null;
            if (repair(given) == false)
                return false;
            // (the triangles with such a corner were dropped at the start; a result that still has one is not usable)
            if (triangles_finite(Mesh) == false)
                return false;
            if (CheckSelfIntersections && triangles_finite(Mesh))
                ResultSelfIntersects = MeshRepairMetrics.HasSelfIntersections(Mesh);
            if (ResultVolumeSamples > 0 && triangles_finite(Mesh)) {
                // (a triangle with a corner that is not finite encloses nothing)
                foreach (int tid in given.TriangleIndices().Where(t => corners_finite(given, given.GetTriangle(t)) == false).ToList())
                    given.RemoveTriangle(tid);
                double iou = MeshRepairMetrics.VolumeIoU(given, Mesh, out double missing, out double extra, ResultVolumeSamples, 1);
                // (missing is NaN where no point met the solid of the input: nothing was measured, whatever the share reads)
                if (double.IsNaN(iou) == false && double.IsNaN(missing) == false && given.TriangleCount > 0) {
                    MeasuredVolumeIoU = iou;
                    ResultVolumeMissing = missing;
                    ResultVolumeExtra = extra;
                }
            }
            return true;
        }

        void drop_non_finite()
        {
            foreach (int vid in Mesh.VertexIndices().Where(v => Mesh.GetVertex(v).IsFinite == false).ToList()) {
                foreach (int tid in Mesh.VtxTrianglesItr(vid).ToList())
                    Mesh.RemoveTriangle(tid, true, false);      // (with the corners that only it had)
                if (Mesh.IsVertex(vid))
                    Mesh.RemoveVertex(vid);
            }
        }

        // (the exact tests throw for a corner that is not finite, and the repair itself does not)
        static bool triangles_finite(DMesh3 mesh)
        {
            return mesh.Triangles().All(t => corners_finite(mesh, t));
        }
        static bool corners_finite(DMesh3 mesh, Index3i t)
        {
            return mesh.GetVertex(t.a).IsFinite && mesh.GetVertex(t.b).IsFinite && mesh.GetVertex(t.c).IsFinite;
        }

        // the walls of hollow spaces inward again, as in the mesh as given
        void turn_hollow_spaces_back(DMesh3 given)
        {
            if (triangles_finite(given) == false) {
                given = new DMesh3(given, false, MeshComponents.None);
                foreach (int tid in given.TriangleIndices().Where(t => corners_finite(given, given.GetTriangle(t)) == false).ToList())
                    given.RemoveTriangle(tid);
            }
            if (given.TriangleCount == 0 || triangles_finite(Mesh) == false)
                return;
            KeptHollowSpaces = SolidBooleanPipeline.TurnCavitiesBack(given, Mesh, out int unclear, out bool mixed, out int reaching);
            int unsure = KeptHollowSpaces > 0 ? MeshRepairDoubtfulSpaces.Count(given, Mesh, null) : 0;
            DoubtfulHollowSpaces = mixed ? KeptHollowSpaces : Math.Min(KeptHollowSpaces, reaching + unsure);
            UnclearHollowSpaces = unclear;
        }

        bool repair(DMesh3 given)
		{
            minimalFills.Clear();
            EffectiveRepairTolerance = 0;
            EffectiveMinEdgeLength = 0;
            if (Mesh == null)
                throw new ArgumentNullException(nameof(Mesh));

            int givenTriangles = Mesh.TriangleCount;
			bool do_checks = false;
			errors.Clear();
            UnsmoothedFillCount = 0;
            HoleFillCount = 0;
            LargestHoleFillArea = 0;
            passFills.Clear();

			if ( do_checks ) Mesh.CheckValidity();
                if (Cancelled()) return false;

            // (joined to the mesh, a copy of a triangle takes the edges of the triangle's real neighbours, #3654)
            MeshRobustRepairRepeats.DropMistakes(Mesh);

            // (a corner that is NaN or infinite has no place: its triangles are dropped, and the holes filled like any other)
            drop_non_finite();

            // (from the input, before anything is removed: the same tolerances for all rounds)
            compute_tolerances();


            /*
             * triangles that are not joined yet have no neighbours to agree with: the cracks would be closed
             * between triangles that face different ways. (Before anything is removed: the sides that are open
             * then are those of the file, and what lies inside is told by the direction of the triangles)
             */
            orient_loose(); stage("orient_loose");
                if (Cancelled()) return false;

            /*
             * Remove parts of the mesh we don't want before we bother with anything else
             */
			do_remove_inside();
                if (Cancelled()) return false;

            int repeat_count = 0;
            fill_inconsistent_loops = false;
            DMesh3 preErosion = null;
            repeat_all:

            /*
             * make sure orientation of connected components is consistent
             * TODO: what about mobius strip problems?
             */
            repair_orientation(false); stage("orient_1");
                if (Cancelled()) return false;

            /*
             *  Do safe close-cracks to handle easy cases
             */

            repair_cracks(true, EffectiveRepairTolerance); stage("cracks_unique");
                if (Cancelled()) return false;
                if (Mesh.IsClosed()) goto all_done;

            /*
             * Collapse tiny edges and then try easy cases again, and
             * then allow for handling of ambiguous cases
             */

            collapse_all_degenerate_edges(EffectiveRepairTolerance*0.5, true); stage("collapse_boundary_edges");
                if (Cancelled()) return false;
            repair_cracks(true, 2*EffectiveRepairTolerance); stage("cracks_unique_2x");
                if (Cancelled()) return false;
            repair_cracks(false, 2*EffectiveRepairTolerance); stage("cracks_any_2x");
                if (Cancelled()) return false;
                if (Mesh.IsClosed()) goto all_done;

            /*
             * Possibly we have joined regions with different orientation (is it?), fix that
             * TODO: mobius strips again
             */
            repair_orientation(false); stage("orient_2");
                if (Cancelled()) return false;

            /*
             * Where a component is not orientable, a seam of inconsistently oriented edges is left. A hole
             * it ends at runs against the boundary orientation and is not filled (see fill_any_holes),
             * so cut the mesh open along the seam: then it is orientable and its holes can be filled.
             */
            if (CutOrientationSeams && cut_orientation_seams() > 0) {
                repair_orientation(false);
                // coincident boundary edges that now run in opposite directions (eg the two sides of a slit
                // left by the cut) are joined again; MergeEdges never joins edges that run the same way
                repair_cracks(true, 2 * EffectiveRepairTolerance);
                repair_cracks(false, 2 * EffectiveRepairTolerance);
                stage("cut_seams");
            }

            if (do_checks) Mesh.CheckValidity();

            // a crack whose edges are split at other places on its two sides: every fill of it has a triangle without area (#3809), and where several such cracks
            // meet, the fills run through each other (#4098)
            if (split_cracks_alike() > 0) {
                repair_cracks(true, 2 * EffectiveRepairTolerance);
                repair_cracks(false, 2 * EffectiveRepairTolerance);
                undo_useless_splits();
                stage("split_cracks_alike");
            }

            // two rims along each other with corners of their own are one crack too: each filled by itself would be a lid across the opening (#4679)
            int joined = join_matching_rims();
            if (joined < 0)
                return false;
            if (joined > 0) {
                repair_orientation(false);      // (the two parts need not have run the same way)
                stage("join_matching_rims");
                if (Cancelled())
                    return false;
            }

            // get rid of any remaining single-triangles before we start filling holes
            remove_loners(); stage("remove_loners");

            /*
             * Ok, fill simple holes. 
             */
            int nRemainingBowties = 0;
			int nHoles; bool bSawSpans;
			fill_trivial_holes(out nHoles, out bSawSpans); stage("fill_trivial_holes");
                if (Cancelled()) return false;
                if (Mesh.IsClosed()) goto all_done;

            /*
             * Now fill harder holes. If we saw spans, that means boundary loops could
             * not be resolved in some cases, do we disconnect bowties and try again.
             */
            fill_any_holes(out nHoles, out bSawSpans); stage("fill_any_holes");
                if (Cancelled()) return false;
            if (bSawSpans) {
				disconnect_bowties(out nRemainingBowties);
				fill_any_holes(out nHoles, out bSawSpans); stage("bowties+fill_any_holes");
			}
                if (Cancelled()) return false;
                if (Mesh.IsClosed()) goto all_done;

            /*
             * We may have a closed mesh now but it might still have bowties (eg
             * tetrahedra sharing vtx case). So disconnect those.
             */
            disconnect_bowties(out nRemainingBowties); stage("disconnect_bowties");
                if (Cancelled()) return false;

            /*
             * If the mesh is not closed, we will do one more round to try again.
             */
            if (repeat_count == 0 && Mesh.IsClosed() == false) {
				repeat_count++;
				goto repeat_all;
			}

            /*
             * Ok, we didn't get anywhere on our first repeat. If we are still not
             * closed, we will try deleting boundary triangles and repeating.
             * Repeat this N times.
             */
            if ( repeat_count <= ErosionIterations && Mesh.IsClosed() == false && Mesh.TriangleCount > 0 ) {
                if (preErosion == null)
                    preErosion = new DMesh3(Mesh);
                repeat_count++;
                MeshFaceSelection bdry_faces = new MeshFaceSelection(Mesh);
                foreach (int eid in MeshIterators.BoundaryEdges(Mesh))
                    bdry_faces.SelectEdgeTris(eid);
                MeshEditor.RemoveTriangles(Mesh, bdry_faces, true); stage("erosion");
                goto repeat_all;
            }

            // if erosion emptied the mesh, restore the pre-erosion mesh before the last-resort fill
            if (preErosion != null && Mesh.TriangleCount == 0) {
                Mesh.Copy(preErosion);
                stage("erosion_rollback");
            }

            /*
             * Last resort: if the mesh is still open, the remaining holes are bounded by loops that
             * run against the boundary orientation (non-orientable regions). Fill them anyway, an
             * orientation seam is better than a hole.
             */
            if (Mesh.IsClosed() == false) {
                fill_inconsistent_loops = true;
                fill_any_holes(out nHoles, out bSawSpans); stage("fill_inconsistent_loops");
            }

            all_done:

            /*
             * Remove tiny edges
             */
            if (EffectiveMinEdgeLength > 0) {
                if (KeepThinVolume && ToleranceMode != ToleranceModes.Absolute && MinEdgeLengthTol == DefaultMinEdgeLengthTol)
                    volumeBudget = ShortEdgeVolumeBudget.Of(Mesh);
                collapse_all_degenerate_edges(EffectiveMinEdgeLength, false); stage("collapse_short_edges");
                volumeBudget = null;
            }
                if (Cancelled()) return false;

            /*
             * The mesh may have been closed early (goto all_done above), which skips disconnect_bowties,
             * and collapsing tiny edges can create new bowties. Disconnect them before orienting.
             */
            disconnect_bowties(out nRemainingBowties); stage("disconnect_bowties_final");
                if (Cancelled()) return false;

            /*
             * A closed mesh can still be non-orientable (eg two sheets welded with opposite orientations):
             * then its seam is a cycle of inconsistent edges and the mesh does not bound a solid. Cut it
             * open there and fill the holes: two loops at the same position if the seam is two-sided, one loop
             * running twice over it if it is one-sided (eg a projective plane). The fills can coincide or
             * overlap, which the exact resolve of MeshRobustRepair handles; if the mesh is not closed afterwards,
             * the uncut mesh is kept.
             */
            if (CutOrientationSeams && Mesh.IsClosed() && has_orientation_seams()) {
                DMesh3 uncut = new DMesh3(Mesh);
                cut_orientation_seams();
                    if (Cancelled()) return false;
                repair_orientation(false);
                    if (Cancelled()) return false;
                fill_trivial_holes(out nHoles, out bSawSpans);
                fill_any_holes(out nHoles, out bSawSpans);
                    if (Cancelled()) return false;
                // a cut side that could not be filled: keep the closed, non-orientable mesh (in the same object,
                // the mesh is repaired in place)
                if (Mesh.IsClosed() == false)
                    Mesh.Copy(uncut);
                stage("cut_seams_final");
            }
                if (Cancelled()) return false;

            /*
             * finally do global orientation
             */
            repair_orientation(true); stage("orient_global");
            if (KeepHollowSpaces) {
                if (Cancelled()) return false;
                turn_hollow_spaces_back(given); stage("hollow_spaces");
            }
                if (Cancelled()) return false;

            bool seedCleanAfterCompact = false;
            if (PostRepairCleanup) {
                MeshPostRepairCleanup cleanup = new MeshPostRepairCleanup(Mesh) { ReferenceDiagonal = CleanupReferenceDiagonal, DisplacementDiagonal = CleanupDisplacementDiagonal, InvertedCache = InvertedCache, MaxVolumeChange = KeepThinVolume ? 1e-4 : double.PositiveInfinity };
                cleanup.Apply(); stage("cleanup");
                seedCleanAfterCompact = InvertedCache != null && cleanup.LastUnitScale == 1 && cleanup.FlippedComponents == 0 && Mesh.IsCompact;
            }
                if (Cancelled()) return false;

            if (do_checks) Mesh.CheckValidity();

            /*
             * Might as well compact output mesh...
             */
			Mesh = new DMesh3(Mesh, true);
            MeshNormals.QuickCompute(Mesh);
            if (seedCleanAfterCompact)
                InvertedCache.SeedEmpty(Mesh);

			// (an empty result of a non-empty input is no repair)
			return givenTriangles == 0 || Mesh.TriangleCount > 0;
		}




		void fill_trivial_holes(out int nRemaining, out bool saw_spans)
		{
			MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh);
			nRemaining = 0;
			saw_spans = loops.SawOpenSpans;

			foreach (var loop in loops) {
                if (Cancelled()) break;
                // see fill_any_holes
                if (fill_inconsistent_loops == false && loops.IsConsistentlyOriented(loop) == false) {
                    saw_spans = true;
                    ++nRemaining;
                    continue;
                }
                bool filled = false;
				if (loop.VertexCount == 3) {
					SimpleHoleFiller filler = new SimpleHoleFiller(Mesh, loop);
					filled = filler.Fill();
					if (filled) note_fill(filler.NewTriangles);
				} else if ( loop.VertexCount == 4 ) {
					if (HoleFillMode == HoleFillModes.Liepa) {
						var liepa = new LiepaHoleFill(Mesh, loop) { AllowDegenerate = true };   // (unchanged behaviour, #3789)
						filled = liepa.Apply();
						if (filled) note_fill(liepa.FillTriangles);
					}
					if (filled == false) {
						MinimalHoleFill filler = new MinimalHoleFill(Mesh, loop) { CheckFill = false };   // (unchanged behaviour, #2657)
						filled = filler.Apply();
						if (filled) { minimalFills.Add((loop, filler)); note_fill(filler.FillTriangles); }
					}
					if (filled == false) {
						SimpleHoleFiller fallback = new SimpleHoleFiller(Mesh, loop);
						filled = fallback.Fill();
						if (filled) note_fill(fallback.NewTriangles);
					}
				}

				if (filled == false)
					++nRemaining;
			}
			replace_intersecting_fills();
            end_fill_pass();
		}



		void fill_any_holes(out int nRemaining, out bool saw_spans)
		{
			MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh);
			nRemaining = 0;
			saw_spans = loops.SawOpenSpans;

			foreach (var loop in loops) {
                if (Cancelled()) break;
                // A loop that runs against the boundary orientation somewhere (inconsistently oriented
                // triangles, usually around a bowtie) is not filled: that can create a non-orientable
                // surface. Report it like an unresolved span, so bowties get disconnected and the next
                // round can fill it after the orientation repair (or erosion removes the region).
                // Only the last-resort fill at the end of Apply() fills such loops.
                if (fill_inconsistent_loops == false && loops.IsConsistentlyOriented(loop) == false) {
                    saw_spans = true;
                    ++nRemaining;
                    continue;
                }
                bool filled = false;
                if (HoleFillMode == HoleFillModes.Smoothed && loop.VertexCount > 4)
                    filled = smoothed_fill(loop);
                else if (HoleFillMode == HoleFillModes.Liepa && loop.VertexCount >= 4) {
                    var liepa = new LiepaHoleFill(Mesh, loop) { AllowDegenerate = true };   // (unchanged behaviour, #3789)
                    filled = liepa.Apply();
                    if (filled) note_fill(liepa.FillTriangles);
                }
                if (filled == false) {
                    MinimalHoleFill filler = new MinimalHoleFill(Mesh, loop) { CheckFill = false };   // (unchanged behaviour, #2657)
                    filled = filler.Apply();
                    if (filled && loop.VertexCount >= 4) minimalFills.Add((loop, filler));
                    if (filled) note_fill(filler.FillTriangles);
                }
				if (filled == false) {
                    if (Cancelled()) break;
                    SimpleHoleFiller fallback = new SimpleHoleFiller(Mesh, loop);
					filled = fallback.Fill();
					if (filled) note_fill(fallback.NewTriangles);
				}
			}
			replace_folded_fills(replace_intersecting_fills());
            end_fill_pass();
		}


        // (MeshRobustRepair and SolidBooleanPipeline: their exact steps resolve such a fill. Replacing it there too was tried on small holes of real models (#4098):
        // as many results got worse as got better)
        internal bool KeepIntersectingFills = false;

        readonly List<(EdgeLoop loop, MinimalHoleFill filler)> minimalFills = new List<(EdgeLoop, MinimalHoleFill)>();

        // MinimalHoleFill runs unchecked here, so that every hole is closed (#2657). Its chords can cut through the surface: where a
        // fill meets the mesh and LiepaHoleFill (checked) has one that does not, that one is taken instead (#3810). All fills of a
        // pass are judged in one query. The fills that stay are returned
        List<(EdgeLoop loop, MinimalHoleFill filler)> replace_intersecting_fills()
        {
            var fills = new List<(EdgeLoop loop, MinimalHoleFill filler)>(minimalFills);
            minimalFills.Clear();
            if (KeepIntersectingFills || fills.Count == 0 || Cancelled())
                return fills;
            HashSet<int> meeting = intersecting_fill_triangles(fills);
            if (meeting.Count == 0)
                return fills;
            var stay = new List<(EdgeLoop loop, MinimalHoleFill filler)>();
            List<int>[] near = triangles_at_loops(fills, meeting, out Action<int> add);
            for (int k = 0; k < fills.Count; ++k) {
                var (loop, filler) = fills[k];
                if (Cancelled())
                    return new List<(EdgeLoop loop, MinimalHoleFill filler)>();
                int[] old = filler.FillTriangles;
                if (Array.Exists(old, meeting.Contains) == false) {
                    stay.Add(fills[k]);
                    continue;
                }
                var removed = new List<(int tid, Index3i tv, int gid)>();
                int entry = pass_fill_of(old);
                foreach (int tid in old) {
                    removed.Add((tid, Mesh.GetTriangle(tid), Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(tid) : -1));
                    Mesh.RemoveTriangle(tid, false, false);
                }
                Index3i[] fill = liepa_fill(loop, near[k]);
                bool ok = fill != null;
                if (ok) {
                    int gid = Mesh.AllocateTriangleGroup();
                    var made = new int[fill.Length];
                    for (int i = 0; i < fill.Length; ++i)
                        add(made[i] = Mesh.AppendTriangle(fill[i], gid));
                    if (entry >= 0)
                        passFills[entry] = made;
                    // (a vertex that the old fill had added is not used any more)
                    foreach (int v in filler.FillVertices)
                        if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0)
                            Mesh.RemoveVertex(v);
                }
                if (ok == false) {
                    foreach (var r in removed)
                        Mesh.InsertTriangle(r.tid, r.tv, r.gid);
                    stay.Add(fills[k]);
                }
            }
            return stay;
        }

        // for each fill that meets the mesh, the triangles that touch the box of its loop (one pass over the mesh for all); add: puts a new triangle into these lists
        List<int>[] triangles_at_loops(List<(EdgeLoop loop, MinimalHoleFill filler)> fills, HashSet<int> meeting, out Action<int> add)
        {
            var near = new List<int>[fills.Count];
            var index = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            for (int k = 0; k < fills.Count; ++k) {
                if (Array.Exists(fills[k].filler.FillTriangles, meeting.Contains) == false)
                    continue;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int v in fills[k].loop.Vertices)
                    box.Contain(Mesh.GetVertex(v));
                near[k] = new List<int>();
                index.Add(k);
                boxes.Add(box);
            }
            var tree = new TriangleBoxTree(boxes);
            var hits = new List<int>();
            // (a new fill is added to the lists, too)
            add = tid => {
                hits.Clear();
                tree.Query(Mesh.GetTriBounds(tid), hits);
                foreach (int i in hits)
                    near[index[i]].Add(tid);
            };
            foreach (int tid in Mesh.TriangleIndices())
                add(tid);
            return near;
        }

        // the LiepaHoleFill fill of the loop, made on the part of the mesh around it, so that the cost does not grow with the mesh; null if there is none
        Index3i[] liepa_fill(EdgeLoop loop, List<int> near)
        {
            var part = new HashSet<int>(near);
            // (and the neighbours of the triangles at the loop: their angles set the limit for a fold)
            foreach (int eid in loop.Edges) {
                int t = Mesh.GetEdgeT(eid).a;
                part.Add(t);
                foreach (int n in Mesh.GetTriNeighbourTris(t).array)
                    if (n != DMesh3.InvalidID)
                        part.Add(n);
            }
            var tris = new List<int>();
            foreach (int t in part)
                if (Mesh.IsTriangle(t))
                    tris.Add(t);
            tris.Sort();
            var map = new Dictionary<int, int>();
            var back = new List<int>();
            var local = DMesh3.WithoutNormals();
            Func<int, int> v = (vid) => {
                if (map.TryGetValue(vid, out int n) == false) {
                    map[vid] = n = local.AppendVertex(Mesh.GetVertex(vid));
                    back.Add(vid);
                }
                return n;
            };
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                local.AppendTriangle(v(tv.a), v(tv.b), v(tv.c));
            }
            var liepa = new LiepaHoleFill(local, EdgeLoop.FromVertices(local, Array.ConvertAll(loop.Vertices, x => map[x]))) { AllowDegenerate = true };   // (as every fill here, #3789)
            if (liepa.Apply() == false)
                return null;
            return Array.ConvertAll(liepa.FillTriangles, t => {
                Index3i tv = local.GetTriangle(t);
                return new Index3i(back[tv.a], back[tv.b], back[tv.c]);
            });
        }

        // the triangles of these fills that meet another triangle of the mesh (exact test, as SelfIntersections; one pass over the
        // mesh for all fills, which asks a tree of the fill triangles)
        HashSet<int> intersecting_fill_triangles(List<(EdgeLoop loop, MinimalHoleFill filler)> fills)
        {
            return intersecting_triangles(fills.ConvertAll(f => f.filler.FillTriangles));
        }

        HashSet<int> intersecting_triangles(List<int[]> fills)
        {
            var fill = new List<int>();
            var boxes = new List<AxisAlignedBox3d>();
            AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
            foreach (int[] f in fills)
                foreach (int tid in f) {
                    if (Mesh.IsTriangle(tid) == false)
                        continue;
                    fill.Add(tid);
                    boxes.Add(Mesh.GetTriBounds(tid));
                    all.Contain(boxes[boxes.Count - 1]);
                }
            var meeting = new HashSet<int>();
            if (fill.Count == 0)
                return meeting;
            var tree = new TriangleBoxTree(boxes);
            var candidates = new List<int>();
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            try {
                foreach (int tid in Mesh.TriangleIndices()) {
                    Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    AxisAlignedBox3d box = new AxisAlignedBox3d(a);
                    box.Contain(b);
                    box.Contain(c);
                    // (closed boxes: a planar hole and the triangles beside it have flat ones, which Intersects calls apart)
                    if (box.Max.x < all.Min.x || box.Min.x > all.Max.x || box.Max.y < all.Min.y || box.Min.y > all.Max.y || box.Max.z < all.Min.z || box.Min.z > all.Max.z)
                        continue;
                    candidates.Clear();
                    tree.Query(box, candidates);
                    if (candidates.Count == 0)
                        continue;
                    var other = new Triangle3d(a, b, c);
                    if (ExactTriangleIntersection.IsDegenerate(ref other))
                        continue;
                    Index3i tv = Mesh.GetTriangle(tid);
                    foreach (int i in candidates) {
                        if (fill[i] == tid || (meeting.Contains(fill[i]) && meeting.Contains(tid)))
                            continue;
                        var mine = new Triangle3d();
                        Mesh.GetTriVertices(fill[i], ref mine.V0, ref mine.V1, ref mine.V2);
                        if (ExactTriangleIntersection.IsDegenerate(ref mine) == false &&
                            Remesher.pair_intersects(Mesh.GetTriangle(fill[i]), ref mine, tv, ref other)) {
                            meeting.Add(fill[i]);
                            meeting.Add(tid);
                        }
                    }
                }
            } catch (ArgumentException) {
                // coordinates beyond the range of the exact tests: the fills are kept
                meeting.Clear();
            }
            return meeting;
        }


        bool smoothed_fill(EdgeLoop loop)
        {
            double len = 0;
            int NV = loop.VertexCount;
            for (int i = 0; i < NV; ++i)
                len += Mesh.GetVertex(loop.Vertices[i]).Distance(Mesh.GetVertex(loop.Vertices[(i + 1) % NV]));
            // (a degenerate loop: nothing to remesh)
            if (len <= sizeTolerance)
                return false;
            try {
                SmoothedHoleFill fill = new SmoothedHoleFill(Mesh, loop);
                fill.TargetEdgeLength = len / NV;
                fill.ConstrainToHoleInterior = true;
                fill.AllowDegenerate = true;   // (unchanged behaviour, #3789)
                StageHook?.Invoke();
                bool ok = fill.Apply();
                if (fill.SmoothingFailed) ++UnsmoothedFillCount;
                if (ok) note_fill(fill.FillTriangles);
                return ok;
            } catch (Exception e) {
                errors.Add(e);
                return false;
            }
        }




		bool repair_cracks(bool bUniqueOnly, double mergeDist)
		{
			try {
				MergeCoincidentEdges merge = new MergeCoincidentEdges(Mesh);
				merge.OnlyUniquePairs = bUniqueOnly;
				merge.AllowFlippedNeighbours = true;
				merge.MergeDistance = mergeDist;
				StageHook?.Invoke();
				return merge.Apply();
			} catch (Exception e) {
				errors.Add(e);     // (the later stages go on)
				return false;
			}
		}



		bool collapse_degenerate_edges(
			double minLength, bool bBoundaryOnly, 
			out int collapseCount)
		{
			collapseCount = 0;
            // don't iterate sequentially because there may be pathological cases
            foreach (int eid in MathUtil.ModuloIteration(Mesh.MaxEdgeID)) {
                if (Cancelled()) break;
                if (Mesh.IsEdge(eid) == false)
					continue;
                bool is_boundary_edge = Mesh.IsBoundaryEdge(eid);
                if (bBoundaryOnly && is_boundary_edge == false)
					continue;
				Index2i ev = Mesh.GetEdgeV(eid);
				Vector3d a = Mesh.GetVertex(ev.a), b = Mesh.GetVertex(ev.b);
				if (a.Distance(b) < minLength) {
					int keep = Mesh.IsBoundaryVertex(ev.a) ? ev.a : ev.b;
					int discard = (keep == ev.a) ? ev.b : ev.a;
					Vector3d keepPos = (keep == ev.a) ? a : b;
					Vector3d discardPos = (keep == ev.a) ? b : a;
					bool moveToMid = (Mesh.IsBoundaryVertex(keep) == false || is_boundary_edge);
					Vector3d target = moveToMid ? (a + b) * 0.5 : keepPos;
					bool setTarget = moveToMid;
					if (collapse_creates_flip(eid, target)) {
						if (collapse_creates_flip(eid, keepPos) == false) {
							target = keepPos;
							setTarget = false;
						} else if (collapse_creates_flip(eid, discardPos) == false) {
							int tmp = keep; keep = discard; discard = tmp;
							target = discardPos;
							setTarget = false;
						} else {
							continue;
						}
					}
					int part = -1;
					double volumeChange = 0;
					if (volumeBudget != null && volumeBudget.Allows(Mesh, keep, discard, target, out part, out volumeChange) == false)
						continue;
					DMesh3.EdgeCollapseInfo collapseInfo;
					MeshResult result = Mesh.CollapseEdge(keep, discard, out collapseInfo);
					if (result == MeshResult.Ok) {
						volumeBudget?.Spend(part, volumeChange);
						++collapseCount;
						if (setTarget)
							Mesh.SetVertex(keep, target);
					}
				}
			}
			return true;
		}

        // set only during the final short edge collapse (see RelativeMinEdgeLength)
        ShortEdgeVolumeBudget volumeBudget;

        // how much of its volume each closed, consistently oriented part may still change. Parts that are open or whose triangles
        // face both ways have no volume, and are not held. (Triangle ids do not change in a collapse, so the labels stay)
        sealed class ShortEdgeVolumeBudget
        {
            const double MaxVolumeChange = 1e-4;
            int[] partOf;
            readonly List<double> allowed = new List<double>(), spent = new List<double>();
            readonly List<Vector3d> origin = new List<Vector3d>();

            public static ShortEdgeVolumeBudget Of(DMesh3 mesh)
            {
                var budget = new ShortEdgeVolumeBudget { partOf = new int[mesh.MaxTriangleID] };
                for (int t = 0; t < budget.partOf.Length; ++t)
                    budget.partOf[t] = -1;
                var parts = new MeshConnectedComponents(mesh);
                parts.FindConnectedT();
                foreach (MeshConnectedComponents.Component part in parts.Components) {
                    AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
                    foreach (int t in part.Indices) {
                        Index3i tv = mesh.GetTriangle(t);
                        bounds.Contain(mesh.GetVertex(tv.a)); bounds.Contain(mesh.GetVertex(tv.b)); bounds.Contain(mesh.GetVertex(tv.c));
                    }
                    bool solid = true;
                    foreach (int t in part.Indices) {
                        if (!solid)
                            break;
                        Index3i tv = mesh.GetTriangle(t), te = mesh.GetTriEdges(t);
                        for (int j = 0; j < 3 && solid; ++j) {
                            Index4i e = mesh.GetEdge(te[j]);
                            if (e.d == DMesh3.InvalidID) { solid = false; break; }
                            // (the neighbour has to run along the edge the other way)
                            Index3i other = mesh.GetTriangle(e.c == t ? e.d : e.c);
                            solid = IndexUtil.find_tri_ordered_edge(tv[(j + 1) % 3], tv[j], ref other) != DMesh3.InvalidID;
                        }
                        if (!solid)
                            break;
                    }
                    if (!solid)
                        continue;
                    Vector3d o = mesh.GetVertex(mesh.GetTriangle(part.Indices[0]).a);
                    double volume = 0, area = 0;
                    foreach (int t in part.Indices) {
                        Index3i tv = mesh.GetTriangle(t);
                        volume += SixVolume(mesh.GetVertex(tv.a) - o, mesh.GetVertex(tv.b) - o, mesh.GetVertex(tv.c) - o);
                        area += mesh.GetTriArea(t);
                        budget.partOf[t] = budget.allowed.Count;
                    }
                    // (a flat sheet stored with both sides is closed, its volume is rounding noise: no volume to hold, as for an open part)
                    if (Math.Abs(volume) <= MeshPostRepairCleanup.NoVolume * area * bounds.DiagonalLength) {
                        foreach (int t in part.Indices)
                            budget.partOf[t] = -1;
                        continue;
                    }
                    budget.allowed.Add(MaxVolumeChange * Math.Abs(volume));
                    budget.spent.Add(0);
                    budget.origin.Add(o);
                }
                return budget;
            }

            static double SixVolume(Vector3d a, Vector3d b, Vector3d c) => a.Dot(b.Cross(c));

            // false: moving keep and discard to target would change the volume of their part by more than is left
            public bool Allows(DMesh3 mesh, int keep, int discard, Vector3d target, out int part, out double change)
            {
                part = -1;
                change = 0;
                foreach (int t in mesh.VtxTrianglesItr(keep)) {
                    part = partOf[t];
                    break;
                }
                if (part < 0)
                    return true;
                Vector3d o = origin[part];
                for (int end = 0; end < 2; ++end) {
                    foreach (int t in mesh.VtxTrianglesItr(end == 0 ? keep : discard)) {
                        Index3i tv = mesh.GetTriangle(t);
                        // (a triangle of the edge is in both rings, and it goes away)
                        if (end == 1 && (tv.a == keep || tv.b == keep || tv.c == keep))
                            continue;
                        Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                        change -= SixVolume(a - o, b - o, c - o);
                        int moved = (tv.a == keep || tv.a == discard ? 1 : 0) + (tv.b == keep || tv.b == discard ? 1 : 0) + (tv.c == keep || tv.c == discard ? 1 : 0);
                        if (moved > 1)
                            continue;
                        if (tv.a == keep || tv.a == discard) a = target;
                        if (tv.b == keep || tv.b == discard) b = target;
                        if (tv.c == keep || tv.c == discard) c = target;
                        change += SixVolume(a - o, b - o, c - o);
                    }
                }
                return Math.Abs(spent[part] + change) <= allowed[part];
            }

            public void Spend(int part, double change)
            {
                if (part >= 0)
                    spent[part] += change;
            }
        }

		// check whether collapsing edgeID to newv inverts any non-degenerate incident triangle
		bool collapse_creates_flip(int edgeID, Vector3d newv)
		{
			if (newv.IsFinite == false)
				return true;
			Index4i edge_info = Mesh.GetEdge(edgeID);
			int tc = edge_info.c, td = edge_info.d;
			for (int j = 0; j < 2; ++j) {
				int vid = edge_info[j];
				foreach (int tid in Mesh.VtxTrianglesItr(vid)) {
					if (tid == tc || tid == td)
						continue;
					Index3i curt = Mesh.GetTriangle(tid);
					Vector3d va = Mesh.GetVertex(curt.a);
					Vector3d vb = Mesh.GetVertex(curt.b);
					Vector3d vc = Mesh.GetVertex(curt.c);
					Vector3d ncur = MergeCoincidentEdges.SafeUnitNormal(va, vb, vc);
					Vector3d nnew = (curt.a == vid) ? MergeCoincidentEdges.SafeUnitNormal(newv, vb, vc)
						: (curt.b == vid) ? MergeCoincidentEdges.SafeUnitNormal(va, newv, vc)
						: MergeCoincidentEdges.SafeUnitNormal(va, vb, newv);
					if (ncur.Dot(nnew) < 0.0)
						return true;
				}
			}
			return false;
		}
		bool collapse_all_degenerate_edges(double minLength, bool bBoundaryOnly)
		{
			bool repeat = true;
			while (repeat) {
                if (Cancelled()) break;
                int collapse_count;
				collapse_degenerate_edges(minLength, bBoundaryOnly, out collapse_count);
				if (collapse_count == 0)
					repeat = false;
			}
			return true;
		}




		bool disconnect_bowties(out int nRemaining)
		{
			MeshEditor editor = new MeshEditor(Mesh);
			nRemaining = editor.DisconnectAllBowties();
			return true;
		}


        void repair_orientation(bool bGlobal)
        {
            MeshRepairOrientation orient = new MeshRepairOrientation(Mesh) { KeepShortSeams = CutOrientationSeams };
            orient.OrientComponents();
            if (Cancelled()) return;
            if (bGlobal)
                orient.SolveGlobalOrientation();
        }




        // m with its triangles joined where they belong together, compact and in the same order: triangle i is given[i] of m. What m has joined stays joined, two open sides at the same place are
        // joined too, but not where more than two are, eg at the common edge of two boxes: nothing says which belong together. Corners are joined by the sides at them, not by their position
        // alone: bodies that touch at a corner or along an edge get corners of their own
        // (splitTouching: with open sides at the place of a joined edge, the edge is taken apart too: m can have joined triangles of two bodies there, the first two in the file)
        static DMesh3 joined_copy(DMesh3 m, out List<int> given, out HashSet<int> disagree, bool splitTouching = false)
        {
            given = new List<int>(m.TriangleIndices());
            // (by the lowest vertex id at a position)
            var at = new Dictionary<Vector3d, int>();
            var place = new int[m.MaxVertexID];
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (at.TryGetValue(p, out place[v]) == false)
                    at[p] = place[v] = v;
            }
            Index2i places_of(Index2i ev) { int a = place[ev.a], b = place[ev.b]; return new Index2i(Math.Min(a, b), Math.Max(a, b)); }

            // corner k of triangle t is 3*t + k; joined across the sides
            var root = new int[3 * m.MaxTriangleID];
            for (int i = 0; i < root.Length; ++i) root[i] = i;
            int find(int c) { while (root[c] != c) c = root[c] = root[root[c]]; return c; }
            int corner_at(int t, int p) { Index3i tv = m.GetTriangle(t); return 3 * t + (place[tv.a] == p ? 0 : (place[tv.b] == p ? 1 : 2)); }
            void join(int t, int u, Index2i places)
            {
                for (int k = 0; k < 2; ++k) {
                    int c = find(corner_at(t, places[k])), d = find(corner_at(u, places[k]));
                    if (c != d) root[Math.Max(c, d)] = Math.Min(c, d);
                }
            }

            // (a triangle and its copy are no neighbours: at the rim of a hole the only two open sides can be theirs)
            bool same_corners(int t, int u)
            {
                Index3i a = m.GetTriangle(t), b = m.GetTriangle(u);
                bool has(int p) { return place[b.a] == p || place[b.b] == p || place[b.c] == p; }
                return has(place[a.a]) && has(place[a.b]) && has(place[a.c]);
            }

            // does the triangle run along the side from the first place to the second?
            bool runs_along(int t, Index2i places)
            {
                Index3i tv = m.GetTriangle(t);
                int k = corner_at(t, places.a) - 3 * t;
                return place[tv[(k + 1) % 3]] == places.b;
            }

            // the triangles at each place with open sides
            var sides = new Dictionary<Index2i, List<int>>();
            foreach (int e in m.BoundaryEdgeIndices()) {
                Index2i places = places_of(m.GetEdgeV(e));
                if (places.a == places.b) continue;
                if (sides.TryGetValue(places, out List<int> open) == false)
                    sides[places] = open = new List<int>(2);
                open.Add(m.GetEdgeT(e).a);
            }
            // what m has joined stays so. Open sides at the same place are not joined to each other: they can be of copies of the two triangles there
            var taken = new HashSet<Index2i>();
            foreach (int e in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(e);
                if (et.b == DMesh3.InvalidID) continue;
                Index2i places = places_of(m.GetEdgeV(e));
                if (places.a == places.b) continue;
                if (splitTouching == false || sides.ContainsKey(places) == false)
                    join(et.a, et.b, places);
                taken.Add(places);
            }
            var pairs = new List<(int t, int u, Index2i places)>();
            foreach (KeyValuePair<Index2i, List<int>> side in sides)
                if (side.Value.Count == 2 && taken.Contains(side.Key) == false && same_corners(side.Value[0], side.Value[1]) == false)
                    pairs.Add((side.Value[0], side.Value[1], side.Key));

            // patches: triangles that agree with each other
            bool agree(int t, int u, Index2i places) { return runs_along(t, places) != runs_along(u, places); }
            var patch = new int[m.MaxTriangleID];
            for (int i = 0; i < patch.Length; ++i) patch[i] = i;
            int patch_of(int t) { while (patch[t] != t) t = patch[t] = patch[patch[t]]; return t; }
            void merge(int t, int u, Index2i places)
            {
                if (agree(t, u, places) == false) return;
                int i = patch_of(t), j = patch_of(u);
                patch[Math.Max(i, j)] = Math.Min(i, j);
            }
            foreach (int e in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(e), places = places_of(m.GetEdgeV(e));
                if (et.b != DMesh3.InvalidID && places.a != places.b) merge(et.a, et.b, places);
            }
            foreach (var pair in pairs) merge(pair.t, pair.u, pair.places);

            // Two patches that disagree belong together if they meet all around one of them: the sides at which a patch meets such others are more than half of its rim. Bodies that touch can
            // have two open sides at one place too, where both have a hole: those are a straight piece of the rim of the hole, which is never more than half of it
            var rim = new double[patch.Length];
            var meets = new double[patch.Length];
            double length_of(Index2i places) { return m.GetVertex(places.a).Distance(m.GetVertex(places.b)); }
            foreach (KeyValuePair<Index2i, List<int>> side in sides)
                foreach (int t in side.Value) rim[patch_of(t)] += length_of(side.Key);
            foreach (var pair in pairs) {
                bool same = agree(pair.t, pair.u, pair.places);
                foreach (int t in new int[] { pair.t, pair.u })
                    if (same) rim[patch_of(t)] -= length_of(pair.places);
                    else meets[patch_of(t)] += length_of(pair.places);
            }
            bool goes_around(int t) { int i = patch_of(t); return meets[i] > (0.5 + 1e-6) * rim[i]; }
            disagree = new HashSet<int>();
            foreach (var pair in pairs) {
                bool same = agree(pair.t, pair.u, pair.places);
                if (same == false && goes_around(pair.t) == false && goes_around(pair.u) == false)
                    continue;
                join(pair.t, pair.u, pair.places);
                if (same == false)
                    disagree.Add(pair.t);
            }

            var joined = new DMesh3(false, false, false, false);
            var vertex = new int[root.Length];
            for (int i = 0; i < vertex.Length; ++i) vertex[i] = -1;
            foreach (int tid in given) {
                Index3i t = m.GetTriangle(tid), j = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    int r = find(3 * tid + k);
                    if (vertex[r] < 0)
                        vertex[r] = joined.AppendVertex(m.GetVertex(t[k]));
                    j[k] = vertex[r];
                }
                // (one that does not fit there, eg with two corners joined: with corners of its own)
                if (j.a == j.b || j.b == j.c || j.c == j.a || joined.AppendTriangle(j) < 0)
                    joined.AppendTriangle(joined.AppendVertex(m.GetVertex(t.a)), joined.AppendVertex(m.GetVertex(t.b)), joined.AppendVertex(m.GetVertex(t.c)));
            }
            return joined;
        }

        // turns the triangles of Mesh as they agree with each other once open sides at the same place are joined
        void orient_loose()
        {
            if (loose_disagree() == false)
                return;
            DMesh3 joined = joined_copy(Mesh, out List<int> given, out HashSet<int> disagree);
            if (disagree.Count == 0)
                return;
            DMesh3 before = new DMesh3(joined);
            new MeshRepairOrientation(joined).OrientComponents();
            if (Cancelled()) return;
            // (only in the parts that hold two such sides. Triangles that face different ways can also be joined in the file: which of them are right is asked later, when the cracks are closed,
            // and must not depend on a loose part somewhere else)
            var parts = new MeshConnectedComponents(joined);
            parts.FindConnectedT();
            foreach (MeshConnectedComponents.Component part in parts.Components) {
                if (Array.Exists(part.Indices, t => disagree.Contains(given[t])) == false)
                    continue;
                foreach (int t in part.Indices)
                    if (turned(before, joined, t))
                        Mesh.ReverseTriOrientation(given[t]);
            }
        }

        // do two open edges with the same ends run in the same direction? (the triangles beside a crack that agree run along it in opposite directions)
        bool loose_disagree()
        {
            var open = new HashSet<(Vector3d, Vector3d)>();
            foreach (int eid in Mesh.BoundaryEdgeIndices()) {
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eid);
                if (open.Add((Mesh.GetVertex(ev.a), Mesh.GetVertex(ev.b))) == false)
                    return true;
            }
            return false;
        }

        static bool turned(DMesh3 before, DMesh3 after, int t)
        {
            Index3i p = before.GetTriangle(t), q = after.GetTriangle(t);
            return p.a != q.a || p.b != q.b;
        }


        // What is inside is asked at points in front of the corners, so the triangles have to be joined and face the right way: a part that is inside out would lose its outer faces, and
        // in front of the corner of a loose triangle lies its neighbour. So it is asked of a copy: open sides at the same place joined, the triangles of each part made consistent, the
        // parts turned as OpenPartDirections.OrientedCopy reads the mesh (outward, the wall of a hollow space inward, a body in another one outward too: it is inside, and to be
        // removed). Mesh itself only loses the triangles that are inside
        void do_remove_inside()
        {
            if (RemoveMode == RemoveModes.None)
                return;
            // (no triangle is left out, and the copy is compact and keeps their order: its triangle i is given[i])
            DMesh3 joined = joined_copy(Mesh, out List<int> given, out _, true);
            new MeshRepairOrientation(joined).OrientComponents();
            if (Cancelled()) return;
            var remove = new RemoveOccludedTriangles(OpenPartDirections.OrientedCopy(joined)) {
                PerVertex = true,
                AskEachCorner = true,
                NormalOffset = normalOffset,
                InsideMode = RemoveMode == RemoveModes.Interior ? RemoveOccludedTriangles.CalculationMode.FastWindingNumber : RemoveOccludedTriangles.CalculationMode.SimpleOcclusionTest
            };
            remove.Apply();
            if (remove.RemovedT.Count > 0)
                new MeshEditor(Mesh).RemoveTriangles(remove.RemovedT.ConvertAll(i => given[i]), true);
        }



        /// <summary>
        /// Cut the mesh open along its interior edges whose two triangles run through them in the same
        /// direction (the seams OrientComponents leaves in non-orientable components). Returns the number
        /// of vertices added (0: nothing could be cut).
        /// </summary>
        int cut_orientation_seams()
        {
            List<int> seams = orientation_seams();
            if (seams.Count == 0)
                return 0;
            return new MeshEditor(Mesh).CutAlongEdges(seams);
        }
        bool has_orientation_seams()
        {
            return orientation_seams().Count > 0;
        }
        List<int> orientation_seams()
        {
            List<int> seams = new List<int>();
            foreach (int eid in Mesh.EdgeIndices()) {
                Index2i et = Mesh.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = Mesh.GetEdgeV(eid);
                Index3i ta = Mesh.GetTriangle(et.a), tb = Mesh.GetTriangle(et.b);
                if ((IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref ta) != DMesh3.InvalidID)
                    == (IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref tb) != DMesh3.InvalidID))
                    seams.Add(eid);
            }
            return seams;
        }


        bool remove_loners()
        {
            bool bOK = MeshEditor.RemoveIsolatedTriangles(Mesh);
            return true;
        }


    }
}
