// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;

namespace gs
{
    /// <summary>
    /// Usable with stated limits, closed inputs only (README, "What is supported"; #2964). Tets directly inside a closed surface, within a tolerance of it and without an alpha wrap (docs/algorithms/ENVELOPE_TET_MESHING.md, after Hu, Schneider, Wang, Zorin,
    /// Panozzo, "Fast Tetrahedral Meshing in the Wild", 2020). The input is simplified within the tolerance, its triangles are cut into a Delaunay mesh of the space around it, the tets inside are taken by the
    /// winding number, and splits, collapses, swaps and smoothing improve them while the border stays within the tolerance.
    ///
    /// Against MeshTetrahedralization: about a tenth of the tets and larger angles, holes and gaps wider than about twice the tolerance stay open, at several times the time. Crossing and touching parts of the
    /// input are fine, they become one solid (winding number not 0); hollow spaces stay empty. An open input is refused (InputNotSupported): close it first, eg with MeshRobustRepair.
    ///
    /// Guarantee of a Success: a valid tet mesh (TetMeshQuality.NotValidReason), its border nowhere farther than UsedTolerance from the input, no dihedral angle below 1 degree and at most 1 % of the tets below 5,
    /// and the limits below, which are those of MeshTetrahedralization. Two things no limit covers. Parts and hollow spaces smaller than 1 % of the diagonal (hollow spaces also if thinner than 0.2 %) are followed as
    /// far as the tolerance allows, but one that is lost, added or joined to a part it touches is no failure: SmallPartsKept says so, and Counts has their numbers (one right at the limit can count as small in the input only, or in the result only: compare the sums with Fidelity.InputShape and ResultShape). And where parts of the input touch, or its exact solid cannot be computed, parts and holes may have no certain
    /// number; that counts as a success, too: Fidelity.SolidTopology is then NotComparable and Fidelity.ShapeNote says why. The way from the input to the border has no guarantee by the tolerance, it is measured (MaxWholeDistance).
    ///
    /// The same tets on every run and with any number of threads; relative parameters only, so an input scaled by 2^k gives the scaled tets bit for bit. The numbers of triangles and vertices of the input matter:
    /// the same surface in another order gives other tets.
    /// </summary>
    public sealed partial class MeshEnvelopeTetrahedralization
    {
        public DMesh3 Mesh;
        /// <summary> how far the border of the tets may be from the input, as a fraction of the bounding box diagonal (0.001 = 0.1 %) </summary>
        public double Tolerance = 1e-3;
        /// <summary> the edge length aimed at, as a fraction of the bounding box diagonal. Tets are smaller where the shape needs it </summary>
        public double EdgeLength = 0.05;
        /// <summary>
        /// true (default): if the tets miss a limit on the shape, it is tried once more with half the tolerance: in thin walls a deviation far below the tolerance is a large part of the volume. Not if the volume is
        /// off by more than twice MaxVolumeError, as half the tolerance about halves that error
        /// </summary>
        public bool RetryFiner = true;
        /// <summary> the run ends with WorkLimitReached at more tets than this while the surface is cut in, or a fifth of it while they are improved. 230 real models had at most 4.4 million </summary>
        public int MaxTets = 5000000;
        /// <summary>
        /// the run ends with WorkLimitReached after so much work in one try, counted in tets looked at and not in seconds, so the answer is the same on every machine: this, and 20000 for every triangle of the
        /// input. 0 or less: no limit. The defaults are at least five times what each of 270 real models needed
        /// </summary>
        public long MaxWork = 1500000000;
        internal long MaxWorkPerTriangle = 20000;
        /// <summary> 1: everything runs on the calling thread. 0: on all cores. Another number: as 0, with at most so many threads in each step of the improvement and the simplification. The result is the same bit for bit </summary>
        public int MaxThreads = 0;

        /// <summary> as in MeshTetrahedralization: the largest volume error of a Success as a fraction of the input's volume; 0 or less, NaN or infinity = no limit </summary>
        public double MaxVolumeError = 0.05;
        /// <summary> as in MeshTetrahedralization: a Success has the through holes and the separate parts of the input. Unlike there, parts and hollow spaces smaller than 1 % of the diagonal may be missing or added (see above) if RequireSameSolid is on </summary>
        public bool RequireSameTopology = true;
        /// <summary> as in MeshTetrahedralization: the same where faces of the input cross, compared with the exact solid of the input </summary>
        public bool RequireSameSolid = true;
        /// <summary> as in MeshTetrahedralization: the largest distance between the whole surfaces, both ways, over the bounding box diagonal; 0 or less, NaN or infinity = no limit </summary>
        public double MaxWholeDistance = 0.02;

        public Func<bool> CancelF = NeverCancel;
        static readonly Func<bool> NeverCancel = () => false;

        /// <summary>
        /// Success; InputNotSupported (no triangles, a coordinate that is not finite, an open surface, no volume, or an ambiguous closed-shell orientation); InputNotFollowed (a limit on the shape is missed: Result has the tets, Error says why); TetsTooFlat (Result has the
        /// tets); WorkLimitReached and Cancelled (no Result)
        /// </summary>
        public MeshTetrahedralization.TetStatus Status { get; private set; }
        /// <summary> why it is no Success; null for one </summary>
        public string Error { get; private set; }
        public TetMesh3 Result { get; private set; }
        /// <summary> how far Result is from the input; null without a Result </summary>
        public TetMeshFidelity Fidelity { get; private set; }
        /// <summary> the angles of Result; null without one </summary>
        public TetQualityStatistics Quality { get; private set; }
        /// <summary> the tolerance of Result as a fraction of the diagonal: Tolerance, or half of it after a second try </summary>
        public double UsedTolerance { get; private set; }
        /// <summary>
        /// of the try that gave Result: surface_triangles (inserted), never_inserted, tets_inserted (after the insertion), improve_rounds, thin_places_lost, triangles_turned (of a closed shell with two orientations),
        /// small_parts_input, small_parts, small_hollows_input, small_hollows (of the input and of Result: smaller than 1 % of the diagonal or thinner than 0.01 %, hollow spaces 0.2 %; missing if the shapes were not compared);
        /// tries, and work (of all tries, see MaxWork)
        /// </summary>
        public Dictionary<string, long> Counts { get; private set; } = new Dictionary<string, long>();

        /// <summary>
        /// whether Result has as many small parts and small hollow spaces as the input (the four numbers small_* of Counts). false: some were lost, added or joined to a part that they touch, which no limit asks about, so a Success
        /// can have it. It compares numbers, so one lost and another added are not seen, and one right at the limit of 1 % can count as small on one side only. null: no Result, or not compared (RequireSameSolid is
        /// off, or the exact solid could not be computed)
        /// </summary>
        public bool? SmallPartsKept { get; private set; }

        public MeshEnvelopeTetrahedralization(DMesh3 mesh) { Mesh = mesh; }

        // of one try
        EnvelopeTetComplex M; DMesh3 input, S, Plain; double diagonal, eps, tolerance; int exponent; EnvelopeWork work; Dictionary<string, long> counts;
        TetInputStructures shared; DMesh3 solid;        // (of the input, for one Compute; solid: the input, with its edges joined if they were not)
        bool several; readonly List<ISideWork> beside = new List<ISideWork>(); SideWork<DMesh3[]> sidesBeside; SideWork<(DMesh3 Solid, string Why)> solidBeside; SideWork<EnvelopeInput> askedBeside;        // (work on the input that runs while it is simplified)

        /// <summary> (tests) the surface after every run of the first stage; the input and its simplified copy with the tolerance, in their common frame; the improver after the repair of the border and at the end; the tets of the whole box after the insertion and after the improvement; and other tets in place of the result, before they are judged </summary>
        internal Action<DMesh3, double> QuadricsForTest; internal Action<DMesh3, DMesh3, double> SimplifiedForTest; internal Action<EnvelopeTetImprover> RepairedForTest, ImproverForTest;
        internal Action<EnvelopeTetComplex> InsertedForTest, ImprovedForTest; internal Func<TetMesh3, TetMesh3> TamperForTest;

        // what a finished try leaves
        sealed class Try
        {
            public MeshTetrahedralization.TetStatus Status; public string Error; public TetMesh3 Result; public TetMeshFidelity Fidelity; public TetQualityStatistics Quality; public double Tolerance; public Dictionary<string, long> Counts;
            public bool FinerMayHelp;
        }

        bool nestedOrientationRefused;
        internal bool NestedShellOrientationRefused => nestedOrientationRefused;

        /// <summary> true with Status Success </summary>
        public bool Compute()
        {
            Result = null; Fidelity = null; Quality = null; Error = null; UsedTolerance = 0; SmallPartsKept = null; Counts = new Dictionary<string, long>(); shared = new TetInputStructures(); nestedOrientationRefused = false;
            bool serial = gParallel.SerialOnThisThread; if (MaxThreads == 1) gParallel.SerialOnThisThread = true;
            several = !gParallel.SerialOnThisThread && Environment.ProcessorCount > 1;
            try {
                string unfit = NotSupported(); if (unfit != null) { Status = MeshTetrahedralization.TetStatus.InputNotSupported; Error = unfit; return false; }
                solid = Mesh; if (!Mesh.IsClosed()) { var m = new DMesh3(Mesh, true); new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply(); solid = new DMesh3(m, true); }
                Try t = Run(Tolerance); long done = work.Done; int tries = 1;
                if (RetryFiner && t.FinerMayHelp) {
                    Try finer = Run(Tolerance / 2); done += work.Done; tries = 2;
                    if (finer.Status == MeshTetrahedralization.TetStatus.Success || finer.Status == MeshTetrahedralization.TetStatus.Cancelled) t = finer;       // (else the first one, with the reason why it was refused)
                }
                Status = t.Status; Error = t.Error; Result = t.Result; Fidelity = t.Fidelity; Quality = t.Quality; UsedTolerance = t.Result == null ? 0 : t.Tolerance; Counts = t.Counts; Counts["tries"] = tries; Counts["work"] = done;
                if (Counts.TryGetValue("small_parts", out long parts)) SmallPartsKept = parts == Counts["small_parts_input"] && Counts["small_hollows"] == Counts["small_hollows_input"];
                return Status == MeshTetrahedralization.TetStatus.Success;
            }
            finally {
                gParallel.SerialOnThisThread = serial; foreach (ISideWork w in beside) w.Stop(); beside.Clear(); sidesBeside = null; solidBeside = null; askedBeside = null;
                M = null; input = S = Plain = null; work = null; counts = null; shared = null; solid = null; solidsTaken = false;
            }
        }
        // what the checks at the end need of the input alone is found while it is simplified: on several cores the simplification uses one of them
        void StartSolids(bool counted)
        {
            if (!several || sidesBeside != null || solidBeside != null) return;       // (once for all tries)
            DMesh3 a = new DMesh3(solid), b = new DMesh3(solid);
            if (MeshTetrahedralization.LimitOn(MaxVolumeError)) sidesBeside = Beside(stopped => TetMeshFidelity.SidesOf(a, stopped));
            if (counted && (RequireSameSolid || MeshTetrahedralization.LimitOn(MaxWholeDistance))) solidBeside = Beside(stopped => TetMeshFidelity.SolidOf(b, stopped, out DMesh3 found, out string why) ? (found, why) : (null, why));
        }
        void TakeSolids()
        {
            if (sidesBeside != null && !solidsTaken) { if (!sidesBeside.Wait(Cancel, out DMesh3[] sides)) throw new EnvelopeStop(true, "cancelled"); shared.TakeSides(solid, sides); }
            if (solidBeside != null && !solidsTaken) { if (!solidBeside.Wait(Cancel, out (DMesh3 Solid, string Why) s)) throw new EnvelopeStop(true, "cancelled"); shared.TakeSolid(solid, s.Solid, s.Why); }
            solidsTaken = true;
        }
        bool solidsTaken;
        // runs beside what follows if there are several threads; stopped at the end of Compute at the latest
        SideWork<T> Beside<T>(Func<Func<bool>, T> f) { var w = new SideWork<T>(f); beside.Add(w); BesideForTest?.Invoke(w); return w; }
        internal Action<ISideWork> BesideForTest;

        string NotSupported()
        {
            if (Mesh == null || Mesh.TriangleCount == 0) return "the input has no triangles";
            foreach (int v in Mesh.VertexIndices()) if (!Mesh.GetVertex(v).IsFinite) return "a coordinate is not finite";
            double d = Mesh.GetBounds().DiagonalLength; if (!(d > 0) || double.IsInfinity(d)) return "the input has no size";
            if (!(Tolerance > 0 && Tolerance <= 0.1)) return "Tolerance has to be above 0 and at most 0.1";
            if (!(EdgeLength >= Tolerance && EdgeLength <= 1)) return "EdgeLength has to be at least Tolerance and at most 1";
            return null;
        }

        Try Run(double tol)
        {
            tolerance = tol; counts = new Dictionary<string, long>(); long most = MaxWork > 0 ? MaxWork + Math.Max(0, MaxWorkPerTriangle) * Mesh.TriangleCount : long.MaxValue;
            work = new EnvelopeWork(CancelF == NeverCancel ? null : CancelF, most);
            try { return Build(); }
            catch (EnvelopeStop e) { return new Try { Status = e.Cancelled ? MeshTetrahedralization.TetStatus.Cancelled : MeshTetrahedralization.TetStatus.WorkLimitReached, Error = e.Message, Counts = counts }; }
        }
        Try Build()
        {
            work.Ask();
            string unfit = Prepare(); if (unfit != null) return new Try { Status = MeshTetrahedralization.TetStatus.InputNotSupported, Error = unfit, Counts = counts };
            int[] sv = Background(); work.Ask();
            var ins = new EnvelopeSurfaceInserter(M, S, sv) { Delta = 1e-3 * eps, MinVol6 = 1e-24, MaxTets = MaxTets, Work = work };
            AxisAlignedBox3d box = S.GetBounds();
            ins.InsertAll(S.TriangleIndices().OrderBy(t => Morton(S.GetTriCentroid(t), box)).ThenBy(t => t));
            ins.DropFins();
            counts["surface_triangles"] = S.TriangleCount; counts["never_inserted"] = ins.NeverInserted.Count; counts["tets_inserted"] = M.Count;
            InsertedForTest?.Invoke(M); Label();
            EnvelopeInput asked; if (askedBeside == null) asked = new EnvelopeInput(input, eps); else if (!askedBeside.Wait(Cancel, out asked)) throw new EnvelopeStop(true, "cancelled");
            var guard = new EnvelopeThinGuard(M, asked, eps); work.Ask();
            var improver = new EnvelopeTetImprover(M, asked, eps, EdgeLength * diagonal) { MaxTets = MaxTets / 5, Work = work, Guard = guard, MaxThreads = MaxThreads };
            improver.Repair(0.2 * eps); RepairedForTest?.Invoke(improver); improver.Run();
            ImproverForTest?.Invoke(improver); ImprovedForTest?.Invoke(M); guard.Attach(3 * eps);
            counts["improve_rounds"] = improver.Rounds; counts["thin_places_lost"] = guard.Lost; int notCertified = improver.NotCertified();
            work.Ask();
            TetMesh3 r = Extract();
            return Judged(TamperForTest == null ? r : TamperForTest(r), guard.Lost, notCertified);
        }

        Try Judged(TetMesh3 r, int lostThin, int notCertified)
        {
            if (r.Tets.Count == 0) return new Try { Status = MeshTetrahedralization.TetStatus.InputNotSupported, Error = "the input encloses no volume", Counts = counts };
            string invalid = TetMeshQuality.NotValidReason(r); if (invalid != null) return new Try { Status = MeshTetrahedralization.TetStatus.SurfaceNotKept, Error = "the tets are not valid: " + invalid, Counts = counts };
            var t = new Try { Status = MeshTetrahedralization.TetStatus.Success, Result = r, Tolerance = tolerance, Counts = counts, Quality = TetMeshQuality.Measure(r) };
            // one meaning of "follows the input" for both classes
            var judge = new MeshTetrahedralization(solid) { MaxVolumeError = MaxVolumeError, RequireSameTopology = RequireSameTopology, RequireSameSolid = RequireSameSolid, MaxWholeDistance = MaxWholeDistance, CancelF = CancelF };
            TakeSolids(); if (!judge.JudgeOther(r, shared, several, out List<string> misses, out bool distance)) throw new EnvelopeStop(true, "cancelled");
            t.Fidelity = judge.Fidelity; CountSmall(t.Fidelity, r);
            string flat = t.Quality.MinDihedral.Worst >= 1 && t.Quality.MinDihedral.Worst1Percent >= 5 ? null : "the tets are too flat: smallest dihedral angle " + degrees(t.Quality.MinDihedral.Worst) + ", 1 % below " + degrees(t.Quality.MinDihedral.Worst1Percent);
            if (lostThin > 0) misses.Add("the rim of a thin wall or gap is lost at " + lostThin + " places");
            if (notCertified > 0) misses.Add("the border is not shown to be within the tolerance at " + notCertified + " triangles");
            // (a smaller tolerance brings no lost sheet back, and is as hard to keep)
            bool volumeInReach = !(MaxVolumeError > 0) || double.IsInfinity(MaxVolumeError) || t.Fidelity.VolumeError <= 2 * MaxVolumeError;
            t.FinerMayHelp = misses.Count > (distance ? 1 : 0) + (notCertified > 0 ? 1 : 0) && volumeInReach;
            if (misses.Count > 0) { t.Status = MeshTetrahedralization.TetStatus.InputNotFollowed; t.Error = "the tets do not follow the input: " + string.Join("; ", misses) + (flat != null ? "; " + flat : ""); }
            else if (flat != null) { t.Status = MeshTetrahedralization.TetStatus.TetsTooFlat; t.Error = flat; }
            return t;
        }
        // what no limit on the shape asks for: parts and hollow spaces that the comparison leaves out as too small or too thin
        void CountSmall(TetMeshFidelity f, TetMesh3 r)
        {
            TetMeshFidelity.Shells? want = f.InputShells, got = f.ResultShells;
            if (want == null && f.SolidTopology != TetMeshFidelity.TopologyResult.NotComparable) {      // (one shell that crosses nothing: told apart without its counts)
                double size = solid.GetBounds().DiagonalLength; want = TetMeshFidelity.count_shells(solid, size); got = TetMeshFidelity.count_shells(r.ToSurfaceMesh(), size);
            }
            if (want == null || got == null) return;
            counts["small_parts_input"] = want.Value.ThinParts; counts["small_parts"] = got.Value.ThinParts; counts["small_hollows_input"] = want.Value.ThinHollows; counts["small_hollows"] = got.Value.ThinHollows;
        }
        static string degrees(double x) { return x.ToString("0.##", System.Globalization.CultureInfo.InvariantCulture) + " degrees"; }
    }
}
