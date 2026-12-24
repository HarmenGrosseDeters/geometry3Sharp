using System;
using g3;

namespace gs
{
    // the final improvement towards a larger angle (docs/guides/meshing-2d-and-tet.md, #2964)
    public partial class MeshTetrahedralization
    {
        /// <summary>
        /// above SliverDihedralDegrees: the finished tets are improved once more, until no dihedral angle is below this many degrees (15 suits most inputs, for about 10 % more time).
        /// The new tets are used only if their smallest angle is not smaller and they meet every limit on the input (MaxVolumeError, MaxRelativeDistance, RequireSameTopology), else the tets before
        /// stay: Counts["final_angle"] is 1 or 0, and absent if this step did not run. Unlike a larger SliverDihedralDegrees it cannot turn a success into a failure and changes neither the refinement nor the
        /// finer tries. It does not run where the first improvement missed SliverDihedralDegrees, without Improve, or on tets that keep the input surface
        /// (KeepInputSurface, a used SurfaceTolerance). Targets.WorstMinDihedral has the angle reached.
        /// The price: the improver works for the dihedral angles only, so more tets miss MaxRadiusEdgeRatio (Targets.TetsAboveRadiusEdge; on generated solids about 30 % more). Above about 25 degrees
        /// the time grows steeply (at 36 degrees some small meshes ran 200 times as long): set MaxImproveVisitsPerVertex there. 0 = off
        /// </summary>
        public double FinalDihedralDegrees = 0;

        // false: cancelled (the tets before stay)
        bool ImproveFinalAngle()
        {
            if (!(SliverDihedralDegrees > 0) || !Improve || KeepInputSurface || Result == null) return true;
            // (where the first improvement missed its own target, this one would only work long on the same tets)
            if (!Targets.MinDihedralMet || !(FinalDihedralDegrees > Targets.WorstMinDihedral)) return true;
            var before = new Attempt(this);
            bool cancelled() { before.Restore(this); Status = TetStatus.Cancelled; return false; }
            TetMeshImprover imp = Improver(FinalDihedralDegrees);
            imp.Run();
            if (CancelF()) return cancelled();
            Result = imp.Result();
            Targets = TetMeshQuality.CheckTargets(Result, SliverDihedralDegrees, MaxRadiusEdgeRatio);
            Fidelity = TetMeshFidelity.Measure(Result, Mesh, shared); Fidelity.InputCrosses = before.Fidelity.InputCrosses;
            if (LimitsOnTheInput && !Judge()) return cancelled();
            bool better = Targets.WorstMinDihedral >= before.Targets.WorstMinDihedral && Misses(Fidelity).Count == 0;
            if (!better) before.Restore(this);
            Counts["final_angle"] = better ? 1 : 0;
            return true;
        }
    }
}
