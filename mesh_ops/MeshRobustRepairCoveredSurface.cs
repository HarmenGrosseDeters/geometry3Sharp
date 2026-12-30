using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface, after an alpha wrap: the share of the input's surface, of what one can see of it from outside, that the wrap closed over (MeshAlphaWrap.LostSurfaceShare says how it is measured), eg narrow grooves.
        /// Counted is what lies farther than the alpha of the wrap from the result, so not what it rounds in inner corners of a right angle: LostSurfaceShare does not see it, since the result's solid is there. ResultLosses has NarrowSpace from SmallLossMarkShare on. A mark only. NaN where it was not measured: the result is no alpha wrap, was refused or has the mark already, or a cancel ended it
        /// </summary>
        public double CoveredSurfaceShare { get; private set; } = double.NaN;

        // (AlphaWrap is in the caller's units again)
        void mark_covered_surface(DMesh3 given)
        {
            phase_timer.Restart();
            int threads = WrapMaxThreads > 0 ? WrapMaxThreads : System.Threading.Thread.CurrentThread.IsThreadPoolThread ? 1 : System.Environment.ProcessorCount;
            // (at the floor of a wide groove the wrap stays up to 0.9 to 1 alpha away from the corners)
            using (WorkerTeam team = threads > 1 ? new WorkerTeam(threads) : null)
                CoveredSurfaceShare = AlphaWrapLostSurface.Share(given, Mesh, AlphaWrap.UsedAlpha, team, CancelF);
            if (CoveredSurfaceShare > SmallLossMarkShare)
                ResultLosses |= Losses.NarrowSpace;
            end_phase("covered_surface");
        }
    }
}
