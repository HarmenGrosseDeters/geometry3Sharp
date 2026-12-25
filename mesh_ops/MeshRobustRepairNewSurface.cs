using g3;

namespace gs
{
    // NewSurfaceFallback (#1786): a repair that keeps the surface of its input
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// Default true: where the exact stages (the repair, the exact resolve) give no clean result, the solidify and the alpha wrap make a new surface around the solid, which moves all of it a little and
        /// closes every opening by a guess. False: they are not tried, the repair is refused with NewSurfaceNeeded (Mesh stays as the exact stages left it). A result that needs neither
        /// is the same bit for bit. Only the wall of a hollow space inside the solid, repaired by itself and put back, may still come from a solidify
        /// </summary>
        public bool NewSurfaceFallback = true;

        /// <summary> how ResultReason starts for a repair that only a new surface could give (NewSurfaceFallback false); the reason of the exact stages follows </summary>
        public const string NewSurfaceNeeded = "the exact repair gives no clean solid, and a new surface is not allowed (NewSurfaceFallback)";

<<<<<<< HEAD
        // apply_core stopped where the solidify would start
=======
        // apply_core stopped where the solidify would start, because of NewSurfaceFallback
>>>>>>> 2a3f257a649e57f9918da47bd32ee07fcff34ce2
        bool stoppedBeforeNewSurface;

        // after apply_reported and its completion: a refusal without a reason of its own gets one
        void name_new_surface_needed()
        {
<<<<<<< HEAD
            if (stoppedBeforeNewSurface && ResultReason == "not repaired")
=======
            if (ResultReason == "not repaired" && CancelF() == false)
>>>>>>> 2a3f257a649e57f9918da47bd32ee07fcff34ce2
                ResultReason = NewSurfaceNeeded + (ExactResolveReason != "" ? ": " + ExactResolveReason : FallbackReason != "" ? ": " + FallbackReason : "");
        }
    }
}
