using System;

namespace g3
{
    public static partial class GuardedRemesh
    {
        /// <summary>
        /// Remeshes mesh in place to targetEdgeLength with the recipe that kept thin walls best in the measurements (#3454): the shape of the input is
        /// the projection target, borders and edges sharper than <paramref name="creaseAngle"/> degrees are held (MeshConstraintUtil.PreserveBoundaryAndFeatures),
        /// Remesher.KeepNarrowGaps is on, smoothing speed 0.5, and <see cref="Run(DMesh3, Func{DMesh3, Remesher}, Action{Remesher}, int)"/>
        /// removes crossings that the input did not have. A plain Remesher without held edges eats walls thinner than the edge length away from their rims.
        /// Check <paramref name="report"/>.Loss: round struts and pins thinner than an edge have no sharp edge to hold and can still lose volume. SurfaceLost
        /// is set above 25 % only; the numbers are in VolumeRatio (closed meshes), WorstPartVolumeRatio (closed parts) and WorstPartAreaRatio (open parts). Use a
        /// shorter edge length for those. An empty mesh stays empty.
        /// </summary>
        /// <param name="targetEdgeLength">finite and above 0, else ArgumentOutOfRangeException</param>
        /// <param name="report">the marks of the result: what it lost, and what the guard did</param>
        /// <param name="passes">at least 1; 7 suits a target near the edge length of the input</param>
        /// <param name="creaseAngle">degrees, 0 to 180</param>
        public static GuardedRemeshStatus Remesh(DMesh3 mesh, double targetEdgeLength, out GuardedRemeshReport report, int passes = 7, double creaseAngle = 30)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (!(targetEdgeLength > 0) || double.IsInfinity(targetEdgeLength))
                throw new ArgumentOutOfRangeException(nameof(targetEdgeLength), "must be finite and > 0");
            if (passes < 1)
                throw new ArgumentOutOfRangeException(nameof(passes), "must be at least 1");
            if (!(creaseAngle >= 0 && creaseAngle <= 180))
                throw new ArgumentOutOfRangeException(nameof(creaseAngle), "must be between 0 and 180");
            IProjectionTarget target = MeshProjectionTarget.Auto(mesh);
            Remesher make(DMesh3 m) {
                var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepNarrowGaps = true };
                r.SetProjectionTarget(target);
                MeshConstraintUtil.PreserveBoundaryAndFeatures(r, creaseAngle);
                r.SetTargetEdgeLength(targetEdgeLength);
                return r;
            }
            void run(Remesher r) {
                for (int k = 0; k < passes; ++k)
                    r.BasicRemeshPass();
            }
            return Run(mesh, make, run, 0, DefaultMaxRerunWork, out long _, out report);
        }
    }
}
