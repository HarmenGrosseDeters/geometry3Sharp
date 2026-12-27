using System;
using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// 3D parametric spline construction (<see cref="NURBSCurve3"/>, <see cref="CatmullRomCurve3"/>)
    /// and twist-free watertight rail sweeps (<see cref="RailSweepGenerator"/>).
    /// </summary>
    public static class RailSweepExample
    {
        /// <summary>
        /// Sweeps a hollow square-with-hole cross-section along a 3D centripetal Catmull-Rom S-curve
        /// with an inflection point using Rotation Minimizing Frames and watertight end caps.
        /// </summary>
        public static RailSweepResult SweepHollowChannel()
        {
            var outer = Polygon2d.MakeRectangle(Vector2d.Zero, 0.8, 0.8);
            var hole = Polygon2d.MakeRectangle(Vector2d.Zero, 0.4, 0.4);
            hole.Reverse();
            var profile = new GeneralPolygon2d(outer);
            profile.AddHole(hole);

            var railCurve = new CatmullRomCurve3(new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.0, 2.0, 1.5),
                new Vector3d(1.5, 4.0, 0.5),
                new Vector3d(1.5, 6.0, -1.5),
                new Vector3d(0.0, 8.0, 0.0)
            }, closed: false, CatmullRomParameterization.Centripetal);

            var sweep = new RailSweepGenerator {
                Profile = profile,
                FrameMode = RailFrameMode.RotationMinimizing,
                Capped = true,
                SmoothNormals = true,
                EnableUVs = true,
                VerifyClean = true
            };
            sweep.SetRail(railCurve, sampleCount: 48);
            return sweep.Compute();
        }

        /// <summary>
        /// Sweeps a polygonal profile along a periodic closed cubic <see cref="NURBSCurve3"/> loop
        /// with smooth residual loop-twist closure.
        /// </summary>
        public static RailSweepResult SweepClosedNurbsLoop()
        {
            var controlPoints = new[] {
                new Vector3d( 4.0,  0.0,  0.6),
                new Vector3d( 2.0,  3.5, -0.6),
                new Vector3d(-2.0,  3.5,  0.6),
                new Vector3d(-4.0,  0.0, -0.6),
                new Vector3d(-2.0, -3.5,  0.6),
                new Vector3d( 2.0, -3.5, -0.6)
            };
            NURBSCurve3 loop = NURBSCurve3.CreatePeriodicClosed(degree: 3, controlPoints);
            Polygon2d profile = Polygon2d.MakeCircle(0.35, 12);

            var sweep = new RailSweepGenerator {
                FrameMode = RailFrameMode.RotationMinimizing,
                CloseLoopTwist = true,
                VerifyClean = true
            };
            sweep.SetProfile(profile);
            sweep.SetRail(loop, sampleCount: 64);
            return sweep.Compute();
        }
    }
}
