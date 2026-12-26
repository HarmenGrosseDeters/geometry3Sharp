using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_02b_CurveDeformerPlanarCurve
    {
        // Call chain of M5-02: LaplacianCurveDeformer.SolveMultipleRHS solves the same system as SolveMultipleCG (Solve()
        // takes one below 10000 vertices, the other above), so a curve in the plane x = 0 gives the same positions.
        [Fact]
        public void CurveInPlaneXZero_BothSolversAgree()
        {
            DCurve3 curve = new DCurve3() { Closed = false };
            for (int i = 0; i < 40; ++i)
                curve.AppendVertex(new Vector3d(0, i, Math.Sin(i * 0.3)));
            Func<LaplacianCurveDeformer> make = () => {
                var d = new LaplacianCurveDeformer(curve);
                d.SetConstraint(0, curve[0], 10);
                d.SetConstraint(39, curve[39] + new Vector3d(0, 0, 5), 10);
                d.Initialize();
                return d;
            };
            var single = new Vector3d[40];
            var multi = new Vector3d[40];
            Assert.True(make().SolveMultipleCG(single));
            Assert.True(make().SolveMultipleRHS(multi), "SolveMultipleRHS did not converge");
            for (int i = 0; i < 40; ++i)
                Assert.True(single[i].Distance(multi[i]) < 1e-4, i + ": " + single[i] + " / " + multi[i]);
        }
    }
}
