using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshStarIntersections_Tests
    {
        [Fact]
        public void WedgeInterval_SameAzimuthAtCut_DoesNotWrapToFullCircle()
        {
            Vector3d e1, e2;
            gs.MeshStarIntersections.Basis(Vector3d.AxisZ, out e1, out e2);
            Vector3d qa = new Vector3d(0.0, -1.0, -1.0);
            Vector3d qb = new Vector3d(0.0, -1.0, 1.0);

            double lo, hi;
            bool ok = gs.MeshStarIntersections.WedgeInterval(qa, qb, e1, e2, out lo, out hi);

            Assert.True(ok);
            Assert.True(hi < lo + 2.0 * Math.PI);
            Assert.True(hi - lo < 1e-12);
        }

        [Fact]
        public void BoundOf_ZeroAxis_MatchesBasisFallback()
        {
            double u = 1.1102230246251565e-16;
            double gamma4 = 4.0 * u / (1.0 - 4.0 * u);
            double expected = 1.5 * 1.001 * gamma4 + gs.MeshStarIntersections.AtanError;

            double actual = gs.MeshStarIntersections.BoundOf(Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), Vector3d.Zero);

            Assert.False(double.IsNaN(actual));
            Assert.True(Math.Abs(actual - expected) < 1e-17);
        }
    }
}
