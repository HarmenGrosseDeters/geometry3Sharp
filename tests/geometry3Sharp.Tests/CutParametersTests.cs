using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The parameters that cuts pass to SplitEdge and PokeTriangle (apart from CutAttributeTests, which must compile against
    /// the base library for the "New tests on base" check).
    /// </summary>
    public class CutParametersTests
    {
        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-200)]
        [InlineData(1e200)]
        public void CutParameters_AreScaleFree_AndDegenerateInputGivesTheMiddle(double s)
        {
            Vector3d a = new Vector3d(1, 2, 3) * s, b = new Vector3d(5, 2, 3) * s, c = new Vector3d(1, 6, 3) * s;
            Assert.Equal(0.25, CutParameters.OnEdge(a, b, new Vector3d(2, 2, 3) * s), 12);
            Assert.Equal(0.0, CutParameters.OnEdge(a, b, new Vector3d(-2, 2, 3) * s));
            Assert.Equal(1.0, CutParameters.OnEdge(a, b, new Vector3d(9, 2, 3) * s));
            Assert.Equal(0.5, CutParameters.OnEdge(a, a, b));
            Vector3d w = CutParameters.InTriangle(a, b, c, new Vector3d(2, 4, 3) * s);
            Assert.True(w.EpsilonEqual(new Vector3d(0.25, 0.25, 0.5), 1e-12), w.ToString());
            Assert.Equal(Vector3d.One / 3.0, CutParameters.InTriangle(a, b, b, c));
            Assert.Equal(Vector3d.One / 3.0, CutParameters.InTriangle(a, a, a, c));
            // outside the triangle: clamped to weights that sum to 1
            w = CutParameters.InTriangle(a, b, c, new Vector3d(9, 2, 3) * s);
            Assert.True(w.x >= 0 && w.y >= 0 && w.z >= 0);
            Assert.Equal(1.0, w.x + w.y + w.z, 12);
        }
    }
}
