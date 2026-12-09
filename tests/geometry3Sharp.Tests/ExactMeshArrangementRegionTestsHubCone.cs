using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2492: a cone over a regular v-gon (apex and base centre of degree v) with a small box around its apex, the hub point of the
    /// stratified benchmark (synth-strata). The base is one plane of v triangles, so the pair search takes the linear coplanar path
    /// (find_intersections_linear), whose same-mesh self-join paired the v side triangles of the apex by their boxes (all contain the
    /// apex: about v^2 / 2 pairs) and queried the base for each side triangle by its whole box (all v base triangles at the axis). The
    /// union took 70 s at v = 16384. The class name starts with ExactMeshArrangementRegionTests, so that the Stryker shard of
    /// ExactMeshArrangementRegions.cs runs it. (Only API of the base, so that the test runs against it: there it fails.)
    /// </summary>
    public class ExactMeshArrangementRegionTestsHubCone
    {
        // (the trigonometry is PortableMath's, so the mesh is the same on every platform)
        internal static DMesh3 Cone(int v)
        {
            var m = new DMesh3();
            int apex = m.AppendVertex(new Vector3d(0, 0, 1)), centre = m.AppendVertex(new Vector3d(0, 0, 0));
            var rim = new int[v];
            for (int i = 0; i < v; ++i)
                rim[i] = m.AppendVertex(new Vector3d(PortableMath.Cos(2 * Math.PI * i / v), PortableMath.Sin(2 * Math.PI * i / v), 0));
            for (int i = 0; i < v; ++i) {
                m.AppendTriangle(apex, rim[i], rim[(i + 1) % v]);
                m.AppendTriangle(centre, rim[(i + 1) % v], rim[i]);
            }
            return m;
        }

        internal static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
            new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)), new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)))
            }.Generate().MakeDMesh();

        internal static ExactMeshArrangement Arrange(List<DMesh3> meshes)
        {
            var arr = new ExactMeshArrangement(meshes) { SelfIntersections = true, RegionClipping = true, KeepCandidatePairs = true };
            arr.Compute();
            return arr;
        }

        // the hub point at v = 8192 (32 k triangles; the family's largest, 16384, takes 3.3 s here, too close to the 5 s of a test on
        // a slower runner): the linear path joins the side star by its hub; the pairs are the side triangles' crossings with the box
        // (the cone's own triangles only touch: no same-mesh pair). Before #2492 the pair search alone took about 12 s here
        [Fact]
        public void TheLinearPath_JoinsTheSideStarByItsHub_AtDegree8192()
        {
            const int v = 8192;
            ExactMeshArrangement arr = Arrange(new List<DMesh3> { Cone(v), Box(-0.1, -0.1, 0.9, 0.1, 0.1, 1.1) });
            Assert.True(arr.UsedLinearCoplanarPairs);
            Assert.Equal(1, arr.SelfJoinHubs);
            Assert.Equal(0, arr.SelfJoinStarsAllPairs);
            Assert.Equal(0, arr.SelfIntersectingPairs);
            Assert.Equal(arr.CandidatePairList.Count, arr.CandidatePairList.Distinct().Count());
            Assert.True(arr.CandidatePairList.Count >= v, $"{arr.CandidatePairList.Count} pairs");
        }
    }
}
