using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// RemesherPro and RegionRemesher keep the shape of a mesh with their defaults, as Remesher does (#4607). Without SeparateSweeps and KeepNarrowGaps they ate
    /// thin and bent parts away, closed ones too, and nothing told the caller
    /// </summary>
    public class RemesherSubclassRulesTests
    {
        static DMesh3 Plate(double thickness)
        {
            return new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(12, 12, thickness / 2)), EdgeVertices = 24, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        // the part of the volume that is left. Region: the half with x under 0
        static double Kept(string kind, DMesh3 input, double edge, Action<Remesher> set = null)
        {
            var m = new DMesh3(input);
            Remesher r = kind == "region" ? new RegionRemesher(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t).x < 0).ToArray()) : new RemesherPro(m);
            r.SetTargetEdgeLength(edge);
            set?.Invoke(r);
            if (r is RemesherPro pro) {
                if (kind == "sharp") {
                    r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                    pro.SharpEdgeReprojectionRemesh(10, 5);
                } else
                    pro.FastestRemesh();
            } else {
                for (int k = 0; k < 7; ++k) r.BasicRemeshPass();
                Assert.True(((RegionRemesher)r).BackPropropagate());
            }
            Assert.True(m.IsClosed());
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            return Volume(m) / Volume(input);
        }

        [Theory]
        [InlineData("pro", 2, 1.0)]
        [InlineData("pro", 1, 1.0)]
        [InlineData("pro", 2, 1.5)]
        [InlineData("region", 2, 1.0)]
        [InlineData("region", 1, 1.0)]
        [InlineData("region", 2, 1.5)]
        public void AThinPlateKeepsItsVolume(string kind, double thickness, double edge)
        {
            DMesh3 plate = Plate(thickness);
            double now = Kept(kind, plate, edge), old = Kept(kind, plate, edge, r => r.SeparateSweeps = r.KeepNarrowGaps = false);
            Assert.True(now > 0.94, $"now {now:F4} old {old:F4}");
            Assert.True(1 - now < 0.5 * (1 - old), $"now {now:F4} old {old:F4}");
        }

        [Fact]
        public void QuickRemeshKeepsAThinPlate()
        {
            DMesh3 plate = Plate(1), m = new DMesh3(plate);
            RegionRemesher.QuickRemesh(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t).x < 0).ToArray(), 1.0, 0.5, 7, null);
            Assert.InRange(Volume(m) / Volume(plate), 0.94, 1.0001);
        }

        // the recipe of the guide for a noisy mesh: the rules keep noise, so LaplacianMeshSmoother takes it out afterwards. Nearly as smooth as with the old rules, and closer to the truth
        [Theory]
        [InlineData("pro")]
        [InlineData("region")]
        public void ANoisyBallIsSmoothedAfterwards(string kind)
        {
            const double radius = 10, edge = 1;
            DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 16, NoSharedVertices = false }.Generate().MakeDMesh(), noisy = new DMesh3(ball);
            var rnd = new Random(4607);
            foreach (int v in ball.VertexIndices())
                noisy.SetVertex(v, ball.GetVertex(v) * (1 + 0.3 * (rnd.NextDouble() - 0.5) * edge / radius));

            // mean angle in degrees between the triangles and the ball
            double Rough(DMesh3 m) => m.TriangleIndices().Average(t => Vector3d.AngleD(m.GetTriNormal(t), m.GetTriCentroid(t).Normalized));
            DMesh3 Remeshed(DMesh3 input, bool rules)
            {
                var m = new DMesh3(input);
                Remesher r = kind == "region" ? new RegionRemesher(m, m.TriangleIndices().ToArray()) : new RemesherPro(m);
                if (!rules) r.SeparateSweeps = r.KeepNarrowGaps = false;
                r.SetTargetEdgeLength(edge);
                if (r is RemesherPro pro) pro.FastestRemesh();
                else { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); Assert.True(((RegionRemesher)r).BackPropropagate()); }
                return m;
            }

            DMesh3 old = Remeshed(noisy, false), kept = Remeshed(noisy, true), smooth = new DMesh3(kept);
            var smoother = new LaplacianMeshSmoother(smooth);
            foreach (int v in smooth.VertexIndices()) smoother.SetConstraint(v, smooth.GetVertex(v), 0.5);
            Assert.True(smoother.SolveAndUpdateMesh());

            string all = $"noisy {Rough(noisy):F2} old {Rough(old):F2} kept {Rough(kept):F2} smoothed after {Rough(smooth):F2}; volume old {Volume(old) / Volume(ball):F4} after {Volume(smooth) / Volume(ball):F4}";
            Assert.True(Rough(kept) > 0.7 * Rough(noisy), all);
            Assert.True(Rough(smooth) < 0.4 * Rough(noisy) && Rough(smooth) < 1.6 * Rough(old), all);
            Assert.True(Math.Abs(1 - Volume(smooth) / Volume(ball)) < 0.5 * Math.Abs(1 - Volume(old) / Volume(ball)), all);
        }

        // the same for a region: RegionSmooth leaves everything outside of it alone
        [Fact]
        public void ANoisyRegionIsSmoothedWithoutTheRest()
        {
            const double radius = 10, edge = 1;
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 16, NoSharedVertices = false }.Generate().MakeDMesh();
            var rnd = new Random(4611);
            foreach (int v in mesh.VertexIndices().ToArray())
                mesh.SetVertex(v, mesh.GetVertex(v) * (1 + 0.3 * (rnd.NextDouble() - 0.5) * edge / radius));

            var r = new RegionRemesher(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriCentroid(t).x < 0).ToArray());
            r.SetTargetEdgeLength(edge);
            for (int k = 0; k < 7; ++k) r.BasicRemeshPass();
            Assert.True(r.BackPropropagate());

            int[] region = r.CurrentBaseTriangles;
            var inside = region.ToHashSet();
            double Rough() => region.Average(t => Vector3d.AngleD(mesh.GetTriNormal(t), mesh.GetTriCentroid(t).Normalized));
            var held = mesh.VertexIndices().Where(v => mesh.VtxTrianglesItr(v).Any(t => !inside.Contains(t))).ToDictionary(v => v, v => mesh.GetVertex(v));
            double before = Rough();
            LaplacianMeshSmoother.RegionSmooth(mesh, region, 2, 0, false, 10, 0.5);
            Assert.True(Rough() < 0.6 * before, $"{before:F2} to {Rough():F2}");
            Assert.All(held, h => Assert.Equal(h.Value, mesh.GetVertex(h.Key)));
            Assert.True(mesh.IsClosed());
        }
    }
}
