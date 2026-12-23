using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Auto = gs.SolidBooleanPipeline.AutomaticStepModes;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The pair of SolidBooleanPipelineGridAfterRoundingTests whose rounding was refused without a grid: the last run of the pipeline (ConflictSearch) repairs it
    /// with the joint sample of the rounding repair (#2978), on the inputs as they are. The default still answers the refusal with the grid first.
    /// </summary>
    public class SolidBooleanPipelineFragmentRepairedTests
    {
        const ExactMeshBoolean.Operations D = ExactMeshBoolean.Operations.Difference;
        const double Bound = 1.5e-4;        // of the repair here: 1.49e-4
        const int HoleTriangle = 11;

        static List<DMesh3> Fragment() => SolidBooleanPipelineInputGridTests.Fragment();

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static string Names(SolidBooleanPipeline p) => string.Join(",", p.Report.Route.Select(s => s.Name + ":" + s.Input));

        // the result is a clean solid, it does not overlap itself, its volume is that of the exact difference, and no vertex is farther than the bound from the inputs
        static void AssertRight(DMesh3 r, List<DMesh3> inputs)
        {
            Assert.True(r.IsClosed());
            Assert.True(Invariance.AllFinite(r));
            Assert.True(r.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
            var loose = new ExactMeshBoolean(Fragment(), D);
            Assert.True(loose.Compute());
            double area = MeshMeasurements.VolumeArea(loose.Result, loose.Result.TriangleIndices(), loose.Result.GetVertex).y;
            Assert.InRange(Volume(r), Volume(loose.Result) - 1e-5 * area, Volume(loose.Result) + 1e-5 * area);
            // the exact union with itself has the same volume: no part is covered twice or inside out
            var self = new ExactMeshBoolean(new List<DMesh3> { r, new DMesh3(r) }, ExactMeshBoolean.Operations.Union);
            Assert.True(self.Compute());
            Assert.InRange(Volume(self.Result), Volume(r) - 1e-7, Volume(r) + 1e-7);
            var trees = inputs.Select(m => new DMeshAABBTree3(m, true)).ToList();
            foreach (Vector3d v in r.Vertices())
                Assert.True(trees.Min(t => MeshQueries.TriangleDistance(t.Mesh, t.FindNearestTriangle(v), v).DistanceSquared) <= Bound * Bound);
        }

        [Fact]
        public void WithoutTheGrid_TheLastRunRepairsIt_AndTheResultIsRight()
        {
            foreach (Auto mode in new[] { Auto.None, (Auto)2 }) {
                var p = new SolidBooleanPipeline(Fragment(), D) { AutomaticSteps = mode };
                Assert.True(p.Compute(), p.Error);
                Assert.Equal("ConflictSearch:-1", Names(p));
                Assert.Equal(0, p.Report.InputSnappedVertices);
                Assert.True(p.Report.Clean, p.Report.NotCleanReason);
                AssertRight(p.Result, Fragment());
                DMesh3 first = p.Result;
                Assert.True(p.Compute(), p.Error);
                Assert.Equal("", Invariance.Difference(first, p.Result));
            }
        }

        [Fact]
        public void WithAToolThatTheRepairCloses_TheLastRunRepairsIt_AndTheResultIsRight()
        {
            List<DMesh3> f = Fragment();
            f[1].RemoveTriangle(HoleTriangle);
            var p = new SolidBooleanPipeline(f, D) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair, AutomaticSteps = Auto.None };
            Assert.True(p.Compute(), p.Error);
            Assert.Contains("ConflictSearch:-1", Names(p));
            AssertRight(p.Result, Fragment());
        }

        [Fact]
        public void InEveryExactFrame_TheResultIsTheSameBitForBit()
        {
            var reference = new SolidBooleanPipeline(Fragment(), D) { AutomaticSteps = Auto.None };
            Assert.True(reference.Compute(), reference.Error);
            foreach (Similarity s in Similarity.All()) {
                var p = new SolidBooleanPipeline(Fragment().Select(m => Invariance.Transformed(m, s)).ToList(), D) { AutomaticSteps = Auto.None };
                bool done = p.Compute();
                if (s.IsExact) {
                    Assert.True(done, s.Name + ": " + p.Error);
                    Assert.Equal("ConflictSearch:-1", Names(p));
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(p.Result, s)));
                } else if (done) {      // (the other frames round to other doubles: a success is a right solid)
                    double scale = s.Scale * s.Scale * s.Scale;
                    Assert.True(p.Result.IsClosed(), s.Name);
                    Assert.True(Math.Abs(Volume(p.Result) - Volume(reference.Result) * scale) <= 1e-5 * Volume(reference.Result) * scale, s.Name + ": " + Volume(p.Result));
                }
            }
        }
    }
}
