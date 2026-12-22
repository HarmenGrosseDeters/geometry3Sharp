using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3329: a closed part smaller than the target edge length collapses (a small ball next to a box, at the edge length that suits the box);
    /// GuardedRemesh with redoCollapsedParts gives that part a finer target.
    /// </summary>
    public class GuardedRemeshPartsTests
    {
        const double BallRadius = 0.2, Edge = 0.6;

        static DMesh3 Ball(double radius, int n)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 BoxAndBall()
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            DMesh3 ball = Ball(BallRadius, 6);
            MeshTransforms.Translate(ball, new Vector3d(3, 0, 0));
            new MeshEditor(box).AppendMesh(ball);
            return box;
        }

        static Func<DMesh3, Remesher> Make(DMesh3 input, double edge) => m => {
            var r = new Remesher(m) { SmoothSpeedT = 0.5 };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(edge);
            return r;
        };

        static readonly Action<Remesher> Passes = r => { for (int i = 0; i < 8; i++) r.BasicRemeshPass(); };

        // the volume of the part of the result near the ball's centre (x > 2)
        static double BallVolume(DMesh3 m)
        {
            var c = new MeshConnectedComponents(m);
            c.FindConnectedT();
            double v = 0;
            foreach (var k in c.Components)
                if (m.GetTriCentroid(k.Indices[0]).x > 2)
                    v += MeshMeasurements.VolumeArea(m, k.Indices, m.GetVertex).x;
            return v;
        }

        static double InputBallVolume => BallVolume(BoxAndBall());

        static DMesh3 Remesh(DMesh3 input, double edge, bool redo, out GuardedRemeshReport report)
        {
            var m = new DMesh3(input);
            GuardedRemesh.Run(m, Make(input, edge), Passes, 0, GuardedRemesh.DefaultMaxRerunWork, redo, out long _, out report);
            return m;
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void SmallBall_CollapsesWithoutTheOption_AndIsKeptWithIt()
        {
            DMesh3 input = BoxAndBall();
            DMesh3 off = Remesh(input, Edge, false, out GuardedRemeshReport offReport);
            Assert.True(BallVolume(off) < 0.5 * InputBallVolume, "the fixture must collapse the ball (known gain)");
            Assert.Equal(0, offReport.CollapsedParts);
            DMesh3 on = Remesh(input, Edge, true, out GuardedRemeshReport report);
            Assert.True(BallVolume(on) >= 0.5 * InputBallVolume);
            Assert.Equal(0, report.CollapsedParts);
            Assert.True(report.PartRedoRounds >= 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on, true));
        }

        [Fact]
        public void WithoutACollapsedPart_TheResultIsTheSameAsWithoutTheOption()
        {
            DMesh3 input = BoxAndBall();
            Assert.Equal("", Invariance.Difference(Remesh(input, 0.1, false, out _), Remesh(input, 0.1, true, out GuardedRemeshReport report)));
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
        }

        // only closed parts are checked: the same ball with a hole has no volume to keep
        [Fact]
        public void OpenPart_IsNotChecked()
        {
            DMesh3 input = BoxAndBall();
            foreach (int t in input.TriangleIndices())
                if (input.GetTriCentroid(t).x > 2) { input.RemoveTriangle(t); break; }
            DMesh3 m = Remesh(input, Edge, true, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(Remesh(input, Edge, false, out _), m));
        }

        // a finer run that cannot keep the part (the passes ignore the field) replaces nothing, and the report says what is lost
        [Fact]
        public void PartThatStaysCollapsed_IsReported_AndTheFirstResultStays()
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            Action<Remesher> run = r => { r.TargetEdgeLengthF = null; Passes(r); };
            GuardedRemesh.Run(m, Make(input, Edge), run, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(1, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(Remesh(input, Edge, false, out _), m));
        }

        // a finer run that keeps the part but breaks something else is not taken
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FinerRunThatIsWorse_IsNotTaken(bool crossing)
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            Func<DMesh3, Remesher> make = Make(input, Edge);
            Action<Remesher> run = r => {
                bool finer = r.TargetEdgeLengthF != null;
                Passes(r);
                if (!finer) return;
                if (crossing) {
                    DMesh3 extra = Ball(BallRadius, 4);
                    MeshTransforms.Translate(extra, new Vector3d(3.1, 0, 0));
                    new MeshEditor(r.Mesh).AppendMesh(extra);
                } else
                    r.Mesh.ReverseTriOrientation(0);
            };
            GuardedRemesh.Run(m, make, run, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(1, report.CollapsedParts);
            Assert.Equal("", Invariance.Difference(Remesh(input, Edge, false, out _), m));
        }

        [Fact]
        public void TheFieldOfMakeIsKept()
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            Func<DMesh3, Remesher> make = x => { var r = Make(input, Edge)(x); r.TargetEdgeLengthF = p => p.x < 2 ? 0.2 : double.NaN; return r; };
            GuardedRemesh.Run(m, make, Passes, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            // the box (x < 2) keeps its own finer edge length: more triangles than at Edge alone
            Assert.True(m.TriangleCount > Remesh(input, Edge, true, out _).TriangleCount + 100);
        }

        [Fact]
        public void RepeatedRunsAreBitIdentical_AndScaleInvariant()
        {
            DMesh3 input = BoxAndBall();
            DMesh3 a = Remesh(input, Edge, true, out _);
            Assert.Equal("", Invariance.Difference(a, Remesh(input, Edge, true, out _)));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 t = Invariance.Transformed(input, s);
                DMesh3 r = Remesh(t, s.ApplyLength(Edge), true, out GuardedRemeshReport report);
                Assert.Equal(0, report.CollapsedParts);
                DMesh3 back = Invariance.MappedBack(r, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a, back));
                Assert.True(BallVolume(back) >= 0.5 * InputBallVolume, s.Name);
            }
        }
    }
}
