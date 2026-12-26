using System;
using System.Globalization;
using System.Linq;
using System.Runtime.InteropServices;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // PreventSelfIntersections with a projection target: a refused projection takes the smoothing step back (issue #3329)
    public class RemesherGuardProjectionTests
    {
        // two concentric spheres, the wall between them thinner than the target edge
        static DMesh3 Shell(double wall)
        {
            DMesh3 outer = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(outer).Apply();
            if (Invariance.Volume(outer) < 0)
                outer.ReverseOrientation();
            var inner = new DMesh3(outer);
            foreach (int vid in inner.VertexIndices().ToList())
                inner.SetVertex(vid, inner.GetVertex(vid) * (1 - wall));
            inner.ReverseOrientation();
            new MeshEditor(outer).AppendMesh(inner);
            return outer;
        }

        static DMesh3 Remesh(DMesh3 input, double edge, bool guard, bool pro = false, bool parallelSmooth = true,
            bool parallelProject = true)
        {
            var mesh = new DMesh3(input);
            Remesher r = pro ? new RemesherPro(mesh) : new Remesher(mesh);
            r.SmoothSpeedT = 0.5;
            r.PreventSelfIntersections = guard;
            r.EnableParallelSmooth = parallelSmooth;
            r.EnableParallelProjection = parallelProject;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(edge);
            for (int k = 0; k < 12; ++k) {
                if (r is RemesherPro queued)
                    queued.RemeshIteration();
                else
                    r.BasicRemeshPass();
            }
            return mesh;
        }

        static double MeanRadius(DMesh3 m) => m.VertexIndices().Average(v => m.GetVertex(v).Length);

        [Theory]
        [InlineData(0.03, 0.25, false)]
        [InlineData(0.01, 0.35, false)]
        [InlineData(0.03, 0.25, true)]
        [InlineData(0.01, 0.35, true)]
        public void Guard_KeepsAThinShellInPlace(double wall, double edge, bool pro)
        {
            DMesh3 input = Shell(wall);
            DMesh3 result = Remesh(input, edge, true, pro);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
            // before: 0.82, 0.71, 0.83 and 0.80
            Assert.InRange(MeanRadius(result), 0.93, 1.0);
        }

        [Fact]
        public void Guard_ThinShell_InvarianceOverSimilarities()
        {
            DMesh3 input = Shell(0.03);
            DMesh3 expected = Remesh(input, 0.25, true);
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact)) {
                DMesh3 moved = Invariance.Transformed(input, s);
                DMesh3 got = Remesh(moved, s.ApplyLength(0.25), true);
                Assert.Equal(expected.TriangleCount, got.TriangleCount);
                foreach (int vid in expected.VertexIndices())
                    Assert.Equal(s.Apply(expected.GetVertex(vid)), got.GetVertex(vid));
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Guard_ThinShell_ParallelEqualsSerial(bool pro)
        {
            DMesh3 input = Shell(0.03);
            DMesh3 serial = Remesh(input, 0.25, true, pro, false, false);
            Assert.Equal("", Invariance.Difference(serial, Remesh(input, 0.25, true, pro)));
            Assert.Equal("", Invariance.Difference(serial, Remesh(input, 0.25, true, pro, false, false)));
        }

        // #3338: the same with the projection that turns the triangles to the target's faces. A sheet smoothed past the middle of the wall faces away from the
        // nearest sheet, so nothing projected it back; it shrank until the other one was moved through it in one pass (inside out, without a crossing at the end)
        static DMesh3 RemeshFaceAligned(DMesh3 input, double edge, bool sharpEdgeRemesh, bool parallelSmooth = true)
        {
            var mesh = new DMesh3(input);
            var r = new RemesherPro(mesh) { SmoothSpeedT = 0.5, PreventSelfIntersections = true, EnableParallelSmooth = parallelSmooth, UseFaceAlignedProjection = true };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(edge);
            if (sharpEdgeRemesh)
                r.SharpEdgeReprojectionRemesh(12, 8);
            else
                for (int k = 0; k < 20; ++k)
                    r.RemeshIteration();
            return mesh;
        }

        [Theory]
        [InlineData(0.05, 0.35, false)]
        [InlineData(0.05, 0.35, true)]
        [InlineData(0.03, 0.25, false)]
        [InlineData(0.03, 0.25, true)]
        [InlineData(0.02, 0.35, true)]
        [InlineData(0.01, 0.25, false)]
        public void FaceAlignedProjection_KeepsAThinShellInPlace(double wall, double edge, bool sharpEdgeRemesh)
        {
            DMesh3 result = RemeshFaceAligned(Shell(wall), edge, sharpEdgeRemesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));     // (before: inside out in the first five)
            Assert.InRange(MeanRadius(result), 0.93, 1.0);                       // (before: 0.93 in the last one, just below, and 0.84 to 0.92 in the others)
        }

        [Fact]
        public void FaceAlignedProjection_SameInParallelRepeatedAndOverSimilarities()
        {
            DMesh3 input = Shell(0.03);
            DMesh3 expected = RemeshFaceAligned(input, 0.25, false, false);
            Assert.Equal("", Invariance.Difference(expected, RemeshFaceAligned(input, 0.25, false)));
            Assert.Equal("", Invariance.Difference(expected, RemeshFaceAligned(input, 0.25, false)));
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact)) {
                DMesh3 got = RemeshFaceAligned(Invariance.Transformed(input, s), s.ApplyLength(0.25), false);
                Assert.Equal(expected.TriangleCount, got.TriangleCount);
                foreach (int vid in expected.VertexIndices())
                    Assert.Equal(s.Apply(expected.GetVertex(vid)), got.GetVertex(vid));
            }
        }

        // the target is the sphere turned inside out, so that no triangle faces it: the smoothing step is taken back completely, but not at a vertex that must not be projected
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FaceAlignedProjection_NothingFacesTheTarget_SmoothingIsTakenBack(bool noProject)
        {
            DMesh3 input = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            var turned = new DMesh3(input);
            turned.ReverseOrientation();
            var mesh = new DMesh3(input);
            var r = new RemesherPro(mesh) { SmoothSpeedT = 0.5, PreventSelfIntersections = true, UseFaceAlignedProjection = true, EnableSplits = false, EnableCollapses = false, EnableFlips = false };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(turned));
            if (noProject)
                r.VertexControlF = v => Remesher.VertexControl.NoProject;
            r.RemeshIteration();
            foreach (int v in input.VertexIndices())
                Assert.True((input.GetVertex(v) == mesh.GetVertex(v)) == !noProject, $"{v}");
        }

        // the last remesh pass is undone (the plate would be eaten up): the tuning passes after it queue edges although there is no queue
        [Fact]
        public void SharpEdgeRemesh_UndonePass_DoesNotThrow()
        {
            int undone = 0;
            foreach (double thickness in new[] { 0.01, 0.02, 0.05 })
                foreach (double edge in new[] { 0.6, 0.8, 1.0, 1.2 })
                    for (int passes = 2; passes < 8; ++passes) {
                        DMesh3 m = new GridBox3Generator { EdgeVertices = 7, NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, thickness / 2)) }.Generate().MakeDMesh();
                        var r = new RemesherPro(m) { SmoothSpeedT = 0.5, PreventSelfIntersections = true };
                        r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
                        r.SetTargetEdgeLength(edge);
                        r.SharpEdgeReprojectionRemesh(passes, 4);
                        Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
                        undone += r.InvertingPassesRejected;
                    }
            Assert.True(undone > 0);
        }

        // a pinned vertex stays where it is, also if no triangle around it faces the target
        [Fact]
        public void FaceAlignedProjection_LeavesFixedVerticesAlone()
        {
            DMesh3 input = Shell(0.03);
            var mesh = new DMesh3(input);
            var r = new RemesherPro(mesh) { SmoothSpeedT = 0.5, PreventSelfIntersections = true, UseFaceAlignedProjection = true, EnableSplits = false, EnableCollapses = false, EnableFlips = false };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            var constraints = new MeshConstraints();
            foreach (int v in new[] { 0, 7, 50 })
                constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            r.SetExternalConstraints(constraints);
            for (int k = 0; k < 10; ++k)
                r.RemeshIteration();
            foreach (int v in new[] { 0, 7, 50 })
                Assert.Equal(input.GetVertex(v), mesh.GetVertex(v));
        }

        // the way back is the guarded mode's only: without the guard a projection move that the flip check refuses keeps the smoothed
        // position, as before (pinned on Linux x64, where it was taken on the base of #3329: the feature detection uses Math.Acos)
        [Fact]
        public void NoGuard_RefusedProjections_KeepTheSmoothedPosition()
        {
            if (!(RuntimeInformation.IsOSPlatform(OSPlatform.Linux) && RuntimeInformation.ProcessArchitecture == Architecture.X64))
                return;
            DMesh3 input = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            var random = new Random(1);
            foreach (int vid in input.VertexIndices().ToList())
                input.SetVertex(vid, input.GetVertex(vid) * (1 + 0.6 * (random.NextDouble() - 0.5)));
            var mesh = new DMesh3(input);
            var r = new Remesher(mesh) { SmoothSpeedT = 0.5, SeparateSweeps = false, KeepNarrowGaps = false };     // (the pinned number is from the old order)
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(0.25);
            for (int k = 0; k < 12; ++k)
                r.BasicRemeshPass();
            double sum = mesh.VertexIndices().Sum(v => mesh.GetVertex(v).x + 3 * mesh.GetVertex(v).y + 7 * mesh.GetVertex(v).z);
            Assert.Equal("9.279291994034429", sum.ToString("R", CultureInfo.InvariantCulture));
        }

        // a vertex left off its constraint curve gets back by the smoothing move. The whole step would flip a triangle
        // here (the vertex below it lies between the vertex and the curve): with the guard a part of the step is taken
        [Theory]
        [InlineData(true, 0.75)]
        [InlineData(false, 1.0)]
        public void CurveVertexOffItsCurve_TakesAPartOfTheStep_WithTheGuardOnly(bool guard, double expected)
        {
            var mesh = new DMesh3();
            int v = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int left = mesh.AppendVertex(new Vector3d(-1, 0, 0)), below = mesh.AppendVertex(new Vector3d(0, 0.5, 0));
            int right = mesh.AppendVertex(new Vector3d(1, 0, 0)), above = mesh.AppendVertex(new Vector3d(0, 2, 0));
            mesh.AppendTriangle(v, above, left);
            mesh.AppendTriangle(v, left, below);
            mesh.AppendTriangle(v, below, right);
            mesh.AppendTriangle(v, right, above);
            var line = new DCurveProjectionTarget(new DCurve3(new[] { new Vector3d(-2, 0, 0), new Vector3d(2, 0, 0) }, false));
            var constraints = new MeshConstraints();
            foreach (int end in new[] { left, right })
                constraints.SetOrUpdateEdgeConstraint(mesh.FindEdge(v, end), new EdgeConstraint(EdgeRefineFlags.NoFlip, line));
            constraints.SetOrUpdateVertexConstraint(v, new VertexConstraint(line));
            foreach (int w in new[] { left, below, right, above })
                constraints.SetOrUpdateVertexConstraint(w, VertexConstraint.Pinned);
            var r = new Remesher(mesh) { SmoothSpeedT = 1, PreventSelfIntersections = guard,
                EnableSplits = false, EnableCollapses = false, EnableFlips = false };
            r.SetExternalConstraints(constraints);
            r.BasicRemeshPass();
            Assert.Equal(new Vector3d(0, expected, 0), mesh.GetVertex(v));
        }
    }
}
