using System;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.ClosedVolumeRatio and LostVolume (#3454): what the passes left of the volume, without a check of its own </summary>
    public class RemesherVolumeMarkTests
    {
        static DMesh3 Plate(double thickness, int n = 13)
        {
            var g = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, thickness / 2)), EdgeVertices = n, NoSharedVertices = true };
            DMesh3 m = g.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            Assert.True(m.IsClosed());
            return m;
        }

        static DMesh3 Sphere(double radius) => new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 8 }.Generate().MakeDMesh();

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        // (without KeepNarrowGaps, unless asked for: with it these plates keep most of their volume, so there would be no loss to mark)
        static Remesher Make(DMesh3 m, double edge, bool features = false, bool keepGaps = false)
        {
            var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepNarrowGaps = keepGaps };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
            if (features) MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(edge);
            return r;
        }

        static void Passes(Remesher r, int n) { for (int k = 0; k < n; ++k) r.BasicRemeshPass(); }

        // Guide claim: remeshing-and-deformation#thin-parts-need-kept-features
        [Fact]
        public void EatenPlate_IsMarked_KeptOneIsNot()
        {
            DMesh3 input = Plate(0.02), eaten = new DMesh3(input), kept = new DMesh3(input);
            Remesher r = Make(eaten, 0.1), f = Make(kept, 0.1, true);
            Assert.True(double.IsNaN(r.ClosedVolumeRatio));
            Assert.False(r.LostVolume);
            bool between = false;
            for (int k = 0; k < 7; ++k) {
                Passes(r, 1);
                Assert.Equal(Volume(eaten) < 0.75 * Volume(input), r.LostVolume);
                between |= r.ClosedVolumeRatio > 0.45 && r.LostVolume;
            }
            Assert.True(between);
            Passes(f, 7);
            Assert.True(Volume(eaten) < 0.7 * Volume(input));
            Assert.Equal(Volume(eaten) / Volume(input), r.ClosedVolumeRatio, 10);
            Assert.True(r.LostVolume);
            Assert.Equal(1, f.ClosedVolumeRatio, 10);
            Assert.False(f.LostVolume);
        }

        static double Area(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y;

        static DMesh3 Sheet(double size, int n = 13)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(size * i / (n - 1), size * j / (n - 1), 0));
            for (int j = 0; j + 1 < n; ++j)
                for (int i = 0; i + 1 < n; ++i) {
                    m.AppendTriangle(j * n + i, j * n + i + 1, j * n + n + i + 1);
                    m.AppendTriangle(j * n + i, j * n + n + i + 1, j * n + n + i);
                }
            return m;
        }

        // a sheet that shrinks from its border (KeepOpenBorders off), beside a closed part whose area must not count
        [Theory]
        [InlineData(true, false)]
        [InlineData(false, false)]
        [InlineData(false, true)]
        public void OpenAreaRatio_IsTheAreaLeftOfTheOpenParts(bool keepBorders, bool withSphere)
        {
            DMesh3 sheet = Sheet(1), m = new DMesh3(sheet);
            if (withSphere)
                MeshEditor.Append(m, Beside(Sphere(0.5)));
            var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepOpenBorders = keepBorders };
            r.SetTargetEdgeLength(0.12);
            Assert.True(double.IsNaN(r.OpenAreaRatio));
            for (int k = 0; k < 6; ++k) {
                Passes(r, 2);
                DMesh3 open = new DMesh3(m);
                MeshConnectedComponents parts = new MeshConnectedComponents(open);
                parts.FindConnectedT();
                double left = 0;
                foreach (var part in parts)
                    if (System.Linq.Enumerable.Any(part.Indices, t => open.IsBoundaryTriangle(t)))
                        left += System.Linq.Enumerable.Sum(part.Indices, t => open.GetTriArea(t));
                Assert.Equal(left / Area(sheet), r.OpenAreaRatio, 10);
            }
            Assert.True(keepBorders ? r.OpenAreaRatio > 0.99 : r.OpenAreaRatio < 0.8, $"{r.OpenAreaRatio}");
            if (withSphere == false)
                Assert.True(double.IsNaN(r.ClosedVolumeRatio));
            // for the mesh as it is when read
            MeshTransforms.Scale(m, 2);
            double before = r.OpenAreaRatio;
            MeshTransforms.Scale(m, 0.5);
            Assert.Equal(4, before / r.OpenAreaRatio, 9);
        }

        static DMesh3 Beside(DMesh3 m)
        {
            MeshTransforms.Translate(m, new Vector3d(5, 0, 0));
            return m;
        }

        [Fact]
        public void OpenAreaRatio_WithoutAnOpenPart_OrWithoutTheCheck_IsNaN()
        {
            DMesh3 ball = Sphere(1);
            Remesher r = Make(ball, 0.3);
            Passes(r, 2);
            Assert.True(double.IsNaN(r.OpenAreaRatio));
            var off = new Remesher(Sheet(1)) { RejectInvertingPasses = false };
            off.SetTargetEdgeLength(0.1);
            Passes(off, 2);
            Assert.True(double.IsNaN(off.OpenAreaRatio));
        }

        // RemesherPro too, and the 2^k scales give the same number
        [Fact]
        public void OpenAreaRatio_RemesherPro_AndScales()
        {
            double first = double.NaN;
            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 m = Invariance.Transformed(Sheet(1), s), input = new DMesh3(m);
                var r = new RemesherPro(m) { SmoothSpeedT = 0.5, KeepOpenBorders = false };
                r.SetTargetEdgeLength(0.12 * s.Scale);
                r.FastestRemesh(6, true);
                Assert.Equal(Area(m) / Area(input), r.OpenAreaRatio, 10);
                Assert.True(r.OpenAreaRatio < 0.95, $"{r.OpenAreaRatio}");
                first = double.IsNaN(first) ? r.OpenAreaRatio : first;
                Assert.Equal(first, r.OpenAreaRatio);
            }
        }

        // the default (KeepNarrowGaps) without kept features: the rims lose a little, not most of the plate
        // Guide claim: remeshing-and-deformation#thin-parts-need-kept-features
        [Theory]
        [InlineData(0.01)]
        [InlineData(0.02)]
        [InlineData(0.075)]
        public void ThinPlate_KeepsMostOfItsVolumeByDefault(double thickness)
        {
            Assert.True(new Remesher(new DMesh3()).KeepNarrowGaps);
            foreach (int n in new[] { 13, 25 }) foreach (double edge in new[] { 0.05, 0.1 }) {
                DMesh3 input = Plate(thickness, n), m = new DMesh3(input);
                Remesher r = Make(m, edge, false, true);
                Passes(r, 7);
                Assert.InRange(Volume(m) / Volume(input), 0.8, 1.01);
                Assert.False(r.LostVolume);
            }
        }

        // the volume of a thin shell comes close to zero while it collapses: that is a loss, not two volumes that cancel
        [Theory]
        [InlineData(0.0145, false)]
        [InlineData(0.0145, true)]
        [InlineData(0.02, false)]
        public void CollapsedShell_IsMarked(double wall, bool checkedPasses)
        {
            DMesh3 m = Sphere(1), inner = Sphere(1 - wall);
            inner.ReverseOrientation();
            new MeshEditor(m).AppendMesh(inner);
            double before = Volume(m);
            Remesher r = Make(m, 0.3);
            r.CheckedPasses = checkedPasses;
            for (int k = 0; k < 15; ++k) {
                Passes(r, 1);
                Assert.Equal(Volume(m) / before, r.ClosedVolumeRatio, 9);
                Assert.Equal(Math.Abs(Volume(m) / before - 1) > 0.25, r.LostVolume);
            }
        }

        [Fact]
        public void ChangesByTheCallerBetweenPasses_DoNotCount()
        {
            DMesh3 m = Plate(0.02);
            Remesher r = Make(m, 0.1);
            double left = 1;
            for (int k = 0; k < 3; ++k) {
                double before = Volume(m);
                Passes(r, 1);
                left *= Volume(m) / before;
                MeshTransforms.Scale(m, 0.5);
                r.SetProjectionTarget(null);
                r.SetTargetEdgeLength(0.1 * Math.Pow(0.5, k + 1));
            }
            Assert.Equal(left, r.ClosedVolumeRatio, 10);
        }

        // two equal parts with opposite orientation: the sum of their volumes is zero and its ratio says nothing
        [Fact]
        public void VolumesThatCancel_AreNotJudged()
        {
            DMesh3 m = Plate(0.02), other = Plate(0.02);
            other.ReverseOrientation();
            MeshTransforms.Translate(other, 3 * Vector3d.AxisX);
            new MeshEditor(m).AppendMesh(other);
            Remesher r = Make(m, 0.1);
            Passes(r, 3);
            Assert.True(double.IsNaN(r.ClosedVolumeRatio));
            Assert.False(r.LostVolume);
            // what those passes did to the volume stays unknown, also when only one part is left
            foreach (int v in new System.Collections.Generic.List<int>(m.VertexIndices()))
                if (m.GetVertex(v).x > 1.5) m.RemoveVertex(v);
            Passes(r, 2);
            Assert.True(double.IsNaN(r.ClosedVolumeRatio));
        }

        // a body with a cavity: the ratio is that of the material between them
        [Fact]
        public void CavityCountsNegative()
        {
            DMesh3 m = Sphere(1), hollow = Sphere(0.6);
            hollow.ReverseOrientation();
            new MeshEditor(m).AppendMesh(hollow);
            double before = Volume(m);
            Remesher r = Make(m, 0.3);
            Passes(r, 5);
            Assert.Equal(Volume(m) / before, r.ClosedVolumeRatio, 10);
        }

        // SharpEdgeReprojectionRemesh ends with projection passes outside of the guarded ones: they move the volume too
        [Fact]
        public void TuningPassesOfSharpEdgeRemesh_Count()
        {
            DMesh3 m = Plate(0.4, 7), hollow = Sphere(0.15);
            hollow.ReverseOrientation();
            new MeshEditor(m).AppendMesh(hollow);
            double before = Volume(m);
            var r = new RemesherPro(m) { SmoothSpeedT = 0.5 };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
            r.SetTargetEdgeLength(0.3);
            r.SharpEdgeReprojectionRemesh(4, 4);
            Assert.Equal(Volume(m) / before, r.ClosedVolumeRatio, 10);
            r.SharpEdgeReprojectionRemesh(4, 4);        // (a second run goes on from there)
            Assert.Equal(Volume(m) / before, r.ClosedVolumeRatio, 10);
        }

        // tuning passes alone: what the caller did to the mesh before them does not count
        [Fact]
        public void TuningPassesAlone_CountFromTheirOwnStart()
        {
            DMesh3 m = Plate(0.4, 7);
            var r = new RemesherPro(m) { SmoothSpeedT = 0.5 };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
            r.SetTargetEdgeLength(0.3);
            double before = Volume(m);
            r.SharpEdgeReprojectionRemesh(3, 2);
            double left = Volume(m) / before;
            MeshTransforms.Scale(m, 0.5);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
            before = Volume(m);
            r.SharpEdgeReprojectionRemesh(0, 3, false);
            Assert.Equal(left * Volume(m) / before, r.ClosedVolumeRatio, 10);
        }

        // the caller adds a part with opposite orientation between two passes: from there on the sum says nothing
        [Fact]
        public void VolumesThatCancelAfterAChangeByTheCaller_AreNotJudged()
        {
            DMesh3 m = Plate(0.4);
            Remesher r = Make(m, 0.1);
            Passes(r, 1);
            Assert.False(double.IsNaN(r.ClosedVolumeRatio));
            DMesh3 other = new DMesh3(m);
            other.ReverseOrientation();
            MeshTransforms.Translate(other, 3 * Vector3d.AxisX);
            new MeshEditor(m).AppendMesh(other);
            r.SetProjectionTarget(null);
            Passes(r, 1);
            Assert.True(double.IsNaN(r.ClosedVolumeRatio));
            Assert.False(r.LostVolume);
        }

        [Fact]
        public void OpenMeshAndSwitchedOffGuard_AreNotMeasured()
        {
            DMesh3 open = Plate(0.02);
            open.RemoveTriangle(0);
            Remesher a = Make(open, 0.1), b = Make(Plate(0.02), 0.1);
            b.RejectInvertingPasses = false;
            Passes(a, 2); Passes(b, 2);
            Assert.True(double.IsNaN(a.ClosedVolumeRatio) && double.IsNaN(b.ClosedVolumeRatio));
            Assert.False(a.LostVolume || b.LostVolume);
        }

        // a pass that turned the part inside out is undone: it lost nothing
        [Fact]
        public void UndonePass_LosesNothing()
        {
            DMesh3 m = Sphere(1);
            var r = new Remesher(m) { EnableFlips = false, EnableSplits = false, EnableCollapses = false, SmoothSpeedT = 1, PreventNormalFlips = false, MinTriangleQuality = 0,
                CustomSmoothF = (mesh, v, t) => -0.5 * mesh.GetVertex(v) };
            Passes(r, 2);
            Assert.Equal(2, r.InvertingPassesRejected);
            Assert.Equal(1.0, r.ClosedVolumeRatio);
        }

        // CheckedPasses repeats a pass from the state before it: the first attempt must not count
        [Fact]
        public void RepeatedPass_CountsOnce()
        {
            DMesh3 input = Plate(0.02), m = new DMesh3(input);
            Remesher r = Make(m, 0.1);
            r.PreventSelfIntersections = r.CheckedPasses = true;
            Passes(r, 5);
            Assert.True(r.PassesRepeated > 0);
            Assert.Equal(Volume(m) / Volume(input), r.ClosedVolumeRatio, 10);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Plate(0.02), a = new DMesh3(input), b = Invariance.Transformed(input, s);
            Remesher r = Make(a, 0.1), q = Make(b, s.ApplyLength(0.1));
            Passes(r, 5); Passes(q, 5);
            if (s.IsExact)
                Assert.Equal(r.ClosedVolumeRatio, q.ClosedVolumeRatio);
            else
                Assert.Equal(r.LostVolume, q.LostVolume);
        }
    }
}
