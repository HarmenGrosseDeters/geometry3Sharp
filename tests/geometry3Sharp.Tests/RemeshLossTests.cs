using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RemeshLoss (#3454): a remesh result that lost part of the input is marked, although it is a clean mesh </summary>
    public class RemeshLossTests
    {
        const double Edge = 0.05;

        // the unit square of the given thickness as a closed box, 24 x 24 cells
        static DMesh3 Plate(double thickness, double size = 1, int cells = 24)
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(size / 2, size / 2, thickness / 2)), EdgeVertices = cells + 1, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static GuardedRemeshStatus Remesh(DMesh3 input, bool features, bool redo, double edge, out DMesh3 result, out GuardedRemeshReport report)
        {
            result = new DMesh3(input);
            return GuardedRemesh.Run(result, m => {
                var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepNarrowGaps = false };
                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                if (features) MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
                r.SetTargetEdgeLength(edge);
                return r;
            }, r => { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); }, 0, GuardedRemesh.DefaultMaxRerunWork, redo, out long _, out report);
        }

        [Theory]
        [InlineData(0.4, false)]
        [InlineData(0.4, true)]
        [InlineData(0.8, false)]
        public void ThinPlateWithoutFeatures_IsMarked_WithFeaturesNot(double thickness, bool redo)
        {
            DMesh3 plate = Plate(thickness * Edge);
            Remesh(plate, false, redo, Edge, out DMesh3 eaten, out GuardedRemeshReport report);
            Assert.True(report.Loss.SurfaceLost);
            Assert.True(report.Loss.InputDistanceFound > 1.5 * Edge, $"{report.Loss.InputDistanceFound / Edge}");
            Assert.Equal(Invariance.Volume(eaten) / Invariance.Volume(plate), report.Loss.VolumeRatio, 9);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(eaten, true));      // (nothing else reports it)

            Remesh(plate, true, redo, Edge, out DMesh3 _, out report);
            Assert.False(report.Loss.SurfaceLost);
            Assert.True(report.Loss.InputDistanceFound < 0.1 * Edge && Math.Abs(report.Loss.VolumeRatio - 1) < 1e-6);
        }

        /// <summary> a remesher that only collapses has no largest edge length: the run still ends with its status and mesh, the loss is not judged </summary>
        [Theory]
        [InlineData(double.PositiveInfinity)]
        [InlineData(0)]
        public void NoLargestEdgeLength_StillReturnsTheResult(double maxEdgeLength)
        {
            DMesh3 input = Plate(1);
            Remesher make(DMesh3 m) {
                var r = new Remesher(m) { EnableSplits = false, MaxEdgeLength = maxEdgeLength, MinEdgeLength = 0.066, SeparateSweeps = false, KeepNarrowGaps = false };
                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                return r;
            }
            void run(Remesher r) { for (int k = 0; k < 3; ++k) r.BasicRemeshPass(); }
            DMesh3 plain = new DMesh3(input);
            GuardedRemeshStatus status = GuardedRemesh.Run(plain, make, run);
            foreach (bool redo in new[] { false, true }) {
                DMesh3 mesh = new DMesh3(input);
                Assert.Equal(status, GuardedRemesh.Run(mesh, make, run, 0, GuardedRemesh.DefaultMaxRerunWork, redo, out long _, out GuardedRemeshReport report));
                Assert.Equal("", Invariance.Difference(plain, mesh));
                Assert.True(report.Loss.SurfaceLost && double.IsNaN(report.Loss.InputDistanceFound));
            }
        }

        static DMesh3 Ball(double radius, Vector3d center, int vertices = 12)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = vertices, NoSharedVertices = false };
            g.Generate();
            DMesh3 mesh = g.MakeDMesh();
            MeshTransforms.Translate(mesh, center);
            return mesh;
        }

        static DMesh3 Joined(params DMesh3[] meshes)
        {
            var all = new DMesh3();
            foreach (DMesh3 mesh in meshes) new MeshEditor(all).AppendMesh(mesh, 0);
            return all;
        }

        /// <summary> a small closed part beside a large one: the volume of the mesh and the distance say nothing, that of the part does (also far from the origin) </summary>
        [Theory]
        [InlineData(0, false)]
        [InlineData(0, true)]
        [InlineData(4e6, false)]
        public void SmallPartBesideALargeOne_IsJudgedByItsOwnVolume(double offset, bool redo)
        {
            DMesh3 input = Joined(Plate(0.5), Ball(0.9 * Edge, new Vector3d(0, 0, 0.5)));
            MeshTransforms.Translate(input, new Vector3d(offset, offset / 2, 0));
            Remesh(input, true, false, Edge, out DMesh3 result, out GuardedRemeshReport report);
            RemeshLoss loss = report.Loss;
            Assert.True(loss.InputDistanceFound < Edge && Math.Abs(loss.VolumeRatio - 1) < 0.01, $"{loss.InputDistanceFound} {loss.VolumeRatio}");
            Assert.True(loss.PartsLost == 1 && loss.PartsNotMeasured == 0 && loss.SurfaceLost, $"{loss.PartsLost} {loss.WorstPartVolumeRatio}");
            DMesh3 ball = MeshConnectedComponents.Separate(result).OrderBy(c => c.TriangleCount).First();
            MeshTransforms.Translate(ball, new Vector3d(-offset, -offset / 2, 0));
            Assert.Equal(Invariance.Volume(ball) / Invariance.Volume(Ball(0.9 * Edge, new Vector3d(0, 0, 0.5))), loss.WorstPartVolumeRatio, 6);
            Assert.False(RemeshLoss.Compute(input, result, Edge).SurfaceLost);      // (it cannot tell the parts apart)

            if (redo) {
                Remesh(input, true, true, 2 * Edge, out result, out report);        // (the ball collapses, and is done again with shorter edges)
                Assert.True(report.PartRedoRounds > 0 && report.CollapsedParts == 0);
                Assert.True(report.Loss.WorstPartVolumeRatio >= 0.5 && report.Loss.PartsLost <= 1);
            }
            input = Joined(Plate(0.5), Ball(4 * Edge, new Vector3d(0, 0, 0.6), 24));
            Remesh(input, true, redo, Edge, out result, out report);
            Assert.True(!report.Loss.SurfaceLost && report.Loss.PartsLost == 0 && Math.Abs(report.Loss.WorstPartVolumeRatio - 1) < 0.05, $"{report.Loss.WorstPartVolumeRatio}");
        }

        /// <summary> parts without a usable volume are counted, not marked: a sheet with two sides, and a part that crosses itself and changes </summary>
        [Fact]
        public void PartsThatCannotBeMeasured_AreCounted()
        {
            DMesh3 sheet = Plate(0, 0.4, 8), block = Plate(0.5);
            MeshTransforms.Translate(sheet, new Vector3d(0, 0, 0.5));
            Remesh(Joined(block, sheet), true, false, Edge, out DMesh3 _, out GuardedRemeshReport report);
            Assert.True(report.Loss.PartsNotMeasured == 1 && report.Loss.PartsLost == 0 && !report.Loss.SurfaceLost, $"{report.Loss.PartsNotMeasured} {report.Loss.PartsLost}");

            // a ball with a dent pushed out through its other side
            DMesh3 crossing = Ball(0.9 * Edge, new Vector3d(0, 0, 0.5));
            int top = crossing.VertexIndices().OrderByDescending(v => crossing.GetVertex(v).z).First();
            crossing.SetVertex(top, new Vector3d(0, 0, 0.5 - 1.5 * Edge));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(crossing));
            Remesh(Joined(block, crossing), true, false, Edge, out DMesh3 _, out report);
            Assert.True(report.Loss.PartsNotMeasured == 1 && report.Loss.PartsLost == 0, $"{report.Loss.PartsNotMeasured} {report.Loss.PartsLost} {report.Loss.WorstPartVolumeRatio}");
        }

        /// <summary> a part that grows is marked like one that shrinks; one that crosses itself is marked if next to nothing of it is left </summary>
        [Theory]
        [InlineData(1.2, false, 1, 0)]
        [InlineData(1.05, false, 0, 0)]
        [InlineData(0.2, false, 1, 0)]
        [InlineData(0.2, true, 1, 0)]
        [InlineData(0.8, true, 0, 1)]
        public void PartScaledByTheRun_IsJudgedByItsVolume(double scale, bool crosses, int lost, int notMeasured)
        {
            var center = new Vector3d(0, 0, 0.5);
            DMesh3 part = Ball(0.9 * Edge, center);
            if (crosses)
                part.SetVertex(part.VertexIndices().OrderByDescending(v => part.GetVertex(v).z).First(), center - 1.5 * Edge * Vector3d.AxisZ);
            Assert.Equal(crosses, MeshRepairMetrics.HasSelfIntersections(part));
            DMesh3 mesh = Joined(Plate(0.5), part);
            GuardedRemesh.Run(mesh, m => { var r = new Remesher(m) { KeepNarrowGaps = false }; r.SetTargetEdgeLength(Edge); return r; }, r => {
                foreach (int v in r.Mesh.VertexIndices())
                    if (r.Mesh.GetVertex(v).z > 0.3) r.Mesh.SetVertex(v, center + scale * (r.Mesh.GetVertex(v) - center));
            }, 0, GuardedRemesh.DefaultMaxRerunWork, out long _, out GuardedRemeshReport report);
            Assert.True(report.Loss.PartsLost == lost && report.Loss.PartsNotMeasured == notMeasured && report.Loss.SurfaceLost == (lost > 0), $"{report.Loss.PartsLost} {report.Loss.PartsNotMeasured} {report.Loss.SurfaceLost} {report.Loss.WorstPartVolumeRatio}");
        }

        /// <summary> an open part is compared by its area; a closed one whose vertices all belong to other parts too cannot be found again </summary>
        [Fact]
        public void OpenPartsAndPartsWithoutOwnVertices()
        {
            DMesh3 open = Ball(0.9 * Edge, new Vector3d(0, 0, 0.5));        // (it shrinks as the closed one of the test above)
            open.RemoveTriangle(open.TriangleIndices().First());
            Remesh(Joined(Plate(0.5), open), true, false, Edge, out DMesh3 _, out GuardedRemeshReport report);
            Assert.True(report.Loss.PartsNotMeasured == 0 && report.Loss.PartsLost == 1 && report.Loss.SurfaceLost, $"{report.Loss.WorstPartAreaRatio}");
            Assert.True(report.Loss.WorstPartAreaRatio < 0.75 && Math.Abs(report.Loss.WorstPartVolumeRatio - 1) < 0.1);

            var mesh = new DMesh3();
            void tetra(int a, int b, int c, int d) {
                foreach (Index3i t in new[] { new Index3i(a, c, b), new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d) }) Assert.True(mesh.AppendTriangle(t) >= 0);
            }
            var corners = new[] { new Vector3d(1, 1, 1), new Vector3d(-1, 1, -1), new Vector3d(1, -1, -1), new Vector3d(-1, -1, 1) };
            foreach (Vector3d c in corners) mesh.AppendVertex(c);
            tetra(0, 1, 2, 3);
            for (int i = 0; i < 4; ++i) {       // (one more at each corner, outside)
                Frame3f f = new Frame3f(corners[i], corners[i].Normalized);
                int[] v = Enumerable.Range(0, 3).Select(k => mesh.AppendVertex(corners[i] * 1.8 + (Vector3d)(f.X * (float)Math.Cos(k * 2.1)) + (Vector3d)(f.Y * (float)Math.Sin(k * 2.1)))).ToArray();
                tetra(i, v[0], v[1], v[2]);
            }
            GuardedRemesh.Run(mesh, m => { var r = new Remesher(m) { KeepNarrowGaps = false }; r.SetTargetEdgeLength(0.5); return r; }, r => { }, 0, GuardedRemesh.DefaultMaxRerunWork, out long _, out report);
            Assert.True(report.Loss.PartsNotMeasured == 1 && report.Loss.PartsLost == 0 && Math.Abs(report.Loss.WorstPartVolumeRatio - 1) < 1e-12, $"{report.Loss.PartsNotMeasured} {report.Loss.PartsLost} {report.Loss.WorstPartVolumeRatio}");
        }

        /// <summary> open parts that cannot be compared: a triangle whose corners all belong to three others too, and one without an area </summary>
        [Fact]
        public void OpenPartsThatCannotBeCompared()
        {
            var mesh = new DMesh3();
            for (int k = 0; k < 3; ++k) mesh.AppendVertex(new Vector3d(Math.Cos(2.1 * k), Math.Sin(2.1 * k), 0));
            mesh.AppendTriangle(0, 1, 2);
            for (int k = 0; k < 3; ++k) {
                int a = mesh.AppendVertex(mesh.GetVertex(k) + new Vector3d(1, 0, 1)), b = mesh.AppendVertex(mesh.GetVertex(k) + new Vector3d(0, 1, 1));
                mesh.AppendTriangle(k, a, b);
            }
            RemeshLoss loss(DMesh3 m) {
                GuardedRemesh.Run(m, x => { var r = new Remesher(x) { KeepNarrowGaps = false }; r.SetTargetEdgeLength(0.5); return r; }, r => { }, 0, GuardedRemesh.DefaultMaxRerunWork, out long _, out GuardedRemeshReport report);
                return report.Loss;
            }
            RemeshLoss shared = loss(new DMesh3(mesh));
            Assert.True(shared.PartsNotMeasured == 1 && shared.PartsLost == 0 && Math.Abs(shared.WorstPartAreaRatio - 1) < 1e-12, $"{shared.PartsNotMeasured} {shared.WorstPartAreaRatio}");
            int[] flat = Enumerable.Range(0, 3).Select(k => mesh.AppendVertex(new Vector3d(5 + k, 0, 0))).ToArray();
            mesh.AppendTriangle(flat[0], flat[1], flat[2]);
            RemeshLoss both = loss(mesh);
            Assert.True(both.PartsNotMeasured == 2 && both.PartsLost == 0 && Math.Abs(both.WorstPartAreaRatio - 1) < 1e-12, $"{both.PartsNotMeasured} {both.WorstPartAreaRatio}");
        }

        /// <summary> a split keeps the number of an open part (below -1) also where the other corners are shared with other parts (-1) </summary>
        [Fact]
        public void SplitKeepsTheOpenPart()
        {
            for (int own = 0; own < 3; ++own) {
                var mesh = new DMesh3();
                mesh.AppendVertex(new Vector3d(0, 0, 0)); mesh.AppendVertex(new Vector3d(10, 0, 0)); mesh.AppendVertex(new Vector3d(5, 2, 0));
                mesh.AppendTriangle(0, 1, 2);
                var r = new Remesher(mesh) { PartOfVertex = new[] { -1, -1, -1 } };
                r.PartOfVertex[own] = -4;
                r.SetTargetEdgeLength(5);
                r.EnableSmoothing = false;
                r.BasicRemeshPass();
                Assert.True(mesh.MaxVertexID > 3);
                for (int v = 3; v < mesh.MaxVertexID; ++v) Assert.Equal(-4, r.PartOfVertex[v]);
            }
        }

        /// <summary> nothing left of a part: lost, also if it crossed itself </summary>
        [Fact]
        public void PartThatIsGone_IsLost()
        {
            DMesh3 crossing = Ball(0.9 * Edge, new Vector3d(0, 0, 0.5));
            crossing.SetVertex(crossing.VertexIndices().OrderByDescending(v => crossing.GetVertex(v).z).First(), new Vector3d(0, 0, 0.5 - 1.5 * Edge));
            foreach (DMesh3 part in new[] { Ball(0.9 * Edge, new Vector3d(0, 0, 0.5)), crossing }) {
                DMesh3 mesh = Joined(Plate(0.5), part);
                GuardedRemesh.Run(mesh, m => { var r = new Remesher(m) { KeepNarrowGaps = false }; r.SetTargetEdgeLength(Edge); return r; }, r => {
                    foreach (int t in r.Mesh.TriangleIndices().ToArray())
                        if (r.Mesh.GetTriCentroid(t).z > 0.3) r.Mesh.RemoveTriangle(t);
                }, 0, GuardedRemesh.DefaultMaxRerunWork, out long _, out GuardedRemeshReport report);
                Assert.True(report.Loss.PartsLost == 1 && report.Loss.WorstPartVolumeRatio == 0 && report.Loss.SurfaceLost);
            }
        }

        /// <summary> the numbers per part under each similarity, and again on a repeated run </summary>
        [Fact]
        public void PartNumbers_SameUnderSimilarity()
        {
            DMesh3 open = Ball(0.9 * Edge, new Vector3d(0, 0, -0.5), 6);
            open.RemoveTriangle(open.TriangleIndices().First());
            DMesh3 input = Joined(Joined(Plate(0.5, 1, 8), Ball(0.9 * Edge, new Vector3d(0, 0, 0.5), 6)), open);
            RemeshLoss loss(Similarity s) {
                Remesh(Invariance.Transformed(input, s), true, false, s.ApplyLength(Edge), out DMesh3 _, out GuardedRemeshReport report);
                return report.Loss;
            }
            RemeshLoss one = loss(Similarity.Identity);
            Assert.True(one.PartsLost == 2 && one.Equals(loss(Similarity.Identity)));
            foreach (Similarity s in Similarity.All()) {
                RemeshLoss other = loss(s);
                Assert.True(other.PartsLost == 2 && other.PartsNotMeasured == 0 && other.SurfaceLost, s.Name);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) Assert.Equal(one.WorstPartVolumeRatio, other.WorstPartVolumeRatio);
                else Assert.InRange(other.WorstPartVolumeRatio, one.WorstPartVolumeRatio - 0.1, one.WorstPartVolumeRatio + 0.1);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) Assert.Equal(one.WorstPartAreaRatio, other.WorstPartAreaRatio);
                else Assert.InRange(other.WorstPartAreaRatio, one.WorstPartAreaRatio - 0.1, one.WorstPartAreaRatio + 0.1);
            }
        }

        /// <summary> the volume is a second number: a plate of half the thickness is nowhere far from the input </summary>
        [Theory]
        [InlineData(0.5, true)]
        [InlineData(0.74, true)]
        [InlineData(0.76, false)]
        [InlineData(1.24, false)]
        [InlineData(1.26, true)]
        public void VolumeChange_IsMarked_WhereTheDistanceIsSmall(double factor, bool lost)
        {
            RemeshLoss loss = RemeshLoss.Compute(Plate(0.4 * Edge), Plate(factor * 0.4 * Edge), Edge);
            Assert.True(loss.InputDistanceFound < 0.3 * Edge);
            Assert.Equal(factor, loss.VolumeRatio, 9);
            Assert.Equal(lost, loss.SurfaceLost);
        }

        /// <summary> the distance holds between the vertices and centres of the input's triangles: a narrow pit in the result away from all of them </summary>
        [Fact]
        public void PitBetweenTheTestPoints_IsFound()
        {
            DMesh3 box = Plate(1, 1, 1), result = Plate(1, 1, 40);
            var pit = new Vector2d(0.25, 0.05);
            foreach (int v in result.VertexIndices().ToArray()) {
                Vector3d p = result.GetVertex(v);
                if (p.z > 0.499 && p.xy.Distance(pit) < 0.08) result.SetVertex(v, p - new Vector3d(0, 0, 0.5));
            }
            foreach (Vector3d p in box.Vertices().Concat(box.TriangleIndices().Select(t => box.GetTriCentroid(t))))
                Assert.True(new Vector3d(p.x, p.y, 0).Distance(new Vector3d(pit.x, pit.y, 0)) > 0.085);
            RemeshLoss loss = RemeshLoss.Compute(box, result, 0.03);
            Assert.True(loss.SurfaceLost && loss.InputDistanceFound > 0.045, $"{loss.InputDistanceFound}");
            Assert.True(Math.Abs(loss.VolumeRatio - 1) < 0.05);
        }

        [Fact]
        public void LimitIsOneTargetEdgeLength()
        {
            DMesh3 input = Plate(1), moved = new DMesh3(input);
            MeshTransforms.Translate(moved, new Vector3d(0.1, 0, 0));
            Assert.True(RemeshLoss.Compute(input, moved, 0.099).SurfaceLost);
            RemeshLoss loss = RemeshLoss.Compute(input, moved, 0.107);
            Assert.False(loss.SurfaceLost);
            Assert.Equal(0.1, loss.InputDistanceFound, 12);
            Assert.Equal(1, loss.VolumeRatio, 12);
        }

        /// <summary> a coarse input under a fine result: large triangles are shown to be near it, and one missing piece of an edge length and more is found </summary>
        [Fact]
        public void LargeInputTriangles_AreCheckedToTheEdgeLength()
        {
            DMesh3 box = Plate(1, 1, 1), fine = Plate(1, 1, 60);
            Assert.False(RemeshLoss.Compute(box, fine, 0.02).SurfaceLost);
            var hole = new DMesh3(fine);
            foreach (int t in hole.TriangleIndices().ToArray()) {
                Vector3d c = hole.GetTriCentroid(t);
                if (c.z > 0.499 && c.xy.Distance(new Vector2d(0.21, 0.07)) < 0.06) hole.RemoveTriangle(t);
            }
            RemeshLoss loss = RemeshLoss.Compute(box, hole, 0.02);
            Assert.True(loss.SurfaceLost && loss.InputDistanceFound > 0.035 && loss.InputDistanceFound < 0.07, $"{loss.InputDistanceFound}");
            Assert.False(RemeshLoss.Compute(box, hole, 0.08).SurfaceLost);
        }

        /// <summary> a vertex without triangles is no surface; a triangle that is not finite cannot be judged, and is marked </summary>
        [Fact]
        public void InputWithAStrayOrABrokenVertex()
        {
            DMesh3 box = Plate(1, 1, 32), stray = new DMesh3(box);       // (cells of 1/32: every point and its distance are exact)
            stray.AppendVertex(new Vector3d(50, 0, 0));
            RemeshLoss loss = RemeshLoss.Compute(stray, box, Edge);
            Assert.True(!loss.SurfaceLost && loss.InputDistanceFound == 0);
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity }) {
                var broken = new DMesh3(box);
                broken.SetVertex(broken.VertexIndices().First(), new Vector3d(bad, 0, 0));
                loss = RemeshLoss.Compute(broken, box, Edge);
                Assert.True(loss.SurfaceLost && double.IsNaN(loss.InputDistanceFound), $"{bad}: {loss.InputDistanceFound}");
            }
        }

        /// <summary> the direction is from the input to the result: more surface in the result is no loss </summary>
        [Fact]
        public void OpenAndEmptyMeshes()
        {
            DMesh3 box = Plate(1), half = new DMesh3(box);
            foreach (int t in half.TriangleIndices().ToArray())
                if (half.GetTriCentroid(t).x > 0) half.RemoveTriangle(t);
            RemeshLoss lost = RemeshLoss.Compute(box, half, Edge), more = RemeshLoss.Compute(half, box, Edge);
            Assert.True(lost.SurfaceLost && lost.InputDistanceFound > 0.4 && double.IsNaN(lost.VolumeRatio));
            Assert.True(!more.SurfaceLost && more.InputDistanceFound < 1e-6 * Edge && double.IsNaN(more.VolumeRatio));

            RemeshLoss gone = RemeshLoss.Compute(box, new DMesh3(), Edge);
            Assert.True(gone.SurfaceLost && double.IsPositiveInfinity(gone.InputDistanceFound));
            Assert.False(RemeshLoss.Compute(new DMesh3(), new DMesh3(), Edge).SurfaceLost);

            var broken = new DMesh3(box);
            broken.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            RemeshLoss unknown = RemeshLoss.Compute(box, broken, Edge);
            Assert.True(unknown.SurfaceLost && double.IsNaN(unknown.InputDistanceFound));

            Assert.Throws<ArgumentNullException>(() => RemeshLoss.Compute(null, box, Edge));
            Assert.Throws<ArgumentNullException>(() => RemeshLoss.Compute(box, null, Edge));
            foreach (double bad in new[] { 0, -1, double.NaN, double.PositiveInfinity })
                Assert.Throws<ArgumentOutOfRangeException>(() => RemeshLoss.Compute(box, box, bad));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameUnderSimilarity_AndRepeated(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Plate(0.4 * Edge), result = Plate(0.3 * Edge, 0.8, 10);
            RemeshLoss one = RemeshLoss.Compute(input, result, Edge);
            DMesh3 a = Invariance.Transformed(input, s), b = Invariance.Transformed(result, s);
            RemeshLoss loss = RemeshLoss.Compute(a, b, s.ApplyLength(Edge)), again = RemeshLoss.Compute(a, b, s.ApplyLength(Edge));
            Assert.Equal(loss, again);
            Assert.True(one.SurfaceLost && loss.SurfaceLost);
            if (s == Similarity.Identity || s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                Assert.Equal(s.ApplyLength(one.InputDistanceFound), loss.InputDistanceFound);
                Assert.Equal(one.VolumeRatio, loss.VolumeRatio);
            }
            Assert.InRange(loss.InputDistanceFound / s.ApplyLength(1), one.InputDistanceFound - 0.051 * Edge, one.InputDistanceFound + 0.051 * Edge);
            Assert.Equal(0.48, loss.VolumeRatio, 4);
        }
    }
}
