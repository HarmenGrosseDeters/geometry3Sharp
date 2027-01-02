using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // issue 3930, F06, F07, OC01: PlanarHoleFiller said true with the hole open or the fill the wrong way round
    public class PlanarHoleFillerTests
    {
        public static IEnumerable<object[]> Similarities() => Similarity.All().Select(s => new object[] { s.Name });
        static Similarity Of(string name) => Similarity.All().Single(s => s.Name == name);

        // two pyramids below the square [0,4]^2 at z = 0 that meet along its diagonal 1-3: an edge the flat fill wants too
        static DMesh3 Trough()
        {
            var mesh = new DMesh3();
            foreach (var v in new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 4, 0),
                                      new Vector3d(0, 4, 0), new Vector3d(1, 1, -2), new Vector3d(3, 3, -2) })
                mesh.AppendVertex(v);
            foreach (var t in new[] { new Index3i(1, 4, 3), new Index3i(1, 0, 4), new Index3i(3, 4, 0),
                                      new Index3i(3, 5, 1), new Index3i(3, 2, 5), new Index3i(1, 5, 2) })
                Assert.True(mesh.AppendTriangle(t) >= 0);
            return mesh;
        }

        static void Attach(DMesh3 mesh, int a, int b, Vector3d p, Vector3d q)
        {
            // a closed tetrahedron that has the edge a-b: the mesh then has that edge with two triangles
            int c = mesh.AppendVertex(p), d = mesh.AppendVertex(q);
            foreach (var t in new[] { new Index3i(a, b, c), new Index3i(b, a, d), new Index3i(a, c, d), new Index3i(c, b, d) })
                Assert.True(mesh.AppendTriangle(t) >= 0);
        }

        static bool Fill(DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            var filler = new PlanarHoleFiller(mesh);
            foreach (EdgeLoop loop in new MeshBoundaryLoops(mesh).Loops)
                filler.AddFillLoop(loop);
            filler.SetPlane(origin, normal);
            return filler.Fill();
        }

        // closed, and neighbours run their shared edge in opposite directions
        static void AssertClosedOriented(DMesh3 mesh)
        {
            var directed = new HashSet<(int, int)>();
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    Assert.True(directed.Add((t[k], t[(k + 1) % 3])), "two triangles run an edge the same way");
            }
            Assert.All(directed, e => Assert.Contains((e.Item2, e.Item1), directed));
        }

        static double Volume(DMesh3 mesh) => MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;

        static void AssertSame(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices().Select(a.GetVertex), b.VertexIndices().Select(b.GetVertex));
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
        }

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Fill_DiagonalTakenByTheMesh_UsesTheOtherOne(string name)
        {
            Similarity s = Of(name);
            DMesh3 mesh = Invariance.Transformed(Trough(), s);
            Assert.True(Fill(mesh, s.Apply(new Vector3d(2, 2, 0)), s.ApplyDirection(Vector3d.AxisZ)));
            AssertClosedOriented(mesh);
            Assert.Equal(8, mesh.TriangleCount);
        }

        [Fact]
        public void Fill_PyramidsCutAtTheirDiagonal_Closes()
        {
            // a block on the trough, cut away again exactly at z = 0
            DMesh3 mesh = Trough();
            int[] top = new[] { new Vector3d(0, 0, 1), new Vector3d(4, 0, 1), new Vector3d(4, 4, 1), new Vector3d(0, 4, 1) }
                .Select(v => mesh.AppendVertex(v)).ToArray();
            for (int i = 0; i < 4; ++i) {
                Assert.True(mesh.AppendTriangle(i, (i + 1) % 4, top[(i + 1) % 4]) >= 0);
                Assert.True(mesh.AppendTriangle(i, top[(i + 1) % 4], top[i]) >= 0);
            }
            Assert.True(mesh.AppendTriangle(top[0], top[1], top[2]) >= 0);
            Assert.True(mesh.AppendTriangle(top[0], top[2], top[3]) >= 0);
            AssertClosedOriented(mesh);

            var cut = new MeshPlaneCut(mesh, Vector3d.Zero, Vector3d.AxisZ);
            Assert.True(cut.Cut());
            Assert.True(new PlanarHoleFiller(cut).Fill());
            AssertClosedOriented(mesh);
            Assert.Equal(8, mesh.TriangleCount);
        }

        [Fact]
        public void Fill_NoFreeDiagonal_ReturnsFalseAndLeavesTheMesh()
        {
            DMesh3 mesh = Trough();
            var rim = new MeshBoundaryLoops(mesh)[0];
            Attach(mesh, 0, 2, new Vector3d(2, 2, 2), new Vector3d(3, 1, 2));
            DMesh3 before = new DMesh3(mesh);
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(rim);
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            Assert.False(filler.Fill());
            AssertSame(before, mesh);
        }

        // a pyramid below the quad, with an open triangle on each of the given quad diagonals
        static (DMesh3 mesh, EdgeLoop rim) Pyramid(Vector3d[] quad, params Index2i[] flaps)
        {
            var mesh = new DMesh3();
            foreach (Vector3d v in quad)
                mesh.AppendVertex(v);
            int apex = mesh.AppendVertex(new Vector3d(0.5, 0.5, -2));
            for (int i = 0; i < 4; ++i)
                Assert.True(mesh.AppendTriangle((i + 1) % 4, i, apex) >= 0);
            EdgeLoop rim = new MeshBoundaryLoops(mesh)[0];
            foreach (Index2i flap in flaps)
                Assert.True(mesh.AppendTriangle(flap.a, flap.b, mesh.AppendVertex(new Vector3d(2, 1, 1 + flap.a))) >= 0);
            return (mesh, rim);
        }

        static readonly Vector3d[] Square = { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 4, 0), new Vector3d(0, 4, 0) };
        // vertex 2 points into the quad: only the diagonal 0-2 lies inside
        static readonly Vector3d[] Arrowhead = { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 4, 0) };

        static bool FillRim(DMesh3 mesh, EdgeLoop rim)
        {
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(rim);
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            return filler.Fill();
        }

        [Theory]
        [InlineData(0, 2)]
        [InlineData(1, 3)]
        public void Fill_DiagonalIsAnOpenEdge_UsesTheOtherOne(int a, int b)
        {
            var (mesh, rim) = Pyramid(Square, new Index2i(a, b));
            int before = mesh.TriangleCount;
            Assert.True(FillRim(mesh, rim));
            Assert.Equal(before + 2, mesh.TriangleCount);
        }

        [Fact]
        public void Fill_BothDiagonalsAreOpenEdges_ReturnsFalse()
        {
            var (mesh, rim) = Pyramid(Square, new Index2i(0, 2), new Index2i(1, 3));
            DMesh3 before = new DMesh3(mesh);
            Assert.False(FillRim(mesh, rim));
            AssertSame(before, mesh);
        }

        [Fact]
        public void Fill_OtherDiagonalOutsideTheHole_ReturnsFalse()
        {
            var (mesh, rim) = Pyramid(Arrowhead, new Index2i(0, 2));
            DMesh3 before = new DMesh3(mesh);
            Assert.False(FillRim(mesh, rim));
            AssertSame(before, mesh);
        }

        [Fact]
        public void Fill_OneOfTwoHolesDoesNotFit_AppendsNeither()
        {
            DMesh3 mesh = Trough();
            Attach(mesh, 0, 2, new Vector3d(2, 2, 2), new Vector3d(3, 1, 2));
            DMesh3 other = Trough();
            MeshTransforms.Translate(other, new Vector3d(10, 0, 0));
            DMesh3 first = new DMesh3(other);
            MeshEditor.Append(first, mesh);
            DMesh3 before = new DMesh3(first);
            var filler = new PlanarHoleFiller(first);
            // the Attach pieces are closed: the two loops are the two rims
            var loops = new MeshBoundaryLoops(first).Loops;
            Assert.Equal(2, loops.Count);
            filler.AddFillLoops(loops);
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            Assert.False(filler.Fill());
            AssertSame(before, first);
        }

        [Fact]
        public void Fill_HoleAlreadyFilled_ReturnsFalse()
        {
            DMesh3 mesh = Trough();
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(new MeshBoundaryLoops(mesh)[0]);
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            Assert.True(filler.Fill());
            DMesh3 filled = new DMesh3(mesh);
            Assert.False(filler.Fill());
            AssertSame(filled, mesh);
        }

        // the box [0,4]^3 without its top
        static DMesh3 OpenBox(Vector3d size)
        {
            var box = new TrivialBox3Generator() { Box = new Box3d(size / 2, size / 2), NoSharedVertices = false }
                .Generate().MakeDMesh();
            foreach (int tid in box.TriangleIndices().ToList())
                if (box.GetTriCentroid(tid).z > size.z - 1e-9)
                    box.RemoveTriangle(tid);
            return box;
        }

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Fill_EitherPlaneNormal_ClosesTheBox(string name)
        {
            Similarity s = Of(name);
            foreach (int sign in new[] { 1, -1 }) {
                DMesh3 mesh = Invariance.Transformed(OpenBox(new Vector3d(4, 4, 4)), s);
                Assert.True(Fill(mesh, s.Apply(new Vector3d(2, 2, 4)), s.ApplyDirection(sign * Vector3d.AxisZ)));
                AssertClosedOriented(mesh);
                double expected = 64 * s.Scale * s.Scale * s.Scale;
                // (MeshMeasurements sums about the origin: only the unshifted frames are exact enough)
                MeshTransforms.Translate(mesh, -s.Apply(Vector3d.Zero));
                Assert.Equal(expected, Volume(mesh), 1e-6 * expected);
            }
        }

        [Fact]
        public void Fill_AfterAFailedOne_ForgetsTheCracks()
        {
            DMesh3 mesh = OpenBox(new Vector3d(4, 4, 4));
            DMesh3 open = new DMesh3(mesh);
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(new MeshBoundaryLoops(mesh)[0]);
            filler.SetPlane(new Vector3d(2, 2, 4.2), Vector3d.AxisZ);
            Assert.False(filler.Fill());
            Assert.True(filler.OutputHasCracks);
            mesh.Copy(open);
            filler.SetPlane(new Vector3d(2, 2, 4), Vector3d.AxisZ);
            Assert.True(filler.Fill());
            Assert.False(filler.OutputHasCracks);
            AssertClosedOriented(mesh);
        }

        // two nested open boxes: a hollow box cut open if the inner one is inside out, a defect if not
        static DMesh3 TwoNestedRims(bool hollow)
        {
            DMesh3 outer = OpenBox(new Vector3d(4, 4, 4)), inner = OpenBox(new Vector3d(2, 2, 3));
            MeshTransforms.Translate(inner, new Vector3d(1, 1, 1));
            if (hollow)
                inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void Fill_HollowBox_Closes(int sign)
        {
            DMesh3 mesh = TwoNestedRims(true);
            Assert.True(Fill(mesh, new Vector3d(0, 0, 4), sign * Vector3d.AxisZ));
            AssertClosedOriented(mesh);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void Fill_RimTriangleTurnedOver_ReturnsFalse(int sign)
        {
            // the rim of one loop says both: no orientation of the fill fits
            DMesh3 mesh = OpenBox(new Vector3d(4, 4, 4));
            var rim = new MeshBoundaryLoops(mesh)[0];
            mesh.ReverseTriOrientation(mesh.GetEdgeT(rim.Edges[0]).a);
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(rim);
            filler.SetPlane(new Vector3d(0, 0, 4), sign * Vector3d.AxisZ);
            Assert.False(filler.Fill());
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void Fill_RimTriangleTurnedOverInOneOfTwoHoles_ReturnsFalse(int turned)
        {
            // both orders: the answer of one fill must not replace that of the other
            DMesh3 mesh = OpenBox(new Vector3d(4, 4, 4)), second = OpenBox(new Vector3d(4, 4, 4));
            MeshTransforms.Translate(second, new Vector3d(10, 0, 0));
            MeshEditor.Append(mesh, second);
            List<EdgeLoop> loops = new MeshBoundaryLoops(mesh).Loops;
            Assert.Equal(2, loops.Count);
            mesh.ReverseTriOrientation(mesh.GetEdgeT(loops[turned].Edges[0]).a);
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoops(loops);
            filler.SetPlane(new Vector3d(0, 0, 4), Vector3d.AxisZ);
            Assert.False(filler.Fill());
        }

        [Fact]
        public void Fill_HoleLoopRunsAgainstItsRim_ReturnsFalse()
        {
            // two boxes, one in the other, both outward: the inner loop given backwards makes it a hole of the outer one
            DMesh3 mesh = TwoNestedRims(false);
            var loops = new MeshBoundaryLoops(mesh).Loops;
            EdgeLoop inner = loops.Single(l => l.Vertices.Any(v => mesh.GetVertex(v).x == 1));
            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(loops.Single(l => l != inner));
            filler.AddFillLoop(EdgeLoop.FromVertices(mesh, Enumerable.Reverse(inner.Vertices).ToArray()));
            filler.SetPlane(new Vector3d(0, 0, 4), Vector3d.AxisZ);
            Assert.False(filler.Fill());
        }

        [Fact]
        public void Fill_TwoHolesOfOppositeSides_EachFillFollowsItsRim()
        {
            DMesh3 mesh = OpenBox(new Vector3d(4, 4, 4)), second = OpenBox(new Vector3d(4, 4, 4));
            MeshTransforms.Translate(second, new Vector3d(10, 0, 0));
            second.ReverseOrientation();
            MeshEditor.Append(mesh, second);
            Assert.True(Fill(mesh, new Vector3d(0, 0, 4), Vector3d.AxisZ));
            AssertClosedOriented(mesh);
        }

        /// <summary> without the merge the fill was turned by the sign of the plane's normal (#3930) </summary>
        [Theory]
        [MemberData(nameof(Similarities))]
        public void Fill_WithoutTheMerge_FollowsTheRimToo(string name)
        {
            Similarity s = Of(name);
            foreach (int sign in new[] { 1, -1 })
                foreach (bool inward in new[] { false, true }) {
                    DMesh3 mesh = Invariance.Transformed(OpenBox(new Vector3d(4, 4, 4)), s);
                    if (inward) mesh.ReverseOrientation();
                    int corners = mesh.VertexCount;
                    var walls = new HashSet<Vector3d>(mesh.TriangleIndices().Select(mesh.GetTriCentroid));
                    var filler = new PlanarHoleFiller(mesh) { MergeFillBoundary = false };
                    filler.AddFillLoop(new MeshBoundaryLoops(mesh)[0]);
                    filler.SetPlane(s.Apply(new Vector3d(2, 2, 4)), s.ApplyDirection(sign * Vector3d.AxisZ));
                    Assert.True(filler.Fill());
                    Assert.False(filler.OutputHasCracks);
                    Assert.Equal(0, filler.FailedMerges);
                    Assert.True(mesh.VertexCount >= corners + 4);       // (not merged: the fill has corners of its own)
                    Vector3d up = s.ApplyDirection(Vector3d.AxisZ) * (inward ? -1 : 1);
                    int[] fill = mesh.TriangleIndices().Where(t => walls.Contains(mesh.GetTriCentroid(t)) == false).ToArray();
                    Assert.Equal(2, fill.Length);
                    Assert.All(fill, t => Assert.True(mesh.GetTriNormal(t).Dot(up) > 0.999));
                }
            // a plane beside the rim: nothing is merged, so there is no crack to report
            DMesh3 open = OpenBox(new Vector3d(4, 4, 4));
            var beside = new PlanarHoleFiller(open) { MergeFillBoundary = false };
            beside.AddFillLoop(new MeshBoundaryLoops(open)[0]);
            beside.SetPlane(new Vector3d(2, 2, 4.2), Vector3d.AxisZ);
            Assert.True(beside.Fill());
            Assert.False(beside.OutputHasCracks);
        }

        /// <summary> a rim that says both ways is a failure only with the merge, which would join a part of it the wrong way </summary>
        [Fact]
        public void Fill_WithoutTheMerge_TakesARimThatDisagrees()
        {
            foreach (bool merge in new[] { false, true }) {
                DMesh3 mesh = OpenBox(new Vector3d(4, 4, 4));
                var rim = new MeshBoundaryLoops(mesh)[0];
                mesh.ReverseTriOrientation(mesh.GetEdgeT(rim.Edges[0]).a);
                int walls = mesh.TriangleCount;
                var filler = new PlanarHoleFiller(mesh) { MergeFillBoundary = merge };
                filler.AddFillLoop(rim);
                filler.SetPlane(new Vector3d(0, 0, 4), Vector3d.AxisZ);
                Assert.Equal(merge == false, filler.Fill());
                Assert.Equal(walls + 2, mesh.TriangleCount);
            }
        }

        [Fact]
        public void PlanarHoleFillerToAttributeBaker_PlusXFace_ProducesPlusXNormalsAndOpenAO()
        {
            var gen = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                NoSharedVertices = false
            };
            DMesh3 high = gen.Generate().MakeDMesh();
            Assert.True(high.HasVertexNormals);

            var toRemove = new List<int>();
            foreach (int tid in high.TriangleIndices()) {
                if (high.GetTriCentroid(tid).x > 0.99)
                    toRemove.Add(tid);
            }
            Assert.Equal(2, toRemove.Count);
            foreach (int tid in toRemove)
                high.RemoveTriangle(tid);

            var loops = new MeshBoundaryLoops(high);
            Assert.Equal(1, loops.Count);

            var filler = new PlanarHoleFiller(high) { FillTargetEdgeLen = 0.25 };
            filler.SetPlane(new Vector3d(1, 0.5, 0.5), Vector3d.AxisX);
            filler.AddFillLoop(loops[0]);
            Assert.True(filler.Fill());
            Assert.True(high.IsClosed());

            var low = new DMesh3(MeshComponents.VertexNormals | MeshComponents.VertexUVs);
            int l0 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(0, 0) });
            int l1 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(1, 0) });
            int l2 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 1)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(1, 1) });
            int l3 = low.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 1)) { bHaveN = true, n = Vector3f.AxisX, bHaveUV = true, uv = new Vector2f(0, 1) });
            low.AppendTriangle(l0, l1, l2);
            low.AppendTriangle(l0, l2, l3);

            var baker = new MeshAttributeBaker {
                HighPoly = high,
                LowPoly = low,
                Width = 16,
                Height = 16,
                DilationPixels = 0,
                Channels = BakeChannels.ObjectSpaceNormal | BakeChannels.AmbientOcclusion
            };
            Assert.True(baker.Compute());
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);

            int px = 8 * 16 + 8;
            float nx = baker.ObjectSpaceNormals[px * 3 + 0];
            float ny = baker.ObjectSpaceNormals[px * 3 + 1];
            float ao = baker.AmbientOcclusion[px];
            Assert.True(nx > 0.9f && ao > 0.9f,
                $"Expected outward normal (+1,0,0) and open AO=1.0 on filled +X face, got normal=({nx},{ny},...), AO={ao}");
        }

        [Theory]
        [InlineData(1, true)]
        [InlineData(-1, true)]
        [InlineData(1, false)]
        [InlineData(-1, false)]
        public void Fill_SlantedFace_SetsFilledSurfaceNormalsAndPreservesOldNormals(int planeSign, bool merge)
        {
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, -1).Normalized, 37.0);
            Vector3d nSlant = (rot * Vector3d.AxisZ).Normalized;
            Vector3d planePt = rot * new Vector3d(2, 2, 4);
            Vector3f sentinel = new Vector3f(0.26726124f, 0.5345225f, 0.8017837f);

            DMesh3 mesh = OpenBox(new Vector3d(4, 4, 4));
            foreach (int v in mesh.VertexIndices().ToList())
                mesh.SetVertex(v, rot * mesh.GetVertex(v));
            mesh.EnableVertexNormals(sentinel);
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertexNormal(v, sentinel);
            var oldVerts = new HashSet<int>(mesh.VertexIndices());

            var filler = new PlanarHoleFiller(mesh) {
                MergeFillBoundary = merge,
                FillTargetEdgeLen = 1.0
            };
            filler.AddFillLoop(new MeshBoundaryLoops(mesh)[0]);
            filler.SetPlane(planePt, planeSign * nSlant);
            Assert.True(filler.Fill());
            if (merge)
                AssertClosedOriented(mesh);

            int newCount = 0;
            foreach (int v in mesh.VertexIndices()) {
                if (oldVerts.Contains(v)) {
                    Assert.Equal(sentinel, mesh.GetVertexNormal(v));
                } else {
                    ++newCount;
                    Vector3f actual = mesh.GetVertexNormal(v);
                    Assert.True(actual.IsFinite && Math.Abs(actual.Length - 1.0f) < 1e-3f);
                    Assert.True(actual.Dot((Vector3f)nSlant) > 0.999f,
                        $"Expected slanted outward normal {nSlant}, got {actual} (sign={planeSign}, merge={merge})");
                }
            }
            Assert.True(newCount > 0);
        }

        [Fact]
        public void Fill_MeshWithoutNormals_LeavesNormalsDisabled()
        {
            DMesh3 mesh = new DMesh3(OpenBox(new Vector3d(4, 4, 4)), false, MeshComponents.None);
            Assert.False(mesh.HasVertexNormals);
            var filler = new PlanarHoleFiller(mesh) { FillTargetEdgeLen = 1.0 };
            filler.AddFillLoop(new MeshBoundaryLoops(mesh)[0]);
            filler.SetPlane(new Vector3d(2, 2, 4), Vector3d.AxisZ);
            Assert.True(filler.Fill());
            Assert.False(mesh.HasVertexNormals);
            AssertClosedOriented(mesh);
        }
    }
}
