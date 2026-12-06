using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshExtrudeLoopFacesTests
    {
        static DMesh3 OpenCylinderNoNormals(int slices = 12)
        {
            DMesh3 m = new OpenCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 1, Slices = slices }.Generate().MakeDMesh();
            m.DiscardVertexNormals();
            Assert.False(m.HasVertexNormals);
            return m;
        }

        [Fact]
        public void MeshExtrudeLoop_PopulatesNewLoopEdges_AndPreservesUpstreamAxisYWhenNoNormals()
        {
            DMesh3 m = OpenCylinderNoNormals(12);
            EdgeLoop top = new MeshBoundaryLoops(m).Loops
                .OrderByDescending(l => l.Vertices.Average(v => m.GetVertex(v).y)).First();

            var observedNormals = new Vector3f[top.Vertices.Length];
            var extrude = new MeshExtrudeLoop(m, top) {
                PositionF = (pos, normal, i) => {
                    observedNormals[i] = normal;
                    return pos + 0.5 * (Vector3d)normal;
                }
            };

            Assert.Equal(ValidationStatus.Ok, extrude.Validate());
            Assert.True(extrude.Extrude());
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));

            // NewLoop.Edges must be populated and pass CheckValidity() (previously null -> NRE).
            Assert.NotNull(extrude.NewLoop);
            Assert.NotNull(extrude.NewLoop.Edges);
            Assert.Equal(top.Vertices.Length, extrude.NewLoop.Edges.Length);
            Assert.True(extrude.NewLoop.CheckValidity(FailMode.ReturnOnly));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(m, extrude.NewLoop));

            // Upstream passes Mesh.GetVertexNormal(vid) == Vector3f.AxisY when the mesh has no normals.
            foreach (Vector3f n in observedNormals)
                Assert.Equal(Vector3f.AxisY, n);
        }

        [Fact]
        public void MeshExtrudeLoop_EmptyLoopAndReuseAfterFailure_CleanState()
        {
            DMesh3 m = OpenCylinderNoNormals(8);
            int vInit = m.VertexCount, tInit = m.TriangleCount;
            // Empty loop keeps upstream behavior: Extrude returns true with empty NewLoop.
            var emptyLoop = new EdgeLoop(m, Array.Empty<int>(), Array.Empty<int>(), false);
            var emptyEx = new MeshExtrudeLoop(m, emptyLoop);
            Assert.True(emptyEx.Extrude());
            Assert.NotNull(emptyEx.NewLoop);
            Assert.Empty(emptyEx.NewLoop.Vertices);
            Assert.Equal(vInit, m.VertexCount);
            Assert.Equal(tInit, m.TriangleCount);

            // Invalid vertex id throws ArgumentOutOfRangeException without mutating Mesh.
            var invalidLoop = new EdgeLoop(m, new[] { 999999 }, Array.Empty<int>(), false);
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshExtrudeLoop(m, invalidLoop).Extrude());
            Assert.Equal(vInit, m.VertexCount);
            Assert.Equal(tInit, m.TriangleCount);

            // Valid boundary loop with null PositionF must throw ArgumentNullException (not NRE) and leave Mesh unchanged (kills M10).
            EdgeLoop top = new MeshBoundaryLoops(m).Loops[0];
            var nullPosEx = new MeshExtrudeLoop(m, top) { PositionF = null };
            Assert.Throws<ArgumentNullException>(() => nullPosEx.Extrude());
            Assert.Equal(vInit, m.VertexCount);
            Assert.Equal(tInit, m.TriangleCount);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));

            // Extrude a valid boundary loop once, then reuse the same object on the same (now interior) loop:
            // second Extrude() must fail cleanly, reset NewLoop/NewTriangles to null, and leave Mesh unchanged.
            var extrude = new MeshExtrudeLoop(m, top) { PositionF = (pos, n, i) => pos + new Vector3d(0, 0.5, 0) };
            Assert.True(extrude.Extrude());
            int vAfter = m.VertexCount, tAfter = m.TriangleCount;

            Assert.False(extrude.Extrude());
            Assert.Null(extrude.NewLoop);
            Assert.Null(extrude.NewTriangles);
            Assert.Equal(vAfter, m.VertexCount);
            Assert.Equal(tAfter, m.TriangleCount);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void MeshExtrudeLoop_AllSimilarities_ProducesValidManifoldExtrusion(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 orig = OpenCylinderNoNormals(10);
            EdgeLoop origTop = new MeshBoundaryLoops(orig).Loops
                .OrderByDescending(l => l.Vertices.Average(v => orig.GetVertex(v).y)).First();

            DMesh3 m = Invariance.Transformed(orig, s);
            EdgeLoop top = EdgeLoop.FromVertices(m, origTop.Vertices);

            var refExtrude = new MeshExtrudeLoop(orig, origTop) { PositionF = (pos, n, i) => pos + 0.5 * Vector3d.AxisY };
            Assert.True(refExtrude.Extrude());

            Vector3d step = s.ApplyDirection(Vector3d.AxisY) * (0.5 * s.Scale);
            var extrude = new MeshExtrudeLoop(m, top) { PositionF = (pos, n, i) => pos + step };
            Assert.True(extrude.Extrude());
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(extrude.NewLoop.CheckValidity(FailMode.ReturnOnly));
            Assert.Equal(orig.TriangleCount, m.TriangleCount);

            double tol = Math.Max(1e-12, 32 * s.Resolution(3.0));
            for (int i = 0; i < origTop.Vertices.Length; ++i) {
                Vector3d refPos = orig.GetVertex(refExtrude.NewLoop.Vertices[i]);
                Vector3d gotPos = m.GetVertex(extrude.NewLoop.Vertices[i]);
                if (s.IsExact)
                    Assert.Equal(s.Apply(refPos), gotPos);
                else
                    Assert.True(s.Inverse(gotPos).Distance(refPos) <= tol, $"{name} vtx {i} err={s.Inverse(gotPos).Distance(refPos)}");
            }
        }

        static DMesh3 CenterPatchBox(out int[] patch)
        {
            DMesh3 box = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(1, 1, 1)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            patch = box.TriangleIndices()
                .Where(tid => {
                    Vector3d c = box.GetTriCentroid(tid);
                    return c.y > 0.99 && Math.Abs(c.x) < 0.4 && Math.Abs(c.z) < 0.4;
                }).ToArray();
            Assert.NotEmpty(patch);
            return box;
        }

        [Fact]
        public void MeshExtrudeFacesAndLoop_KeepUpstreamThrowAndEmptyContracts()
        {
            DMesh3 box = CenterPatchBox(out int[] patch);
            int tBefore = box.TriangleCount, vBefore = box.VertexCount;

            // Empty triangle array keeps upstream behavior: returns true as a no-op.
            Assert.Equal(ValidationStatus.Ok, new MeshExtrudeFaces(box, patch).Validate());
            Assert.Equal(ValidationStatus.Ok, new MeshExtrudeFaces(box, Array.Empty<int>()).Validate());
            Assert.True(new MeshExtrudeFaces(box, Array.Empty<int>()).Extrude());
            Assert.Equal(tBefore, box.TriangleCount);
            Assert.Equal(vBefore, box.VertexCount);

            // Extrude on invalid triangle id throws ArgumentOutOfRangeException like upstream.
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshExtrudeFaces(box, new[] { patch[0], 999999 }).Extrude());

            // Null inputs throw (NullReferenceException -> ArgumentNullException for MeshExtrudeLoop).
            Assert.Throws<ArgumentNullException>(() => new MeshExtrudeFaces(box, (System.Collections.Generic.IEnumerable<int>)null));
            Assert.Throws<ArgumentNullException>(() => new MeshExtrudeLoop(box, null).Extrude());
            Assert.Throws<ArgumentNullException>(() => new MeshExtrudeLoop(box, new EdgeLoop(box)) { PositionF = null }.Extrude());
        }

        [Fact]
        public void MeshExtrudeFaces_ExtrudesClosedManifoldAndSupportsReuse()
        {
            DMesh3 box = CenterPatchBox(out int[] patch);
            double volBefore = MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x;

            var ex = new MeshExtrudeFaces(box, patch) {
                ExtrudedPositionF = (pos, n, vid) => pos + 0.5 * (Vector3d)n
            };
            Assert.True(ex.Extrude());
            Assert.False(ex.JoinIncomplete);
            Assert.NotEmpty(ex.JoinTriangles);
            Assert.True(box.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(box.IsClosed());
            double volMid = MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x;
            Assert.True(volMid > volBefore);

            // Reuse on the same triangles extrudes a second tier cleanly.
            Assert.True(ex.Extrude());
            Assert.False(ex.JoinIncomplete);
            Assert.True(box.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(box.IsClosed());
            Assert.True(MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x > volMid);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void MeshExtrudeFaces_AllSimilarities_ProducesClosedManifold(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 orig = CenterPatchBox(out int[] patch);
            orig.DiscardVertexNormals();

            DMesh3 m = Invariance.Transformed(orig, s);
            m.DiscardVertexNormals();

            var refEx = new MeshExtrudeFaces(orig, patch) {
                ExtrudedPositionF = (pos, n, vid) => pos + 0.4 * (Vector3d)n
            };
            Assert.True(refEx.Extrude());

            var ex = new MeshExtrudeFaces(m, patch) {
                ExtrudedPositionF = (pos, n, vid) => pos + (0.4 * s.Scale) * (Vector3d)n
            };
            Assert.True(ex.Extrude());
            Assert.False(ex.JoinIncomplete);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            Assert.Equal(orig.VertexCount, m.VertexCount);
            Assert.Equal(orig.TriangleCount, m.TriangleCount);

            // Note: ExtrudedPositionF receives Vector3f normals (single precision), so tolerance accounts for float normal rounding.
            double tol = Math.Max(1e-6, 64 * s.Resolution(3.0));
            foreach (int vid in refEx.ExtrudeVertices) {
                Vector3d refPos = orig.GetVertex(vid);
                Vector3d gotPos = m.GetVertex(vid);
                if (s.IsExact)
                    Assert.Equal(s.Apply(refPos), gotPos);
                else
                    Assert.True(s.Inverse(gotPos).Distance(refPos) <= tol, $"{name} vid {vid} err={s.Inverse(gotPos).Distance(refPos)}");
            }
        }
    }
}
