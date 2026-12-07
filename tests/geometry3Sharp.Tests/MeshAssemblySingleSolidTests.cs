using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R45 (MeshAssembly.Decompose missing return for a single closed solid).
    /// </summary>
    public class MeshAssemblySingleSolidTests
    {
        static DMesh3 TwoGroupSphere(Vector3d center, double radius = 1.0, int edgeVertices = 6)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVertices };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            if (center != Vector3d.Zero)
                MeshTransforms.Translate(m, center);
            m.EnableTriangleGroups();
            foreach (int t in m.TriangleIndices())
                m.SetTriangleGroup(t, m.GetTriCentroid(t).z > center.z ? 11 : 22);
            return m;
        }

        [Fact]
        public void SingleClosedSolid_PreservesOriginalFaceGroupsAndIds()
        {
            DMesh3 sphere = TwoGroupSphere(Vector3d.Zero);
            var asm = new MeshAssembly(sphere);
            asm.Decompose();

            Assert.Empty(asm.OpenMeshes);
            Assert.Single(asm.ClosedSolids);
            DMesh3 solid = asm.ClosedSolids[0];
            Assert.True(solid.IsClosed());
            Assert.True(solid.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(solid.HasTriangleGroups);
            Assert.Equal(sphere.VertexCount, solid.VertexCount);
            Assert.Equal(sphere.TriangleCount, solid.TriangleCount);

            HashSet<int> groups = FaceGroupUtil.FindAllGroups(solid);
            Assert.Equal(new HashSet<int> { 11, 22 }, groups);

            int posCount = solid.TriangleIndices().Count(t => solid.GetTriangleGroup(t) == 11);
            int negCount = solid.TriangleIndices().Count(t => solid.GetTriangleGroup(t) == 22);
            Assert.Equal(sphere.TriangleIndices().Count(t => sphere.GetTriangleGroup(t) == 11), posCount);
            Assert.Equal(sphere.TriangleIndices().Count(t => sphere.GetTriangleGroup(t) == 22), negCount);
        }

        [Fact]
        public void SingleClosedSolidWithOpenPatch_PreservesSolidFaceGroupsAndSeparatesOpenMesh()
        {
            DMesh3 combined = TwoGroupSphere(Vector3d.Zero);
            var patchGen = new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = 3 };
            DMesh3 patch = patchGen.Generate().MakeDMesh();
            MeshTransforms.Translate(patch, new Vector3d(5, 0, 0));
            MeshEditor.Append(combined, patch);

            var asm = new MeshAssembly(combined);
            asm.Decompose();

            Assert.Single(asm.ClosedSolids);
            Assert.Single(asm.OpenMeshes);
            Assert.True(asm.ClosedSolids[0].IsClosed());
            Assert.True(asm.ClosedSolids[0].CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(new HashSet<int> { 11, 22 }, FaceGroupUtil.FindAllGroups(asm.ClosedSolids[0]));
            Assert.False(asm.OpenMeshes[0].IsClosed());
        }

        [Fact]
        public void SingleClosedSolid_WithoutGroupsMatchesMaster_AndHasNoVoidsKeepsGroups()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 };
            gen.Generate();
            DMesh3 sphereNoGroups = gen.MakeDMesh();
            sphereNoGroups.DiscardTriangleGroups();
            Assert.False(sphereNoGroups.HasTriangleGroups);

            // With default HasNoVoids=false, a group-less single solid keeps master's process_solids output
            // (FaceGroups enabled with all triangles in the first allocated group, 0).
            var asm = new MeshAssembly(sphereNoGroups);
            asm.Decompose();
            Assert.Single(asm.ClosedSolids);
            Assert.True(asm.ClosedSolids[0].HasTriangleGroups);
            Assert.Equal(new HashSet<int> { 0 }, FaceGroupUtil.FindAllGroups(asm.ClosedSolids[0]));
            Assert.True(asm.ClosedSolids[0].IsClosed());
            Assert.True(asm.ClosedSolids[0].CheckValidity(false, FailMode.ReturnOnly));

            // With HasNoVoids=true, a group-less single solid stays group-less (process_solids_novoid).
            var asmNoVoidNoGroups = new MeshAssembly(sphereNoGroups) { HasNoVoids = true };
            asmNoVoidNoGroups.Decompose();
            Assert.Single(asmNoVoidNoGroups.ClosedSolids);
            Assert.False(asmNoVoidNoGroups.ClosedSolids[0].HasTriangleGroups);
            Assert.True(asmNoVoidNoGroups.ClosedSolids[0].IsClosed());

            DMesh3 sphereWithGroups = TwoGroupSphere(Vector3d.Zero, 1.0, 4);
            var asmNoVoid = new MeshAssembly(sphereWithGroups) { HasNoVoids = true };
            asmNoVoid.Decompose();
            Assert.Single(asmNoVoid.ClosedSolids);
            Assert.Equal(new HashSet<int> { 11, 22 }, FaceGroupUtil.FindAllGroups(asmNoVoid.ClosedSolids[0]));
        }

        [Fact]
        public void TwoClosedSolids_KeepsExistingCombinedAndNoVoidBehaviour()
        {
            DMesh3 two = TwoGroupSphere(Vector3d.Zero);
            DMesh3 second = TwoGroupSphere(new Vector3d(4, 0, 0));
            MeshEditor.Append(two, second);

            var combinedAsm = new MeshAssembly(two) { HasNoVoids = false };
            combinedAsm.Decompose();
            Assert.Single(combinedAsm.ClosedSolids);
            Assert.Equal(2, FaceGroupUtil.FindAllGroups(combinedAsm.ClosedSolids[0]).Count);
            Assert.True(combinedAsm.ClosedSolids[0].IsClosed());

            var separateAsm = new MeshAssembly(two) { HasNoVoids = true };
            separateAsm.Decompose();
            Assert.Equal(2, separateAsm.ClosedSolids.Count);
            Assert.All(separateAsm.ClosedSolids, s => Assert.True(s.IsClosed()));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SingleClosedSolid_AllSimilarities_PreservesFaceGroupsAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 baseSphere = TwoGroupSphere(Vector3d.Zero, 1.0, 4);
            var refAsm = new MeshAssembly(baseSphere);
            refAsm.Decompose();
            DMesh3 refSolid = refAsm.ClosedSolids[0];

            DMesh3 moved = Invariance.Transformed(baseSphere, s);
            var asm = new MeshAssembly(moved);
            asm.Decompose();

            Assert.Single(asm.ClosedSolids);
            Assert.Empty(asm.OpenMeshes);
            DMesh3 solid = asm.ClosedSolids[0];
            Assert.True(solid.IsClosed());
            Assert.True(solid.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int v in solid.VertexIndices())
                Assert.True(solid.GetVertex(v).IsFinite);
            Assert.Equal(new HashSet<int> { 11, 22 }, FaceGroupUtil.FindAllGroups(solid));

            if (s.IsExact) {
                DMesh3 back = Invariance.MappedBack(solid, s);
                Assert.Equal("", Invariance.Difference(refSolid, back));
            }
        }
    }
}
