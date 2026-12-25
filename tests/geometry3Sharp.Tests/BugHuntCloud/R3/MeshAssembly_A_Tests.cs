using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshAssembly_A_Tests
    {
        static DMesh3 Tet(double height)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0)); m.AppendVertex(new Vector3d(0, 0, height));
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(2, 0, 3);
            return m;
        }

        [Fact]
        public void Decompose_ClosedSolidsThatShareAFace_StaySolidsBesideAnOpenMesh()
        {
            DMesh3 source = Tet(1);
            MeshEditor.Append(source, Tet(2));
            var alone = new MeshAssembly(new DMesh3(source)) { HasNoVoids = true };
            alone.Decompose();
            Assert.Equal(2, alone.ClosedSolids.Count);

            var patch = new DMesh3();
            patch.AppendVertex(new Vector3d(5, 0, 0)); patch.AppendVertex(new Vector3d(6, 0, 0)); patch.AppendVertex(new Vector3d(5, 1, 0));
            patch.AppendTriangle(0, 1, 2);
            MeshEditor.Append(source, patch);
            var assembly = new MeshAssembly(source) { HasNoVoids = true };
            assembly.Decompose();
            Assert.Equal(new[] { 4, 4 }, assembly.ClosedSolids.Select(m => m.TriangleCount).ToArray());
            Assert.Equal(new[] { 1 }, assembly.OpenMeshes.Select(m => m.TriangleCount).ToArray());
        }
    }
}
