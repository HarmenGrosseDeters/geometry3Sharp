using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    internal static class FaceSelB_Meshes
    {
        // triangle i has the vertices i, i+1, i+2: triangles i and j share a vertex exactly when |i-j| <= 2
        public static DMesh3 Strip(int nTris)
        {
            DMesh3 mesh = new DMesh3();
            for (int i = 0; i < nTris + 2; ++i)
                mesh.AppendVertex(new Vector3d(0.5 * i, (i % 2 == 0) ? 0 : -1, 0));
            for (int i = 0; i < nTris; ++i) {
                int tid = (i % 2 == 0) ? mesh.AppendTriangle(i, i + 1, i + 2) : mesh.AppendTriangle(i + 1, i, i + 2);
                Assert.Equal(i, tid);
            }
            return mesh;
        }

        // the 3 faces at a, then the face b c d
        public static void AppendTetrahedron(DMesh3 mesh, int a, int b, int c, int d)
        {
            Assert.True(mesh.AppendTriangle(a, c, b) >= 0);
            Assert.True(mesh.AppendTriangle(a, b, d) >= 0);
            Assert.True(mesh.AppendTriangle(a, d, c) >= 0);
            Assert.True(mesh.AppendTriangle(b, c, d) >= 0);
        }

        public static string Show(IEnumerable<int> ids)
        {
            return "{" + string.Join(",", ids.OrderBy(x => x).Select(x => x.ToString()).ToArray()) + "}";
        }
    }


    // Promise: "Expand selection by N vertex one-rings."
    // Input: strip of 20 triangles; select 0, expand by 2 rings; DeselectAll, select 2, expand by 2 rings on the same object.
    // Exact: one ring reaches |i-j| <= 2, two rings |i-j| <= 4, so from triangle 2: {0,...,6}.
    // Code: the bitmap still has 0..4 marked from the first call, ring 1 adds nothing: {2}.
    public class FaceSelB_01_ExpandRingsSecondCall
    {
        [Fact]
        public void SecondExpandOnSameSelectionIsComplete()
        {
            DMesh3 mesh = FaceSelB_Meshes.Strip(20);
            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(0);
            sel.ExpandToOneRingNeighbours(2);
            Assert.Equal("{0,1,2,3,4}", FaceSelB_Meshes.Show(sel));

            sel.DeselectAll();
            sel.Select(2);
            sel.ExpandToOneRingNeighbours(2);
            string actual = FaceSelB_Meshes.Show(sel);
            Assert.True(actual == "{0,1,2,3,4,5,6}", "expected {0,1,2,3,4,5,6}, actual " + actual);
        }
    }


    // Promise: "Find any "bowtie" vertices - ie vertex v such [that] there is multiple spans of triangles selected in v's triangle
    // one-ring - and deselect those one-rings. Returns true if selection was modified."
    // Input: two tetrahedra that touch in vertex 0 (triangles 0-2 and 4-6 are at vertex 0, 3 and 7 are not); selected are 0,1,2,3 and 4.
    // Exact: the selected triangles at vertex 0 are two spans, {0,1,2} (closed fan) and {4}, which share no edge. So the one-ring
    // {0,1,2,4,5,6} is deselected, {3} is left and the return value is true.
    // Code: counts border edges at vertex 0: 0 from the closed fan + 2 from triangle 4 = 2, not > 2: returns false, {0,1,2,3,4} stays.
    public class FaceSelB_02_BowtieWithClosedFan
    {
        [Fact]
        public void ClosedFanAndSecondSpanIsBowtie()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 1));
            mesh.AppendVertex(new Vector3d(0, 1, 1));
            mesh.AppendVertex(new Vector3d(-1, -1, 1));
            mesh.AppendVertex(new Vector3d(1, 0, -1));
            mesh.AppendVertex(new Vector3d(-1, -1, -1));
            mesh.AppendVertex(new Vector3d(0, 1, -1));
            FaceSelB_Meshes.AppendTetrahedron(mesh, 0, 1, 2, 3);
            FaceSelB_Meshes.AppendTetrahedron(mesh, 0, 4, 5, 6);

            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(new int[] { 0, 1, 2, 3, 4 });
            bool modified = sel.RemoveBowties();
            string actual = FaceSelB_Meshes.Show(sel);
            Assert.True(modified && actual == "{3}", "expected True {3}, actual " + modified + " " + actual);
        }
    }


    // Promise: "find set of tris just outside border of selection"
    // Input: tetrahedron, faces 0,1,2 selected.
    // Exact: the only triangle outside is face 3, so the set is {3}, 1 entry.
    // Code: adds face 3 once for each of its 3 selected neighbours: {3,3,3}.
    public class FaceSelB_03_NeighbourTrisDuplicates
    {
        [Fact]
        public void NeighbourTrisListsEachTriangleOnce()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 1));
            mesh.AppendVertex(new Vector3d(0, 1, 1));
            mesh.AppendVertex(new Vector3d(-1, -1, 1));
            FaceSelB_Meshes.AppendTetrahedron(mesh, 0, 1, 2, 3);

            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(new int[] { 0, 1, 2 });
            List<int> nbrs = sel.FindNeighbourTris();
            string actual = FaceSelB_Meshes.Show(nbrs);
            Assert.True(actual == "{3}", "expected {3}, actual " + actual);
        }
    }


    // Promise: the name, ClipFins(bClipLoners = true): selected triangles without a selected neighbour are clipped.
    // Input: strip of 5 triangles, only triangle 2 selected (neighbours 1 and 3, third edge on the mesh boundary).
    // Exact: triangle 2 has no selected neighbour, it is a loner: returns true, nothing stays selected.
    // Code: asks for 3 unselected neighbours, here there are 2 and a boundary edge: returns false, {2} stays.
    public class FaceSelB_04_LonerAtMeshBoundary
    {
        [Fact]
        public void LonerWithBoundaryEdgeIsClipped()
        {
            DMesh3 mesh = FaceSelB_Meshes.Strip(5);
            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(2);
            bool clipped = sel.ClipFins(true);
            string actual = FaceSelB_Meshes.Show(sel);
            Assert.True(clipped && actual == "{}", "expected True {}, actual " + clipped + " " + actual);
        }
    }
}
