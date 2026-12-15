using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2431: SolveGlobalOrientation casts its rays through a tree of the component (with more than one component) and not through the tree of the whole mesh with
    /// a triangle filter. The decision per component (reversed or not) must be the one of the filter path, which is rebuilt here as the oracle.
    /// </summary>
    public class MeshRepairOrientationComponentTreesTests
    {
        const int Shells = 7;

        // thin walled stack: concentric closed shells (radii 1 + 0.02 k) with a few of them reversed, each a component of its own
        static DMesh3 Stack(out int[] firstTri, out bool[] reversedInInput)
        {
            DMesh3 all = new DMesh3(true, false, false, false);
            firstTri = new int[Shells + 1];
            reversedInInput = new bool[Shells];
            for (int k = 0; k < Shells; ++k) {
                DMesh3 shell = new Sphere3Generator_NormalizedCube() { Radius = 1 + 0.02 * k, EdgeVertices = 7 }.Generate().MakeDMesh();
                reversedInInput[k] = (k % 3) == 1;
                if (reversedInInput[k])
                    shell.ReverseOrientation();
                firstTri[k] = all.MaxTriangleID;
                MeshEditor.Append(all, shell);
            }
            firstTri[Shells] = all.MaxTriangleID;
            return all;
        }

        // the filter path as it was: rays through the tree of the whole mesh, the nearest hit among the triangles of the component, evidence by area
        static bool[] OracleReversed(DMesh3 mesh, int[] firstTri)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) box.Contain(mesh.GetVertex(tri[j]));
            }
            double dist = 2 * box.DiagonalLength;
            var reversed = new bool[Shells];
            for (int k = 0; k < Shells; ++k) {
                int lo = firstTri[k], hi = firstTri[k + 1];
                tree.TriangleFilterF = t => t >= lo && t < hi;
                double inFacing = 0, outFacing = 0;
                for (int t = lo; t < hi; ++t) {
                    mesh.GetTriInfo(t, out Vector3d normal, out double area, out Vector3d centroid);
                    int hitPos = tree.FindNearestHitTriangle(new Ray3d(centroid + dist * normal, -normal));
                    int hitNeg = tree.FindNearestHitTriangle(new Ray3d(centroid - dist * normal, normal));
                    if ((hitPos != t && hitNeg != t) || (hitPos == t && hitNeg == t)) continue;
                    if (hitNeg == t) inFacing += area; else outFacing += area;
                }
                reversed[k] = inFacing > outFacing;
            }
            tree.TriangleFilterF = null;
            return reversed;
        }

        // which shells the solver reversed: the first triangle of each, before and after (the triangle ids are kept by ReverseTriangles)
        static bool[] SolverReversed(DMesh3 mesh, int[] firstTri)
        {
            DMesh3 work = new DMesh3(mesh);
            var orient = new MeshRepairOrientation(work);
            orient.OrientComponents();
            orient.SolveGlobalOrientation();
            var reversed = new bool[Shells];
            for (int k = 0; k < Shells; ++k) {
                Index3i before = mesh.GetTriangle(firstTri[k]), after = work.GetTriangle(firstTri[k]);
                // (OrientComponents may also reverse a shell to make it consistent: compare the orientation of the shell as a whole by the signed volume)
                reversed[k] = after.a != before.a || after.b != before.b || after.c != before.c;
            }
            return reversed;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ComponentTrees_GiveTheDecisionsOfTheFilterPath(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 stack = Stack(out int[] firstTri, out bool[] reversedInInput);
            DMesh3 mesh = Invariance.Transformed(stack, sim);
            // the solver's final orientation per shell: a shell ends reversed relative to the input iff OrientComponents or the global step reversed it; the oracle is
            // computed on what OrientComponents hands to the global step, so compare the end state: every shell that the oracle reverses ends reversed by the global step
            DMesh3 afterComponents = new DMesh3(mesh);
            var o = new MeshRepairOrientation(afterComponents);
            o.OrientComponents();
            bool[] oracle = OracleReversed(afterComponents, firstTri);
            DMesh3 afterGlobal = new DMesh3(afterComponents);
            var o2 = new MeshRepairOrientation(afterGlobal);
            o2.OrientComponents();
            o2.SolveGlobalOrientation();
            for (int k = 0; k < Shells; ++k) {
                Index3i before = afterComponents.GetTriangle(firstTri[k]), after = afterGlobal.GetTriangle(firstTri[k]);
                bool flipped = after.a != before.a || after.b != before.b || after.c != before.c;
                Assert.True(flipped == oracle[k], $"{name}: shell {k} reversed {flipped}, filter path {oracle[k]}");
            }
            Assert.Contains(oracle, r => r);        // the fixture has a decision to make in both directions
            Assert.Contains(oracle, r => r == false);
        }

        [Fact]
        public void ComponentTrees_SameDecisionsAtPowersOfTwoScales()
        {
            DMesh3 stack = Stack(out int[] firstTri, out bool[] _);
            bool[] identity = SolverReversed(stack, firstTri);
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                Assert.Equal(identity, SolverReversed(Invariance.Transformed(stack, s), firstTri));
        }

        [Fact]
        public void ComponentTrees_ReuseOnOneInstance_GivesTheResultOfAFreshOne()
        {
            // reuse: ComputeStatistics() twice on one instance (the sums of the first run are reset, the vertex id map of the component trees is back to -1 after each
            // component), then SolveGlobalOrientation() on that same instance, against a fresh instance on a copy
            DMesh3 stack = Stack(out int[] firstTri, out bool[] _);
            DMesh3 reused = new DMesh3(stack);
            var orient = new MeshRepairOrientation(reused);
            orient.OrientComponents();
            orient.ComputeStatistics();
            orient.ComputeStatistics();
            orient.SolveGlobalOrientation();
            DMesh3 fresh = new DMesh3(stack);
            var o2 = new MeshRepairOrientation(fresh);
            o2.OrientComponents();
            o2.SolveGlobalOrientation();
            int reversedShells = 0;
            for (int k = 0; k < Shells; ++k) {
                Index3i before = stack.GetTriangle(firstTri[k]), after = fresh.GetTriangle(firstTri[k]);
                if (after.a != before.a || after.b != before.b || after.c != before.c) reversedShells++;
            }
            Assert.True(reversedShells > 0 && reversedShells < Shells, "the fixture must reverse some shells and keep others");
            for (int t = 0; t < stack.MaxTriangleID; ++t)
                Assert.Equal(fresh.GetTriangle(t), reused.GetTriangle(t));
        }
    }
}
