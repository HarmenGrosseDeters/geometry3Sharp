using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    static class ArrB_Helper
    {
        // two separate triangles, (0,1,2) and (3,4,5); the first is removed with its vertices, so 3, 4, 5 are left
        public static DMesh3 MeshWithGap()
        {
            DMesh3 mesh = new DMesh3();
            for (int k = 0; k < 2; ++k) {
                int a = mesh.AppendVertex(new Vector3d(5 * k, 0, 0));
                int b = mesh.AppendVertex(new Vector3d(5 * k + 1, 0, 0));
                int c = mesh.AppendVertex(new Vector3d(5 * k, 1, 0));
                mesh.AppendTriangle(a, b, c);
            }
            mesh.RemoveTriangle(0);
            return mesh;
        }

        public static void CheckMap(DMesh3 source, DMesh3 copy, IndexMap map)
        {
            foreach (int vid in source.VertexIndices()) {
                Assert.True(copy.GetVertex(map[vid]) == source.GetVertex(vid),
                    "setup: MapV[" + vid + "] = " + map[vid] + " is not the same point");
                Assert.True(map.Contains(vid),
                    "MapV.Contains(" + vid + "): expected True (MapV[" + vid + "] = " + map[vid] + "), actual False");
            }
        }
    }


    // Promise (DMesh3.CompactInfo): "MapV maps vertex IDs of the source mesh to vertex IDs of this mesh";
    // (IndexMap.Contains): "dense variant: returns true unless you have set index to InvalidIndex".
    // Input: vertices 3, 4, 5 are left of 0..5. Exact map: 3 -> 0, 4 -> 1, 5 -> 2, so Contains is true for 3, 4 and 5.
    // The code gives the map the MaxVertexID of the copy (3) as its bound, not that of the source (6): Contains(3), (4), (5) are false.
    public class ArrB_01_CompactCopyMapContains
    {
        [Fact]
        public void CompactCopy_MapContainsEverySourceVertex()
        {
            DMesh3 source = ArrB_Helper.MeshWithGap();
            DMesh3 copy = new DMesh3();
            DMesh3.CompactInfo info = copy.CompactCopy(source);
            ArrB_Helper.CheckMap(source, copy, (IndexMap)info.MapV);
        }

        // the same line in the sibling Copy(IMesh, MeshHints)
        [Fact]
        public void CopyIMesh_MapContainsEverySourceVertex()
        {
            DMesh3 source = ArrB_Helper.MeshWithGap();
            DMesh3 copy = new DMesh3();
            DMesh3.CompactInfo info = copy.Copy((IMesh)source, MeshHints.None);
            ArrB_Helper.CheckMap(source, copy, (IndexMap)info.MapV);
        }

        // Promise (MeshEditor.AppendMesh): "vertices of appendMesh that are in mergeMapV are not appended".
        // All 3 vertices are in the map, so the copy keeps 3 vertices. The code appends all 3 again: 6.
        [Fact]
        public void AppendMesh_WeldsAlongTheMap()
        {
            DMesh3 source = ArrB_Helper.MeshWithGap();
            DMesh3 copy = new DMesh3();
            DMesh3.CompactInfo info = copy.CompactCopy(source);
            int[] mapV;
            new MeshEditor(copy).AppendMesh(source, (IndexMap)info.MapV, out mapV);
            Assert.True(copy.VertexCount == 3, "VertexCount: expected 3, actual " + copy.VertexCount);
        }
    }


    // Promise (IndexMap.Contains): "either: returns false if index is out-of-bounds".
    // The code compares only with MaxIndex, only if that is above 0, and never with 0: an IndexOutOfRangeException instead of false.
    public class ArrB_02_IndexMapContainsOutOfBounds
    {
        static void ExpectFalse(IndexMap map, int index, string name)
        {
            bool result = true;
            Exception ex = Record.Exception(() => { result = map.Contains(index); });
            Assert.True(ex == null && result == false, name + ".Contains(" + index + "): expected False, actual "
                + (ex == null ? result.ToString() : ex.GetType().Name));
        }

        // a map of 3 entries (ids 0..2), with the default MaxIndex = -1: 3 is out of bounds
        [Fact]
        public void GivenArray_IndexAfterEnd()
        {
            IndexMap map = new IndexMap(new int[] { 2, 0, 1 });
            Assert.True(map.Contains(2), "Contains(2): expected True, actual False");
            ExpectFalse(map, 3, "IndexMap({2,0,1})");
        }

        // the map of an empty mesh (MaxVertexID = 0) contains nothing
        [Fact]
        public void EmptyMap()
        {
            ExpectFalse(new IndexMap(false, 0), 0, "IndexMap(false, 0)");
        }

        // DMesh3.InvalidID = -1 is out of bounds; the sparse map says false
        [Fact]
        public void MinusOne_DenseAsSparse()
        {
            ExpectFalse(new IndexMap(true, 3), -1, "sparse IndexMap(true, 3)");
            ExpectFalse(new IndexMap(false, 3), -1, "dense IndexMap(false, 3)");
        }
    }


    // OpenContract: no comment says what happens to the values. Array.Resize, DVector.resize and the sibling DVectorArray3.Resize keep them.
    // Input: (1,2,3), (4,5,6), then one more element. Expected: the first two stay. The code makes a new array: all are 0.
    public class ArrB_03_ResizeKeepsValues
    {
        static void Check<T>(T[] expected, T[] actual, string name)
        {
            Assert.True(expected.SequenceEqual(actual.Take(expected.Length)), name + ".Resize(3): expected the start to stay "
                + string.Join(" ", expected) + ", actual " + string.Join(" ", actual));
        }

        [Fact]
        public void VectorArray3()
        {
            VectorArray3d v = new VectorArray3d(new double[] { 1, 2, 3, 4, 5, 6 });
            v.Resize(3);
            Check(new double[] { 1, 2, 3, 4, 5, 6 }, v.array, "VectorArray3d");
        }

        [Fact]
        public void VectorArray2()
        {
            VectorArray2d v = new VectorArray2d(new double[] { 1, 2, 3, 4 });
            v.Resize(3);
            Check(new double[] { 1, 2, 3, 4 }, v.array, "VectorArray2d");
        }

        [Fact]
        public void VectorArray4()
        {
            IndexArray4i v = new IndexArray4i(new int[] { 1, 2, 3, 4, 5, 6, 7, 8 });
            v.Resize(3);
            Check(new int[] { 1, 2, 3, 4, 5, 6, 7, 8 }, v.array, "IndexArray4i");
        }
    }
}
