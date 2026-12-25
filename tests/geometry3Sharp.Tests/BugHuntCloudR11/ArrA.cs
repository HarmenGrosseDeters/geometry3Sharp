using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11
{
    public class ArrA_01_HBitArrayClearLosesNeighbours
    {
        // Promise (HBitArray, class summary): "at level N, a '0' means that no bits are true in level N-1";
        // Set(): "only clear the parent bit if the entire child block became zero".
        // Input: 100 bits, set 5 and 40, clear 5. Bit 40 is still true, so the enumeration must give exactly {40}.
        // The code clears the top-level bit as soon as the word of bit 5 (bits 0..31) is empty, although the word of bit 40 is not:
        // expected return of the code: an empty enumeration (TrueCount is 1, Contains(40) is true).
        [Fact]
        public void Enumeration_still_gives_the_other_bits_after_one_is_cleared()
        {
            HBitArray bits = new HBitArray(100);
            bits.Add(5);
            bits.Add(40);
            bits.Set(5, false);

            Assert.Equal(1, bits.TrueCount);
            Assert.True(bits.Contains(40));

            string actual = string.Join(",", bits.Select(i => i.ToString()).ToArray());
            Assert.True(actual == "40", "enumeration after Add(5), Add(40), Set(5,false): expected {40}, actual {" + actual + "}");
        }
    }


    public class ArrA_02_DVectorArray3iSetDoesNotGrow
    {
        // Promise (DVectorArray3): "convenient 3-element set/get access"; its Set(i,a,b,c) uses vector.insert, which grows the vector. DVectorArray3d/3f/2d/2f and
        // DIndexArray2i use it. DVectorArray3i and DIndexArray3i hide it with Set(i,a,b,c,bCycle), which writes with vector[...] and does not grow.
        // Input: empty array, a[0] = (1,2,3). One element was set, so Count is 1 and AsVector3i() gives (1,2,3).
        // Expected return of the code: Count 0 (the value is in the spare part of the first block, the next Append overwrites it).
        [Fact]
        public void Setting_element_0_of_an_empty_DVectorArray3i_adds_it()
        {
            DVectorArray3d sibling = new DVectorArray3d();
            sibling[0] = new Vector3d(1, 2, 3);
            Assert.Equal(1, sibling.Count);         // the double version grows

            DVectorArray3i a = new DVectorArray3i();
            a[0] = new Vector3i(1, 2, 3);
            Assert.True(a.Count == 1, "DVectorArray3i: Count after a[0] = (1,2,3): expected 1, actual " + a.Count);
            Assert.Equal(new Vector3i(1, 2, 3), a.AsVector3i().First());
        }

        // The same in DIndexArray3i. Set(0,..), then Append: expected two elements, (1,2,3) and (7,8,9).
        // Expected return of the code: Count 1, element 0 is (7,8,9).
        [Fact]
        public void Append_after_Set_keeps_the_element_of_a_DIndexArray3i()
        {
            DIndexArray3i a = new DIndexArray3i();
            a.Set(0, 1, 2, 3);
            a.Append(7, 8, 9);
            Assert.True(a.Count == 2 && a[0] == new Index3i(1, 2, 3),
                "DIndexArray3i after Set(0,1,2,3), Append(7,8,9): expected Count 2 and a[0] = [1,2,3], actual Count " + a.Count + " and a[0] = " + a[0]);
        }
    }


    public class ArrA_03_IndexMapContainsOutOfBounds
    {
        static string Ask(IndexMap map, int index)
        {
            try {
                return map.Contains(index) ? "true" : "false";
            } catch (Exception e) {
                return e.GetType().Name;
            }
        }

        // Promise (IndexMap.Contains): "either: returns false if index is out-of-bounds" (either = dense and sparse variant).
        // Input: a map from an array of 2 entries (MaxIndex left at its default), index 2. Out of bounds, so false.
        // Expected return of the code: IndexOutOfRangeException (the bound is only checked if MaxIndex > 0).
        [Fact]
        public void Index_past_the_end_of_a_map_from_an_array_is_not_contained()
        {
            IndexMap map = new IndexMap(new int[] { 5, 6 });
            Assert.Equal("true", Ask(map, 1));
            string actual = Ask(map, 2);
            Assert.True(actual == "false", "IndexMap(int[2]).Contains(2): expected false, actual " + actual);
        }

        // Same promise, map of an empty mesh (MaxVertexID 0): every index is out of bounds, so false.
        // Expected return of the code: IndexOutOfRangeException.
        [Fact]
        public void Empty_dense_map_contains_nothing()
        {
            string actual = Ask(new IndexMap(0, 0), 0);
            Assert.True(actual == "false", "IndexMap(0, 0).Contains(0): expected false, actual " + actual);
        }
    }


    public class ArrA_04_CompactCopyMapContains
    {
        // Promise (DMesh3.CompactInfo): "MapV maps vertex IDs of the source mesh to vertex IDs of this mesh";
        // IndexMap.Contains, dense variant: "returns true unless you have set index to InvalidIndex", false only "if index is out-of-bounds".
        // Input: two separate triangles (vertices 0,1,2 and 3,4,5), the first one removed with its vertices, then CompactCopy. The source ids 3,4,5 map to 0,1,2,
        // so all three are contained. CompactCopy gives the vertex count of the NEW mesh (3) as the bound of the SOURCE ids.
        // Expected return of the code: MapV[3..5] = 0,1,2, but Contains is false for 3, 4 and 5.
        [Fact]
        public void Map_of_CompactCopy_contains_the_vertices_it_maps()
        {
            DMesh3 source = new DMesh3();
            for (int k = 0; k < 2; ++k) {
                source.AppendVertex(new Vector3d(10 * k, 0, 0));
                source.AppendVertex(new Vector3d(10 * k + 1, 0, 0));
                source.AppendVertex(new Vector3d(10 * k, 1, 0));
            }
            int t0 = source.AppendTriangle(0, 1, 2);
            source.AppendTriangle(3, 4, 5);
            source.RemoveTriangle(t0);
            Assert.False(source.IsVertex(0));
            Assert.True(source.IsVertex(3) && source.IsVertex(4) && source.IsVertex(5));

            DMesh3 compact = new DMesh3();
            DMesh3.CompactInfo info = compact.CompactCopy(source);
            IndexMap map = Assert.IsType<IndexMap>(info.MapV);
            for (int vid = 3; vid < 6; ++vid) {
                Assert.Equal(source.GetVertex(vid), compact.GetVertex(map[vid]));      // the map itself is right
                Assert.True(map.Contains(vid), "CompactCopy map: Contains(" + vid + "): expected true (it maps to " + map[vid] + "), actual false");
            }
        }
    }


    public class ArrA_05_ListWrappersToArray
    {
        // OPEN CONTRACT: CopyTo throws NotImplementedException ("could be implemented..."), but IsReadOnly lists of .NET can be copied, and
        // LINQ ToArray()/ToList() and new List<int>(..) call CopyTo for every ICollection.
        // Promise (IntSequence): "IList wrapper for an Interval1i, ie sequential list of integers"; Range(3) = [0, 2], so ToArray() is {0,1,2}.
        // Expected return of the code: NotImplementedException.
        [Fact]
        public void IntSequence_ToArray_gives_the_integers()
        {
            string actual;
            try {
                actual = string.Join(",", IntSequence.Range(3).ToArray().Select(i => i.ToString()).ToArray());
            } catch (NotImplementedException e) {
                actual = e.GetType().Name;
            }
            Assert.True(actual == "0,1,2", "IntSequence.Range(3).ToArray(): expected 0,1,2, actual " + actual);
        }

        // MappedList: "IList wrapper that remaps values via a Func"; list {2,0} with map {10,11,12} is {12,10}.
        // Expected return of the code: NotImplementedException.
        [Fact]
        public void MappedList_ToArray_gives_the_mapped_values()
        {
            string actual;
            try {
                MappedList list = new MappedList(new List<int> { 2, 0 }, new int[] { 10, 11, 12 });
                actual = string.Join(",", list.ToArray().Select(i => i.ToString()).ToArray());
            } catch (NotImplementedException e) {
                actual = e.GetType().Name;
            }
            Assert.True(actual == "12,10", "MappedList({2,0}, {10,11,12}).ToArray(): expected 12,10, actual " + actual);
        }
    }
}
