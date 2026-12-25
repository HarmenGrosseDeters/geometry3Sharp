using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.OpenContract
{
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
