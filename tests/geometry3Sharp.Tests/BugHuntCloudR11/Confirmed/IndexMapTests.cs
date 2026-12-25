using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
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
}
