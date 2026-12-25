using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR11.Confirmed
{
    // Promise: the declaration "HashBuilder(int init = unchecked((int)2166136261))" and "Construct hash of multiple values using FNV hash"
    // (FNV starts at the offset basis 2166136261, so that leading zeros change the hash).
    // Input: new HashBuilder(). Exact: 2166136261 - 2^32 = -2128831035.
    // Code: 0 (the struct's implicit parameterless constructor is chosen), and Add(0) gives 0 * 16777619 ^ 0 = 0 however often it is called.
    public class HelpA_02_HashBuilderStartsAtZero
    {
        [Fact]
        public void DefaultStartIsTheOffsetBasis()
        {
            HashBuilder h = new HashBuilder();
            int expected = unchecked((int)2166136261);
            Assert.True(h.Hash == expected, "new HashBuilder().Hash: expected " + expected + ", actual " + h.Hash);
        }

        // With the declared start: (0) is B * P, (0, 0) is B * P * P (mod 2^32). B and P are odd and P != 1, so the two differ.
        [Fact]
        public void LeadingZerosChangeTheHash()
        {
            HashBuilder one = new HashBuilder();
            one.Add(0);
            HashBuilder two = new HashBuilder();
            two.Add(0); two.Add(0);
            Assert.True(one.Hash != two.Hash, "hash of (0) and of (0, 0): expected two different values, actual " + one.Hash + " and " + two.Hash);
        }
    }
}
