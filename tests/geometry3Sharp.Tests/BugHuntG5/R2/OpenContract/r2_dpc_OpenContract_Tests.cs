using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_DoubledPartChambers_Tests_OpenContract
    {

        [Fact]
        public void Join_CollapsedZeroLengthEdge_ReturnsFalse()
        {
            var chambers = new DoubledPartChambers(2);
            Vector3d a = new Vector3d(1, 2, 3);
            var around = new List<DoubledPartChambers.Wall> {
                new DoubledPartChambers.Wall { Patch = 0, Third = new Vector3d(2, 2, 3), Along = true },
                new DoubledPartChambers.Wall { Patch = 1, Third = new Vector3d(0, 2, 3), Along = false }
            };
            bool ok = chambers.Join(a, a, around);
            Assert.False(ok);
        }


    }
}
