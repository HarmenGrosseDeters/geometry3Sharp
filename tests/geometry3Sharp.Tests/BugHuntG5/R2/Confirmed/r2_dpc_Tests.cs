using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_DoubledPartChambers_Tests
    {
        [Fact]
        public void Join_CollinearThirdOnTiltedEdge_ReturnsFalse()
        {
            var chambers = new DoubledPartChambers(3);
            Vector3d a = new Vector3d(0, 0, 0);
            Vector3d b = new Vector3d(6, 10, 14);
            Vector3d mid = new Vector3d(3, 5, 7);
            var around = new List<DoubledPartChambers.Wall> {
                new DoubledPartChambers.Wall { Patch = 0, Third = new Vector3d(1, 0, 0), Along = true },
                new DoubledPartChambers.Wall { Patch = 1, Third = new Vector3d(0, 1, 0), Along = true },
                new DoubledPartChambers.Wall { Patch = 2, Third = mid, Along = true }
            };
            bool ok = chambers.Join(a, b, around);
            Assert.False(ok);
        }



    }
}
