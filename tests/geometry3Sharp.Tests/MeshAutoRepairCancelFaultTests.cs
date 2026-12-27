// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for MeshAutoRepair pre-cancellation immutability and cracks_unique
    /// cancellation ordering (#3930 Wave B: F02).
    /// </summary>
    public class MeshAutoRepairCancelFaultTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        [Fact]
        public void MeshAutoRepair_PreCancelledLeavesInputUnchanged_AndCrackCancelStopsBeforeAllDone()
        {
            // Pre-cancelled Apply() must not mutate caller's mesh (not even DropMistakes).
            DMesh3 m = MakeBox(0, 0, 0, 2, 2, 2, 3);
            int firstTri = m.TriangleIndices().First();
            Index3i t0 = m.GetTriangle(firstTri);
            int dv0 = m.AppendVertex(m.GetVertex(t0.a));
            int dv1 = m.AppendVertex(m.GetVertex(t0.b));
            int dv2 = m.AppendVertex(m.GetVertex(t0.c));
            m.AppendTriangle(dv0, dv1, dv2);

            var before = new DMesh3(m);
            var ar = new MeshAutoRepair(m) { Progress = new ProgressCancel(() => true) };
            Assert.False(ar.Apply());
            Assert.Equal("", Invariance.Difference(before, m));

            // Cancelled right after cracks_unique must stop immediately (never jump to all_done / collapse_short_edges).
            DMesh3 closedMesh = MakeBox(0, 0, 0, 2, 2, 2, 2);
            var stages = new List<string>();
            bool cancelAfterCracks = false;
            var arCrack = new MeshAutoRepair(closedMesh) {
                Progress = new ProgressCancel(() => cancelAfterCracks),
                OnStage = (name, _) => {
                    stages.Add(name);
                    if (name == "cracks_unique")
                        cancelAfterCracks = true;
                }
            };
            Assert.False(arCrack.Apply());
            Assert.Equal(new[] { "orient_loose", "orient_1", "cracks_unique" }, stages);
        }
    }
}
