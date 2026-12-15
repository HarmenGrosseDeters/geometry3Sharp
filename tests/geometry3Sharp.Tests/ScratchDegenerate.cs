using System;
using System.Text;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    // TEMPORARY search for the residual degenerate triangles of the q 0.2 default (#2664): crease edges whose both ends lie on a crease curve
    public class ScratchDegenerate
    {
        readonly ITestOutputHelper o;
        public ScratchDegenerate(ITestOutputHelper o) { this.o = o; }

        [Fact]
        public void Search()
        {
            var sb = new StringBuilder();
            int hits = 0, runs = 0;
            foreach (var (name, make) in new (string, Func<DMesh3>)[] {
                ("box8", () => RemesherIssueCasesTests.GridBoxT(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 8)),
                ("box24", () => RemesherIssueCasesTests.GridBoxT(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 24)),
                ("slab", () => RemesherIssueCasesTests.GridBoxT(new Vector3d(0, 0, 0), new Vector3d(1, 0.3, 2), 12)),
                ("cyl24", () => RemesherIssueCasesTests.CylinderT(0.5, 1, 24)),
                ("cyl48", () => RemesherIssueCasesTests.CylinderT(0.5, 2, 48)) }) {
                foreach (double edge in new[] { 0.04, 0.06, 0.09, 0.13, 0.18, 0.25, 0.35, 0.5 }) {
                    foreach (bool proj in new[] { true, false }) {
                        DMesh3 input = make();
                        DMesh3 m = new DMesh3(input);
                        Remesher r = RemesherIssueCasesTests.RemesherT(m, proj ? input : null, edge, minQuality: 0.2);
                        string nc = "";
                        for (int k = 1; k <= 10 && nc == ""; ++k) { r.BasicRemeshPass(); nc = MeshRobustRepair.NotCleanReason(m, true); if (nc.StartsWith("degenerate")) break; nc = nc.StartsWith("degenerate") ? nc : ""; }
                        runs++;
                        if (nc.StartsWith("degenerate")) { hits++; sb.AppendLine($"HIT {name} edge {edge} proj {proj}: {nc} tris {m.TriangleCount}"); }
                    }
                }
            }
            sb.AppendLine($"runs {runs} hits {hits}");
            o.WriteLine(sb.ToString());
        }
    }
}
