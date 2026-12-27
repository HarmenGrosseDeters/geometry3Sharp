using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.BooleanDamage.Confirmed
{
    public class SolidBooleanPipelineDamageTests
    {
        private static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int edgeVerts = 3)
        {
            return new GridBox3Generator
            {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))),
                EdgeVertices = edgeVerts,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        private static DMesh3 MakeStarPrism(int lobes, double rOuter, double rInner, double height, int zSlices)
        {
            int n = lobes * 2;
            var m = new DMesh3();
            int[,] ring = new int[zSlices + 1, n];
            for (int k = 0; k <= zSlices; ++k)
            {
                double z = height * k / zSlices;
                for (int i = 0; i < n; ++i)
                {
                    double a = 2.0 * Math.PI * i / n;
                    double r = (i % 2 == 0) ? rOuter : rInner;
                    ring[k, i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z));
                }
            }
            for (int k = 0; k < zSlices; ++k)
            {
                for (int i = 0; i < n; ++i)
                {
                    int i1 = (i + 1) % n;
                    m.AppendTriangle(ring[k, i], ring[k, i1], ring[k + 1, i1]);
                    m.AppendTriangle(ring[k, i], ring[k + 1, i1], ring[k + 1, i]);
                }
            }
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < n; ++i)
            {
                int i1 = (i + 1) % n;
                m.AppendTriangle(cBot, ring[0, i1], ring[0, i]);
                m.AppendTriangle(cTop, ring[zSlices, i], ring[zSlices, i1]);
            }
            return m;
        }

        private static bool[] SelectScatteredDisjoint(DMesh3 m, double targetShare, Random rng)
        {
            int tc = m.TriangleCount;
            var order = new int[tc];
            for (int i = 0; i < tc; ++i) order[i] = i;
            for (int i = tc - 1; i > 0; --i)
            {
                int j = rng.Next(i + 1);
                int tmp = order[i]; order[i] = order[j]; order[j] = tmp;
            }
            double totalArea = 0;
            for (int t = 0; t < tc; ++t) totalArea += m.GetTriArea(t);
            double targetArea = targetShare * totalArea;
            var sel = new bool[tc];
            var used = new bool[m.MaxVertexID];
            double acc = 0;
            foreach (int t in order)
            {
                if (acc >= targetArea) break;
                Index3i tv = m.GetTriangle(t);
                if (used[tv.a] || used[tv.b] || used[tv.c]) continue;
                sel[t] = true;
                used[tv.a] = used[tv.b] = used[tv.c] = true;
                acc += m.GetTriArea(t);
            }
            foreach (int t in order)
            {
                if (acc >= targetArea) break;
                if (sel[t]) continue;
                sel[t] = true;
                acc += m.GetTriArea(t);
            }
            return sel;
        }

        // Confirmed Cause 1 (blind second-reader verified):
        // Bent multi-edge T-junction loops on a geometrically watertight star prism shatter in
        // MeshRobustRepair Stage 1 (MeshRobustRepairCore.cs:152 sets KeepIntersectingFills = true,
        // disabling zip_flat_loops; MeshAutoRepair.cs:897-898 also restricts zipping to collinear loops).
        // ExactResolve converts the invented chordal fills (> 0.005 * diag from the input slits) into
        // a closed, negative-volume spurious cavity (-0.22085), and default SolidBooleanPipeline accepts
        // the result unmarked (kind=Solid, RepairVolumeNotConfirmed=false, ClosedOpeningNotConfirmed=false,
        // RepairResultError=0, ClosedOpeningVolumeShare=0.005843).
        // Sweep: 15/40 pairs unmarked (16 cases across 12 distinct Thingi10K models, kind=SolidWithContacts),
        // plus 7 pairs marked and 1 timeout.
        [Fact]
        public void BentTJunctionLoops_DefaultPipelineAcceptsSpuriousCavityUnmarked()
        {
            DMesh3 star = MakeStarPrism(lobes: 5, rOuter: 10.0, rInner: 4.0, height: 8.0, zSlices: 4);
            bool[] split = SelectScatteredDisjoint(star, 0.25, new Random(4));
            var damaged = new DMesh3();
            for (int v = 0; v < star.MaxVertexID; ++v)
                damaged.AppendVertex(star.GetVertex(v));
            for (int t = 0; t < star.MaxTriangleID; ++t)
            {
                Index3i tv = star.GetTriangle(t);
                if (split[t])
                {
                    Vector3d pa = damaged.GetVertex(tv.a), pb = damaged.GetVertex(tv.b), pc = damaged.GetVertex(tv.c);
                    int mab = damaged.AppendVertex(0.5 * (pa + pb));
                    int mbc = damaged.AppendVertex(0.5 * (pb + pc));
                    int mca = damaged.AppendVertex(0.5 * (pc + pa));
                    damaged.AppendTriangle(tv.a, mab, mca);
                    damaged.AppendTriangle(mab, tv.b, mbc);
                    damaged.AppendTriangle(mca, mbc, tv.c);
                    damaged.AppendTriangle(mab, mbc, mca);
                }
                else
                {
                    damaged.AppendTriangle(tv.a, tv.b, tv.c);
                }
            }
            DMesh3 box = MakeBox(-2.0, -2.0, 2.0, 2.0, 2.0, 10.0);

            var cleanPipe = new SolidBooleanPipeline(new DMesh3(star), new DMesh3(box), ExactMeshBoolean.Operations.Union);
            Assert.True(cleanPipe.Compute(), cleanPipe.Error);
            Assert.Single(MeshConnectedComponents.Separate(cleanPipe.Result));

            var pipe = new SolidBooleanPipeline(damaged, new DMesh3(box), ExactMeshBoolean.Operations.Union);
            bool ok = pipe.Compute();
            Assert.True(ok, "Pipeline unexpectedly refused (test setup check): " + pipe.Error);
            Assert.False(pipe.Report.RepairVolumeNotConfirmed, "Pipeline marked RepairVolumeNotConfirmed (test setup check)");
            Assert.False(pipe.Report.ClosedOpeningNotConfirmed, "Pipeline marked ClosedOpeningNotConfirmed (test setup check)");

            DMesh3[] comps = MeshConnectedComponents.Separate(pipe.Result);
            double negVol = 0.0;
            foreach (DMesh3 c in comps)
            {
                double v = MeshMeasurements.VolumeArea(c, c.TriangleIndices(), c.GetVertex).x;
                if (v < 0.0) negVol += v;
            }
            Assert.True(comps.Length == 1 && negVol == 0.0,
                $"Expected 1 component without spurious cavities (or refusal/mark), got comps={comps.Length}, negVol={negVol:G5}, " +
                $"kind={pipe.Report.ResultKind}, repErr={pipe.Report.RepairResultError:G4}, closedOpen={pipe.Report.ClosedOpeningVolumeShare:G4}");
        }
    }
}
