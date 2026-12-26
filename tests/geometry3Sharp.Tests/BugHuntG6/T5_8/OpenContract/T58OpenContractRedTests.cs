using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T5_8.OpenContract
{
    /// <summary>
    /// Open-contract RED tests from Wave T5-8 (real unexpected behavior where the documented contract is silent/ambiguous
    /// or the input sits on a documented precision boundary, as classified by fresh adversarial doubters).
    /// </summary>
    [Trait("Category", "BugHuntG6_T5_8_OpenContract")]
    public class T58OpenContractRedTests
    {
        readonly ITestOutputHelper _out;
        public T58OpenContractRedTests(ITestOutputHelper output) { _out = output; }

        static HeightGrid MakeGrid(int nx, int ny, double x0, double y0, double cell, Func<double, double, double> zf)
        {
            var z = new double[nx * ny];
            var g = new HeightGrid(z, nx, ny, x0, y0, cell);
            for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                g[i, j] = zf(g.X(i), g.Y(j));
            return g;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d c = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            return new TrivialBox3Generator { Box = new Box3d(c, ext) }.Generate().MakeDMesh();
        }

        // OC1: TerrainGridTin dropped FromInput breakline segment still injects orphan inside vertex into Result.
        [Fact]
        public void OC1_TerrainGridTin_DroppedBreakline_InjectsOrphanFromInputVertex()
        {
            var g = MakeGrid(5, 5, 0, 0, 1.0, (x, y) => 10.0);
            var bl = new TerrainBreakline(new[] { new Vector3d(2.0, 2.0, 10.04), new Vector3d(10.0, 2.0, 10.04) }, TerrainBreaklineHeights.FromInput);
            var op = new TerrainGridTin { Grid = g, Epsilon = 0.1, Breaklines = new List<TerrainBreakline> { bl } };
            Assert.True(op.Compute(), $"Status={op.Status}: {op.Message}");
            double maxZ = op.Result.VertexIndices().Max(v => op.Result.GetVertex(v).z);
            _out.WriteLine($"Dropped={op.DroppedBreaklineSegments}, BreaklineEdges={op.BreaklineEdges.Count}, ResultMaxZ={maxZ:G10}");
            Assert.Equal(1, op.DroppedBreaklineSegments);
            Assert.True(Math.Abs(maxZ - 10.0) < 1e-12, $"Dropped breakline still injected orphan survey vertex z={maxZ:G10} into flat z=10 TIN!");
        }

        // OC2: TerrainGridTin.ErrorOfTin at UTM X0=500000 snaps isolated thin CCW spike triangle onto grid line -> reports 0 instead of 1000.
        [Fact]
        public void OC2_TerrainGridTin_ErrorOfTin_UtmSnappingMissesIsolatedSpikeTriangle()
        {
            var g = MakeGrid(3, 3, 500000.0, 0.0, 1.0, (x, y) => 0.0);
            var tin = new DMesh3();
            int v0 = tin.AppendVertex(new Vector3d(500001.0, 0.0, 0.0));
            int v1 = tin.AppendVertex(new Vector3d(500001.0 + 5e-10, 0.0, 1000.0));
            int v2 = tin.AppendVertex(new Vector3d(500001.0, 1.0, 0.0));
            tin.AppendTriangle(v0, v1, v2);
            Assert.Equal(1, T58IndependentChecker.ExactOrient2d(new Vector2d(500001.0, 0.0), new Vector2d(500001.0 + 5e-10, 0.0), new Vector2d(500001.0, 1.0)));

            TerrainGridTin.ErrorOfTin(g, tin, out double nodeErr, out double surfErr);
            _out.WriteLine($"ErrorOfTin: nodeErr={nodeErr:G10}, surfErr={surfErr:G10}");
            Assert.True(surfErr > 999.0, $"ErrorOfTin silently reported surfErr={surfErr} on a non-degenerate triangle with a z=1000 spike!");
        }

        // OC3: MeshSweepCollision SolidParts=true + CollectAll=true omits VertexInSolid for a wholly nested component when another component touches at t=0.
        [Fact]
        public void OC3_MeshSweepCollision_SolidPartsCollectAll_OmitsNestedComponentWhenOtherTouchesAtT0()
        {
            var meshA = MakeBox(new Vector3d(4, 1, 1), new Vector3d(5, 2, 2)); // touches x=4 at t=0
            MeshEditor.Append(meshA, MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2))); // wholly inside [0,4]^3
            var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));

            var sweep = new MeshSweepCollision(meshA, Vector3d.Zero, outer) {
                SolidParts = true,
                CollectAll = true,
                ExactCertification = true
            };
            var st = sweep.Compute();
            int solidContacts = sweep.Contacts.Count(c => c.Kind == SweepContactKind.VertexInSolid);
            _out.WriteLine($"CollectAll=true: Status={st}, TotalContacts={sweep.Contacts.Count}, VertexInSolid={solidContacts}");
            Assert.Equal(MeshSweepStatus.Collision, st);
            Assert.True(solidContacts > 0, "CollectAll=true omitted VertexInSolid contact for the nested component because another component touched at t=0!");
        }
    }
}
