using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using static gs.MeshMiteredOffset;
namespace geometry3Sharp.Tests
{
    // (#3134) the cut and the check behind it, each alone: see MeshMiteredOffsetSpikeTests
    public class MeshMiteredOffsetSpikeInternalsTests
    {
        static MeshMiteredOffset Run(DMesh3 m, OffsetModes mode, bool cuts)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = 1, SpikeCutsEnabled = cuts };
            op.Compute();
            return op;
        }

        // without the cuts the check refuses the spike. It says so
        [Fact]
        public void TheCheck_RefusesASpikeThatWasNotCut()
        {
            foreach (var (m, mode, label) in new[] {
                (SpikeShapes.ChamferedBar(0.25, -1e-4), OffsetModes.Outward, "bar"),
                (SpikeShapes.ChamferedBar(0.25, -1e-4), OffsetModes.DoubleSided, "bar, both sides"),
                (SpikeShapes.FootedPlate(16, 0.015, 1.5), OffsetModes.Outward, "plate"),
                (SpikeShapes.OpenSheet(105, thin: true), OffsetModes.DoubleSided, "sheet") })
            {
                MeshMiteredOffset with = Run(new DMesh3(m), mode, true), without = Run(new DMesh3(m), mode, false);
                Assert.True(with.Status == OffsetStatus.Success, label + ": " + with.Error);
                Assert.True(with.SpikeCutCornerCount > 0, label);
                Assert.True(without.Status == OffsetStatus.Failed && without.Result == null, label + ": " + without.Status);
                Assert.Contains("has a spike", without.Error);
                Assert.Equal(0, without.SpikeCutCornerCount);
            }
        }

        // no second run after that refusal: the plain union of both sides cuts fewer tips. It returned a tip of 3.9 d where the check had refused one of 1.7 d
        [Theory]
        [InlineData(21)]
        [InlineData(26)]
        [InlineData(40)]
        public void TheRefusal_StartsNoRunWithLongerTips(int seed)
        {
            MeshMiteredOffset op = Run(SpikeShapes.HeightField(seed, 0), OffsetModes.DoubleSided, false);
            Assert.True(op.Status == OffsetStatus.Failed && op.Result == null, op.Status.ToString());
            Assert.Contains("has a spike", op.Error);
            Assert.Equal(0, op.PlainUnionRuns);
        }

        static (OffsetPlanesAt surface, List<int> faces) Surface(Vector3d[] verts, params (int a, int b, int c)[] triangles)
        {
            var mesh = new DMesh3();
            foreach (Vector3d v in verts) mesh.AppendVertex(v);
            var tris = triangles.Select(t => new Index3i(t.a, t.b, t.c)).ToList();
            foreach (Index3i t in tris) mesh.AppendTriangle(t);
            int[] ids = Enumerable.Range(0, tris.Count).ToArray();
            return (new OffsetPlanesAt(mesh, verts, tris, ids.Select(mesh.GetTriNormal).ToArray(), ids, null, 1), ids.ToList());
        }

        // Two planes that meet in a sharp ridge along y (cosine of their normals -0.35), and the vertex 0 on it. The second plane has many narrow faces there. A point straight above the first
        // plane lies behind the second one, but not on the other side of the surface
        static (OffsetPlanesAt surface, List<int> faces) SharpRidge()
        {
            const double c = -0.35;
            Vector3d down = new Vector3d(c, 0, -Math.Sqrt(1 - c * c));
            var verts = new List<Vector3d> { Vector3d.Zero, new Vector3d(0, -9, 0), new Vector3d(0, 9, 0), new Vector3d(-9, 0, 0) };
            var tris = new List<(int, int, int)> { (0, 2, 3), (0, 3, 1) };
            for (int i = 1; i < 10; i++)
                verts.Add(9 * Math.Sin(Math.PI * i / 10) * down - 9 * Math.Cos(Math.PI * i / 10) * Vector3d.AxisY);
            for (int i = 0; i < 10; i++)
                tris.Add((0, i == 0 ? 1 : 3 + i, i == 9 ? 2 : 4 + i));
            return Surface(verts.ToArray(), tris.ToArray());
        }

        // the check for both sides took such a point for one of the inner side
        [Theory]
        [InlineData(0)]
        [InlineData(4)]
        public void TheCheck_KnowsTheSideOfASharpRidge(double y)
        {
            OffsetPlanesAt surface = SharpRidge().surface;
            bool Belongs(double height, bool negative) => surface.Belongs(new Vector3d(1e-3, y, height), true, negative, 7, 2.5, 0.05);
            foreach (bool bothSides in new[] { false, true })
            {
                Assert.True(Belongs(1.04, bothSides));
                Assert.False(Belongs(1.5, bothSides));
            }
            Assert.True(Belongs(-0.5, true));
        }

        // the corner of the inner side that comes out there is cut at the plane of the outer side
        [Fact]
        public void TheCut_KnowsTheSideOfASharpRidge()
        {
            var (surface, faces) = SharpRidge();
            Assert.Equal(0.5, surface.Excess(0, faces, new Vector3d(1e-3, 0, 1.5), -1, true, out _, out int face, out double on, out _), 1e-9);
            Assert.True(on == 1 && face < 2, on + " " + face);
        }

        // a flat sheet, 8 wide, with its rim at x = 1: a corner may stand 1.2 d over the rim, wherever on the rim that is
        [Fact]
        public void TheCut_EndsACornerAtTheRim()
        {
            var (surface, faces) = Surface(new[] { new Vector3d(0, 0, 0), new Vector3d(1, -4, 0), new Vector3d(1, 4, 0), new Vector3d(-7, 0, 0) }, (0, 1, 2), (0, 2, 3), (0, 3, 1));
            foreach (double height in new[] { 0, 0.9 })
            {
                Assert.Equal(0, surface.Excess(0, faces, new Vector3d(2.19, 0.5, height), 1, true, out _, out _, out _, out Vector3d none));
                Assert.Equal(0, none.Length);
                Assert.Equal(0.5, surface.Excess(0, faces, new Vector3d(2.5, 0.5, height), 1, true, out Vector3d q, out _, out _, out Vector3d away), 1e-12);
                Assert.True(q.Distance(new Vector3d(1, 0.5, 0)) < 1e-12 && away.Distance(new Vector3d(1.5, 0, 0)) < 1e-12, q + " " + away);
                Assert.True(surface.Belongs(new Vector3d(2.19, 0.5, height), true, true, 7, 4, 0.05));
                Assert.False(surface.Belongs(new Vector3d(2.5, 0.5, height), true, true, 7, 4, 0.05));
            }
        }

        // the corner of a vertex at distance 1 from the rim ends 1 d past the rim, not 1 d from the vertex: there it could miss a part of a miter that belongs to the rim
        [Fact]
        public void TheCut_AtTheRimBesideAVertex_IsMeasuredFromTheRim()
        {
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(1, -4, 0), new Vector3d(1, 4, 0), new Vector3d(-7, 0, 0) };
            var (surface, faces) = Surface(verts, (0, 1, 2), (0, 2, 3), (0, 3, 1));
            var corner = ConvexPolyhedron.CreateBox(3);
            Assert.True(corner.Clip(Vector3d.AxisZ, 1, 1e-11) && corner.Clip(-Vector3d.AxisZ, 0, 1e-11));
            var edges = verts.Skip(1).Select(v => (v.Normalized, 0.0, v.Length)).ToList();
            Assert.True(cut_spikes(corner, 0, faces, surface, verts[0], edges, 1, 1, true, (n, rhs, eps, kind) => corner.Clip(n, rhs, eps), 1e-11, 0));
            Assert.Equal(2, corner.CollectUsedVertexIndices().Max(i => corner.Verts[i].x), 1e-9);
        }

        // the tip of a steep pyramid with a slit in its side: it lies on the rim, but its long miter (3.4 d) is over the vertex, not past the rim
        [Fact]
        public void TheMiterOfAVertexOnTheRim_IsNoOverhang()
        {
            var verts = new List<Vector3d> { Vector3d.Zero };
            for (int i = 0; i < 4; i++)
                verts.Add(new Vector3d(Math.Cos(110 * i * MathUtil.Deg2Rad), Math.Sin(110 * i * MathUtil.Deg2Rad), -2));
            var (surface, faces) = Surface(verts.ToArray(), (0, 1, 2), (0, 2, 3), (0, 3, 4));
            double up = 0.99 / faces.Max(t => surface.Normal(t).z);
            Assert.InRange(up, 3, 4);
            Assert.Equal(0, surface.Excess(0, faces, new Vector3d(0, 0, up), 1, true, out _, out _, out _, out _));
            Assert.True(surface.Belongs(new Vector3d(0, 0, up), true, true, 7, 4, 0.05));
        }

        // a cube and a narrow spike along x that touch in the vertex 0 only: the miter of the cube's corner stands out over the faces of the spike, which have a corner of their own
        [Fact]
        public void TheCheck_KnowsTheCornersOfSolidsThatTouchInAVertex()
        {
            var verts = Enumerable.Range(0, 8).Select(i => new Vector3d(-2 * (i & 1), -(i & 2), -(i & 4) / 2)).ToList();
            var tris = new List<(int, int, int)>();
            foreach (var (a, b, c, d) in new[] { (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3) })
                tris.AddRange(new[] { (a, b, c), (a, c, d) });
            verts.AddRange(new[] { new Vector3d(6, 0.1, 0.1), new Vector3d(6, -0.2, 0.1), new Vector3d(6, 0.1, -0.2) });
            tris.AddRange(new[] { (0, 8, 9), (0, 10, 8), (0, 9, 10), (8, 10, 9) });
            var (surface, faces) = Surface(verts.ToArray(), tris.ToArray());
            var corner = new Vector3d(1, 1, 1);
            Assert.All(faces.Take(12), t => Assert.True(surface.Normal(t).Dot(verts[tris[t].Item1] + Vector3d.One) > 0));
            Assert.Contains(faces.Skip(12), t => surface.Normal(t).Dot(corner) > 1.3);
            Assert.True(surface.Belongs(corner, true, false, 7, 4, 0.05));
            Assert.False(surface.Belongs(1.2 * corner, true, false, 7, 4, 0.05));
        }

        // a shape without spikes: no corner is cut, and the result is the same bit for bit
        [Fact]
        public void NoSpike_NoCut()
        {
            DMesh3 m = SpikeShapes.ChamferedBar(0, 0);
            MeshMiteredOffset with = Run(new DMesh3(m), OffsetModes.Outward, true), without = Run(new DMesh3(m), OffsetModes.Outward, false);
            Assert.Equal(OffsetStatus.Success, with.Status);
            Assert.Equal(0, with.SpikeCutCornerCount);
            Assert.Equal("", Invariance.Difference(with.Result, without.Result));
        }

        // the cut uses the offset plane that the prisms of a patch share (its vertices disagree on it by rounding), not a plane through the nearest point: else the corner ends beside the prisms
        [Fact]
        public void TheCut_UsesTheSharedPlaneOfAPatch()
        {
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 1e-6) };
            var tris = new List<Index3i> { new Index3i(0, 1, 2) };
            var normals = new[] { Vector3d.AxisZ };
            var patch = new[] { 0 };
            var mesh = new DMesh3();
            foreach (Vector3d v in verts) mesh.AppendVertex(v);
            mesh.AppendTriangle(tris[0]);
            var at = new List<int> { 0 };
            var planes = new PatchPlanes(1, verts, tris, new[] { true }, normals, patch, new[] { at, at, at }, 0.5, true);
            var shared = new OffsetPlanesAt(mesh, verts, tris, normals, patch, planes, 0.5);
            Assert.Equal(0.5 + 1e-6, shared.PlaneOffset(0, verts[0], 1), 1e-15);
            Assert.Equal(0.5, shared.PlaneOffset(0, verts[2], -1), 1e-15);
            var own = new OffsetPlanesAt(mesh, verts, tris, normals, patch, null, 0.5);
            Assert.Equal(0.5, own.PlaneOffset(0, verts[0], 1), 1e-15);
        }
    }
}
