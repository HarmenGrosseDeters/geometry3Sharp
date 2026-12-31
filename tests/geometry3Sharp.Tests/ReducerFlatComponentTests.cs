using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3108 follow-up (PrintPrep model 78533): a closed component of near-zero volume (here a hexagon pillow, two coincident-in-plane fans over the same
    /// ring with their apexes 1e-11 above and below it, volume 1.7e-11 against a diagonal of 2) has no solid; its orientation is a rounding-noise sign
    /// that a collapse can flip. <see cref="Reducer.MinComponentVolumeRelative"/> (default 1e-9) leaves such components untouched. A thin solid above
    /// the threshold is reduced as before (canary).
    /// </summary>
    public class ReducerFlatComponentTests
    {
        const int Ring = 6;

        static void AddPillow(DMesh3 m, Vector3d c, double h)
        {
            int ct = m.AppendVertex(c + new Vector3d(0, 0, h)), cb = m.AppendVertex(c + new Vector3d(0, 0, -h));
            int[] b = new int[Ring];
            for (int i = 0; i < Ring; i++) { double a = 2 * Math.PI * i / Ring; b[i] = m.AppendVertex(c + new Vector3d(Math.Cos(a), Math.Sin(a), 0)); }
            for (int i = 0; i < Ring; i++) { int j = (i + 1) % Ring; m.AppendTriangle(ct, b[i], b[j]); m.AppendTriangle(cb, b[j], b[i]); }
        }

        // a box of the given height on a unit square footprint, each face split in a fan of 4 so that the reduction has something to collapse
        static void AddBox(DMesh3 m, Vector3d o, double height)
        {
            int[] v = new int[8];
            Vector3d[] p = { new(0,0,0), new(1,0,0), new(1,1,0), new(0,1,0), new(0,0,height), new(1,0,height), new(1,1,height), new(0,1,height) };
            for (int i = 0; i < 8; i++) v[i] = m.AppendVertex(p[i] + o);
            int[][] faces = { new[]{0,3,2,1}, new[]{4,5,6,7}, new[]{0,1,5,4}, new[]{2,3,7,6}, new[]{1,2,6,5}, new[]{3,0,4,7} };
            foreach (var f in faces) {
                Vector3d cen = (m.GetVertex(v[f[0]]) + m.GetVertex(v[f[1]]) + m.GetVertex(v[f[2]]) + m.GetVertex(v[f[3]])) * 0.25;
                int c = m.AppendVertex(cen);
                for (int k = 0; k < 4; k++) m.AppendTriangle(c, v[f[k]], v[f[(k + 1) % 4]]);
            }
        }

        static DMesh3 Scene(double boxHeight)
        {
            var m = new DMesh3();
            AddBox(m, new Vector3d(10, 0, 0), boxHeight);
            AddPillow(m, new Vector3d(0, 0, 0), 1e-11);
            return m;
        }

        static int PillowTriangles(DMesh3 m)
        {
            // the triangles of the component around the origin (x < 5)
            int n = 0;
            foreach (int t in m.TriangleIndices()) { Index3i tr = m.GetTriangle(t); if (m.GetVertex(tr.a).x < 5) n++; }
            return n;
        }

        static DMesh3 Reduce(DMesh3 input, int target, double rel, bool psi = false)
        {
            var m = new DMesh3(input);
            var r = new Reducer(m) { MinComponentVolumeRelative = rel, PreventSelfIntersections = psi, MinCollapseTriangleQuality = 0.05, KeepShape = false };
            r.ReduceToTriangleCount(target);
            return m;
        }

        [Fact]
        public void Fixture_IsClean_AndThePillowIsBelowTheThreshold()
        {
            DMesh3 m = Scene(1.0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.Equal(12, PillowTriangles(m));
        }

        [Fact]
        public void KnownGain_WithoutTheOption_ThePillowIsReduced_WithIt_ItIsUntouched()
        {
            DMesh3 input = Scene(1.0);
            int target = 14;      // (the box cannot go below 12 triangles, so without the option the pillow has to give, whatever the order of ties)
            DMesh3 off = Reduce(input, target, 0);
            DMesh3 on = Reduce(input, target, 1e-9);
            Assert.True(PillowTriangles(off) < 12, "without the option the pillow is reduced");
            Assert.Equal(12, PillowTriangles(on));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on, true));
        }

        [Fact]
        public void Canary_ThinSolidAboveTheThreshold_IsStillReduced()
        {
            // a box of height 1e-4 (volume 1e-4, diagonal 1.4: 3.6e-5 of the cube of the diagonal, far above 1e-9)
            DMesh3 input = Scene(1e-4);
            DMesh3 on = Reduce(input, 24, 1e-9);
            Assert.Equal(12, PillowTriangles(on));                 // (the pillow stays)
            Assert.Equal(12, on.TriangleCount - PillowTriangles(on));   // (the thin box went from 24 to 12 triangles: it is reduced)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on, true));
        }

        [Fact]
        public void OpenFlatComponent_IsNotFrozen()
        {
            // the top fan of the pillow alone (an open disc of volume 0): not closed, so it has no orientation to protect and is reduced as before
            var m = new DMesh3();
            AddBox(m, new Vector3d(10, 0, 0), 1.0);
            int ct = m.AppendVertex(new Vector3d(0, 0, 1e-11));
            int[] b = new int[Ring];
            for (int i = 0; i < Ring; i++) { double a = 2 * Math.PI * i / Ring; b[i] = m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0)); }
            for (int i = 0; i < Ring; i++) m.AppendTriangle(ct, b[i], b[(i + 1) % Ring]);
            // (target below the box alone, so that the fan has to give whatever the order of ties on the platform)
            DMesh3 on = Reduce(m, 14, 1e-9);
            Assert.True(PillowTriangles(on) < 6, "the open fan is reduced");
        }

        [Fact]
        public void Default_IsOneE9_And_SwitchedOffGivesTheOldOutput()
        {
            Assert.Equal(1e-9, new Reducer(new DMesh3()).MinComponentVolumeRelative);
            DMesh3 input = Scene(1.0);
            var m = new DMesh3(input);
            new Reducer(m) { MinCollapseTriangleQuality = 0.05 }.ReduceToTriangleCount(24);
            Assert.Equal("", Invariance.Difference(m, Reduce(input, 24, 1e-9)));
        }

        [Fact]
        public void ConstraintsOfTheCaller_AreNotChanged()
        {
            DMesh3 input = Scene(1.0);
            var m = new DMesh3(input);
            var cons = new MeshConstraints();
            // an edge of the pillow carries a set id of the caller: it stays as it is, and nothing is added for the other edges
            int tagged = m.EdgeIndices().First(e => m.GetVertex(m.GetEdgeV(e).a).x < 5);
            cons.SetOrUpdateEdgeConstraint(tagged, new EdgeConstraint(EdgeRefineFlags.NoConstraint) { TrackingSetID = 5 });
            var r = new Reducer(m) { MinCollapseTriangleQuality = 0.05 };
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(24);
            Assert.Same(cons, r.Constraints);
            Assert.Equal(5, cons.GetEdgeConstraint(tagged).TrackingSetID);
            Assert.Single(cons.FindConstrainedEdgesBySetID(5));
            foreach (int v in m.VertexIndices()) Assert.False(cons.GetVertexConstraint(v).Fixed);
            Assert.Equal(12, PillowTriangles(m));
        }

        [Fact]
        public void SwitchingTheOptionOff_OnTheSameInstance_ReducesThePillow()
        {
            var m = new DMesh3(Scene(1.0));
            var r = new Reducer(m) { MinCollapseTriangleQuality = 0.05 };
            r.ReduceToTriangleCount(24);
            Assert.Equal(12, PillowTriangles(m));
            r.MinComponentVolumeRelative = 0;
            r.ReduceToTriangleCount(12);
            Assert.True(PillowTriangles(m) < 12);
        }

        [Fact]
        public void PairCoincidentVertices_LeavesThePillowUntouched_AndCanBeRunTwice()
        {
            // the pillow and a solid bipyramid over the same ring positions: every ring vertex has a twin
            var m = new DMesh3();
            AddPillow(m, Vector3d.Zero, 1e-11);
            AddPillow(m, Vector3d.Zero, 0.5);
            var r = new Reducer(m) { PairCoincidentVertices = true, MinCollapseTriangleQuality = 0, PreventFoldOver = false };
            r.ReduceToTriangleCount(20);
            r.ReduceToTriangleCount(2);
            // (the pillow's triangles are those with an apex at |z| = 1e-11; the bipyramid's may end up in the ring plane)
            int flat = m.TriangleIndices().Count(t => {
                Index3i tr = m.GetTriangle(t);
                double z = Math.Abs(m.GetVertex(tr.a).z) + Math.Abs(m.GetVertex(tr.b).z) + Math.Abs(m.GetVertex(tr.c).z);
                return z > 0 && z < 1e-6;
            });
            Assert.Equal(12, flat);
        }

        // two sheets of a 40 x 20 grid, 2h apart, closed along the border
        static DMesh3 Sheets(double h)
        {
            const int nx = 40, ny = 20;
            var m = new DMesh3();
            var top = new int[nx + 1, ny + 1]; var bot = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; i++)
                for (int j = 0; j <= ny; j++) {
                    bool border = i == 0 || j == 0 || i == nx || j == ny;
                    top[i, j] = m.AppendVertex(new Vector3d(2.0 * i / nx, 1.0 * j / ny, border ? 0 : h));
                    bot[i, j] = border ? top[i, j] : m.AppendVertex(new Vector3d(2.0 * i / nx, 1.0 * j / ny, -h));
                }
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++) {
                    // (the diagonal points into the sheet at two corners, so that the sheets share border edges only)
                    bool other = (i == 0 && j == ny - 1) || (i == nx - 1 && j == 0);
                    int[] tq = { top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1] };
                    int[] bq = { bot[i, j], bot[i + 1, j], bot[i + 1, j + 1], bot[i, j + 1] };
                    Index3i[] quad = other
                        ? new[] { new Index3i(0, 1, 3), new Index3i(1, 2, 3) }
                        : new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) };
                    foreach (Index3i q in quad) {
                        Assert.True(m.AppendTriangle(tq[q.a], tq[q.b], tq[q.c]) >= 0);
                        Assert.True(m.AppendTriangle(bq[q.a], bq[q.c], bq[q.b]) >= 0);
                    }
                }
            Assert.True(m.IsClosed());
            return m;
        }

        [Fact]
        public void PartitionedReducer_LeavesAPillowSpanningTheSlabsUntouched()
        {
            DMesh3 m = Sheets(1e-11);
            var off = new PartitionedReducer { MinTriangles = 100, Configure = r => r.MinComponentVolumeRelative = 0 };
            Assert.True(off.Reduce(m, 1e-3).TriangleCount < m.TriangleCount / 2, "without the option the sheets are reduced");
            var on = new PartitionedReducer { MinTriangles = 100 };
            DMesh3 onMesh = on.Reduce(m, 1e-3);
            Assert.Equal(m.TriangleCount, onMesh.TriangleCount);
            Assert.True(on.UsedPartition);
            var serial = new PartitionedReducer { MinTriangles = 100, MaxThreads = 1 };
            Assert.Equal("", Invariance.Difference(serial.Reduce(m, 1e-3), onMesh));
        }

        [Fact]
        public void PartitionedReducer_UsesTheThresholdOfConfigure_InTheRegions()
        {
            // with a threshold that makes every closed component flat, a thick solid is left as it is (the regions too)
            DMesh3 m = Sheets(0.05);
            var p = new PartitionedReducer { MinTriangles = 100, Configure = r => r.MinComponentVolumeRelative = 1e9 };
            Assert.Equal(m.TriangleCount, p.Reduce(m, 1e-3).TriangleCount);
            Assert.True(p.UsedPartition);
        }

        [Fact]
        public void PartitionedReduction_RetrySlabs_LeavesThePillowUntouched()
        {
            DMesh3 m = Sheets(1e-11);
            Action<Reducer> cfg = r => r.PreserveBoundaryShape = false;
            var pr = new PartitionedReduction { Slabs = 8, Configure = cfg, CaptureRound0 = true };
            Assert.Equal(m.TriangleCount, pr.Reduce(m, 1e-3).TriangleCount);
            var box = new AxisAlignedBox3d(new Vector3d(0.7, 0.2, -0.1), new Vector3d(1.3, 0.8, 0.1));
            foreach (int[] bad in new[] { new[] { 0 }, new[] { 3, 4 }, new[] { 0, 1, 2, 3, 4, 5, 6, 7 } })
                foreach (bool pin in new[] { false, true }) {
                    var mask = new bool[8];
                    foreach (int k in bad) mask[k] = true;
                    DMesh3 res = pr.RetrySlabs(pr.Round0, pr.Round1, mask, box, 0.1, cfg, cfg, pinCleanInLastPass: pin);
                    Assert.Equal(m.TriangleCount, res.TriangleCount);
                }
        }

        sealed class Lift : IProjectionTarget
        {
            public Vector3d Project(Vector3d v, int identifier = -1) => v + new Vector3d(0, 0, 0.001);
        }

        [Fact]
        public void TheProjectionAfterTheReduction_DoesNotMoveThePillow()
        {
            var m = new DMesh3(Scene(1.0));
            var r = new Reducer(m) { MinCollapseTriangleQuality = 0.05 };
            r.SetProjectionTarget(new Lift());
            r.ReduceToTriangleCount(24);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.x < 5) Assert.True(Math.Abs(p.z) < 1e-10, "a vertex of the pillow was projected: z = " + p.z);
            }
        }

        [Fact]
        public void LargeInsideOutSolid_IsStillReduced()
        {
            // (a negative volume of large magnitude is not flat)
            var m = new DMesh3();
            AddBox(m, new Vector3d(10, 0, 0), 1.0);
            m.ReverseOrientation();
            Assert.Equal(12, Reduce(m, 12, 1e-9).TriangleCount);
        }

        [Theory]
        [InlineData(1234.567)]
        [InlineData(98765.4321)]
        public void PillowFarFromTheOrigin_IsUntouched(double offset)
        {
            var m = new DMesh3();
            AddBox(m, new Vector3d(offset + 10, offset, offset), 1.0);
            // (turned and moved off the lattice, so that the terms of the signed volume do not cancel by symmetry)
            var p = new DMesh3();
            AddPillow(p, Vector3d.Zero, 1e-9);
            MeshTransforms.Rotate(p, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 33));
            MeshTransforms.Translate(p, new Vector3d(offset, offset, offset));
            MeshEditor.Append(m, p);
            int Pillow(DMesh3 x) => x.TriangleIndices().Count(t => x.GetVertex(x.GetTriangle(t).a).x < offset + 5);
            Assert.True(Pillow(Reduce(m, 14, 0)) < 12, "without the option it is reduced");
            Assert.Equal(12, Pillow(Reduce(m, 14, 1e-9)));
        }


        public static IEnumerable<object[]> Frames()
        {
            foreach (var s in Similarity.All()) yield return new object[] { s.Name };
        }

        [Theory, MemberData(nameof(Frames))]
        public void Invariance_AllFrames(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 input = Scene(1.0);
            DMesh3 baseline = Reduce(input, 24, 1e-9);
            DMesh3 t = Invariance.Transformed(input, sim);
            var r = new Reducer(t) { MinCollapseTriangleQuality = 0.05 };
            r.ReduceToTriangleCount(24);
            DMesh3 mapped = Invariance.MappedBack(t, sim);
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(baseline, mapped));
            else
                Assert.Equal(baseline.TriangleCount, mapped.TriangleCount);
            Assert.Equal(12, PillowTriangles(mapped));
        }

        [Fact]
        public void RepeatedRunsAndReuse_AreBitIdentical()
        {
            DMesh3 input = Scene(1.0);
            Assert.Equal("", Invariance.Difference(Reduce(input, 24, 1e-9), Reduce(input, 24, 1e-9)));
            var m = new DMesh3(input);
            var r = new Reducer(m) { MinCollapseTriangleQuality = 0.05 };
            r.ReduceToTriangleCount(30);
            r.ReduceToTriangleCount(24);           // (reuse of one instance)
            Assert.Equal(12, PillowTriangles(m));
        }

        [Fact]
        public void WithTheGuard_ThePillowIsUntouchedToo()
        {
            DMesh3 on = Reduce(Scene(1.0), 24, 1e-9, psi: true);
            Assert.Equal(12, PillowTriangles(on));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on, true));
        }
    }
}
