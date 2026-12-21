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
            var r = new Reducer(m) { MinComponentVolumeRelative = rel, PreventSelfIntersections = psi, MinCollapseTriangleQuality = 0.05 };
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
            int target = 12 + 12;      // (the box has 24 triangles, the pillow 12; the cube alone cannot reach 24 in total: the reduction must take triangles from the pillow)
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
            DMesh3 on = Reduce(m, 24, 1e-9);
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
        public void ConstraintsOfTheCaller_AreKept_AndExtended()
        {
            DMesh3 input = Scene(1.0);
            var m = new DMesh3(input);
            var cons = new MeshConstraints();
            var r = new Reducer(m) { MinCollapseTriangleQuality = 0.05 };
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(24);
            Assert.Same(cons, r.Constraints);
            Assert.Equal(12, PillowTriangles(m));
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
