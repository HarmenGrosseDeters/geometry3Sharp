// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class BiharmonicSelfIntersectionCheckTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            Vector3d c = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            return new TrivialBox3Generator { Box = new Box3d(c, ext) }.Generate().MakeDMesh();
        }

        static DMesh3 SubdividedBar(int n, double lx = 4.0, double ly = 1.0, double lz = 1.0)
        {
            return new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.5 * lx, 0.5 * ly, 0.5 * lz), new Vector3d(0.5 * lx, 0.5 * ly, 0.5 * lz)),
                EdgeVertices = n
            }.Generate().MakeDMesh();
        }

        static DMesh3 Combine(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (var p in parts) {
                var map = new Dictionary<int, int>();
                foreach (int v in p.VertexIndices())
                    map[v] = m.AppendVertex(p.GetVertex(v));
                foreach (int t in p.TriangleIndices()) {
                    Index3i tv = p.GetTriangle(t);
                    m.AppendTriangle(map[tv.a], map[tv.b], map[tv.c]);
                }
            }
            return m;
        }

        static Dictionary<int, Vector3d> ShiftRight(DMesh3 mesh, double dx, double dy = 0, double dz = 0, double xFilterMax = double.PositiveInfinity)
        {
            var b = mesh.GetBounds();
            double lo = b.Min.x + 0.05 * b.Width;
            double hi = b.Max.x - 0.05 * b.Width;
            var h = new Dictionary<int, Vector3d>();
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                if (p.x > xFilterMax) continue;
                if (p.x <= lo) h[vid] = p;
                else if (p.x >= hi) h[vid] = p + new Vector3d(dx, dy, dz);
            }
            return h;
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int v in a.VertexIndices()) {
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
            }
        }

        [Fact]
        public void DefaultOff_ReportsNotChecked_AndMatchesExplicitFalseBitForBit()
        {
            DMesh3 mesh = SubdividedBar(3);
            var h = ShiftRight(mesh, 0.2);
            var dDefault = new BiharmonicMeshDeformer(mesh);
            Assert.False(dDefault.Options.CheckSelfIntersections);
            var r1 = dDefault.Compute(h);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, r1.Status);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.NotChecked, r1.SelfIntersections);

            var dExplicit = new BiharmonicMeshDeformer(mesh);
            dExplicit.Options.CheckSelfIntersections = false;
            var r2 = dExplicit.Compute(h);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.NotChecked, r2.SelfIntersections);
            AssertSameBits(r1.Mesh, r2.Mesh);
        }

        [Fact]
        public void CleanAndIntersectingDeformations_ReportExactVerdictAndKeepInputIntact()
        {
            DMesh3 mesh = SubdividedBar(3);
            DMesh3 snapshot = new DMesh3(mesh, true);
            var d = new BiharmonicMeshDeformer(mesh);
            d.Options.CheckSelfIntersections = true;

            var clean = d.Compute(ShiftRight(mesh, 0.2));
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, clean.Status);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.Clean, clean.SelfIntersections);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(clean.Mesh));

            // Pin left end and mid-span, push right end sideways into the bar -> guaranteed self-intersection on clean input.
            var crossHandles = ShiftRight(mesh, -3.5, 0.2, 0.15);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                if (Math.Abs(p.x - 2.0) < 0.05) crossHandles[vid] = p;
            }
            var cross = d.Compute(crossHandles);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, cross.Status);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(cross.Mesh));
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.Intersects, cross.SelfIntersections);

            // Reuse same instance back to clean pose -> Clean again (no sticky flag).
            var cleanAgain = d.Compute(ShiftRight(mesh, 0.2));
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, cleanAgain.Status);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.Clean, cleanAgain.SelfIntersections);
            AssertSameBits(clean.Mesh, cleanAgain.Mesh);

            AssertSameBits(snapshot, mesh);
        }

        [Fact]
        public void AllHandlesFixed_PathChecksSelfIntersections()
        {
            DMesh3 two = Combine(Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)), Box(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
            var d = new BiharmonicMeshDeformer(two);
            d.Options.CheckSelfIntersections = true;

            var hClean = new Dictionary<int, Vector3d>();
            var hCross = new Dictionary<int, Vector3d>();
            foreach (int vid in two.VertexIndices()) {
                Vector3d p = two.GetVertex(vid);
                hClean[vid] = p;
                hCross[vid] = p.x > 2.0 ? p - new Vector3d(2.5, 0, 0) : p;
            }
            var rClean = d.Compute(hClean);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, rClean.Status);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.Clean, rClean.SelfIntersections);

            var rCross = d.Compute(hCross);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, rCross.Status);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.Intersects, rCross.SelfIntersections);
        }

        [Fact]
        public void UnmovedPreExistingCrossing_StillReportsInputIntersects_EvenWhenMovedComponentStaysClean()
        {
            // Component A: clean bar deformed gently (moved).
            // Component B: two overlapping boxes (pre-existing crossing, every vertex pinned so unmoved).
            DMesh3 compA = SubdividedBar(2, 3.0, 1.0, 1.0);
            DMesh3 compB = Combine(
                Box(new Vector3d(10, 0, 0), new Vector3d(12, 1, 1)),
                Box(new Vector3d(11, 0, 0), new Vector3d(13, 1, 1)));
            DMesh3 combined = Combine(compA, compB);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(combined));

            var d = new BiharmonicMeshDeformer(combined);
            d.Options.CheckSelfIntersections = true;

            var h1 = new Dictionary<int, Vector3d>();
            var h2 = new Dictionary<int, Vector3d>();
            foreach (int vid in combined.VertexIndices()) {
                Vector3d p = combined.GetVertex(vid);
                if (p.x >= 9.0) {
                    h1[vid] = p;
                    h2[vid] = p;
                } else if (p.x <= 0.1) {
                    h1[vid] = p;
                    h2[vid] = p;
                } else if (p.x >= 2.9) {
                    h1[vid] = p + new Vector3d(0.1, 0, 0);
                    h2[vid] = p + new Vector3d(0.2, 0, 0);
                }
            }
            var r1 = d.Compute(h1);
            var r2 = d.Compute(h2);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.InputIntersects, r1.SelfIntersections);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.InputIntersects, r2.SelfIntersections);
        }

        [Fact]
        public void MutatingRestMeshVertices_InvalidatesCachedCheckerVerdict()
        {
            DMesh3 two = Combine(Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)), Box(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1)));
            var d = new BiharmonicMeshDeformer(two);
            d.Options.CheckSelfIntersections = true;

            // Call 1: rest pose is clean, all handles fixed at rest -> caches restHasSelfIntersections = false.
            var hRest = two.VertexIndices().ToDictionary(v => v, v => two.GetVertex(v));
            var r1 = d.Compute(hRest);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.Clean, r1.SelfIntersections);

            // Mutate vertex coordinates (updates Timestamp, NOT ShapeTimestamp) so the two boxes now overlap.
            foreach (int vid in two.VertexIndices()) {
                Vector3d p = two.GetVertex(vid);
                if (p.x > 2.0)
                    two.SetVertex(vid, p - new Vector3d(2.5, 0, 0));
            }
            Assert.True(MeshRepairMetrics.HasSelfIntersections(two));

            // Call 2: all handles fixed at the new (overlapping) rest pose -> must detect InputIntersects, not stale Clean!
            var hMutated = two.VertexIndices().ToDictionary(v => v, v => two.GetVertex(v));
            var r2 = d.Compute(hMutated);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.InputIntersects, r2.SelfIntersections);
        }

        [Fact]
        public void FailedSolve_ReportsNotChecked()
        {
            DMesh3 two = Combine(Box(Vector3d.Zero, Vector3d.One), Box(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1)));
            var d = new BiharmonicMeshDeformer(two);
            d.Options.CheckSelfIntersections = true;
            var oneAnchor = two.VertexIndices().Where(v => two.GetVertex(v).x < 1.5).ToDictionary(v => v, v => two.GetVertex(v));
            var r = d.Compute(oneAnchor);
            Assert.Equal(BiharmonicMeshDeformer.Status.UnanchoredComponent, r.Status);
            Assert.Equal(BiharmonicMeshDeformer.SelfIntersectionStatus.NotChecked, r.SelfIntersections);
        }

        [Fact]
        public void TriangleBoxTreeRefit_MatchesFreshTree_IncludingDegenerateBoxes()
        {
            DMesh3 mesh = SubdividedBar(4);
            var orig = new List<AxisAlignedBox3d>(mesh.TriangleCount);
            var moved = new List<AxisAlignedBox3d>(mesh.TriangleCount);
            int k = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                var box = new AxisAlignedBox3d(a); box.Contain(b); box.Contain(c);
                orig.Add(box);
                if (k % 17 == 0) {
                    moved.Add(AxisAlignedBox3d.Empty);
                } else {
                    Vector3d shift = new Vector3d(Math.Sin(k) * 2.0, Math.Cos(k) * 0.5, k % 3 == 0 ? 1.5 : -0.3);
                    moved.Add(new AxisAlignedBox3d(box.Min + shift, box.Max + shift));
                }
                k++;
            }
            var refitted = new TriangleBoxTree(orig);
            refitted.Refit(moved);
            var fresh = new TriangleBoxTree(new List<AxisAlignedBox3d>(moved));

            for (int q = 0; q < moved.Count; q += 5) {
                var rList = new List<int>();
                var fList = new List<int>();
                refitted.Query(moved[q], rList);
                fresh.Query(moved[q], fList);
                rList.Sort();
                fList.Sort();
                Assert.Equal(fList, rList);
            }
        }
    }
}
