using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2579) The two wedges of a straight crease with a vertex M in its middle share their end cap at M (the same points of the same cross-section, opposite in orientation), and the
    // exact union cancels them. When a face next to the far end of the first wedge makes the miter protrude (a chamfer at the end of the crease), the wedge is clipped by that face's
    // plane, and the plane can cut the cap at M as well: the cap of the clipped wedge is a smaller polygon than the cap of the other wedge. The points of a cap are coplanar only up to
    // rounding, the two triangulations enclose a sliver, the union kept it as a hair-thin membrane with its apex at M, and the verification refused the offset ("result vertex distance
    // (0*d) is below offset distance bound (0.9*d)"). The plane now clips every wedge that shares the cap it splits.
    public class MeshMiteredOffsetSharedCapTests
    {
        // a box (x in -1..1, y in -1.3..1.3, z in -0.9..0.9) with the corner (-1, -1.3, -0.9) cut off by the triangle A, B, C (at the fractions tA, tB, tC of the three box edges from the
        // corner) and a vertex M in the middle of the box edge from A to the next corner (the crease of the bottom and the front face, which ends at the chamfer face): rotated by a random
        // rotation and with shuffled, rotated triangle lists, so the normals are generic and the caps of the wedges are not exactly coplanar
        internal static DMesh3 ChamferedBoxWithCreaseVertex(int seed, double tA, double tB, double tC)
        {
            var pts = new List<Vector3d>();
            int Add(double x, double y, double z) { pts.Add(new Vector3d(x, y, z)); return pts.Count - 1; }
            var v = new int[8];
            for (int i = 1; i < 8; ++i) v[i] = Add((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1.3 : 1.3, (i & 4) == 0 ? -0.9 : 0.9);
            var corner = new Vector3d(-1, -1.3, -0.9);
            Vector3d pa = corner + tA * (pts[v[1]] - corner), pb = corner + tB * (pts[v[2]] - corner), pc = corner + tC * (pts[v[4]] - corner);
            int a = Add(pa.x, pa.y, pa.z), b = Add(pb.x, pb.y, pb.z), c = Add(pc.x, pc.y, pc.z);
            Vector3d pm = pa + 0.5 * (pts[v[1]] - pa);
            int m = Add(pm.x, pm.y, pm.z);
            var faces = new List<int[]> {
                new[] { a, m, v[1], v[3], v[2], b }, new[] { b, v[2], v[6], v[4], c }, new[] { a, m, v[1], v[5], v[4], c },
                new[] { v[2], v[3], v[7], v[6] }, new[] { v[4], v[5], v[7], v[6] }, new[] { v[1], v[3], v[7], v[5] }, new[] { a, b, c } };
            var tris = new List<Index3i>();
            foreach (int[] face in faces)
            {
                int[] f = face;
                // (the fan starts after the collinear run a, m, v1, so that no triangle is degenerate)
                if (f.Contains(m)) { int k0 = (Array.IndexOf(face, v[1]) + 1) % face.Length; f = face.Skip(k0).Concat(face.Take(k0)).ToArray(); }
                var normal = Vector3d.Zero;
                var centre = Vector3d.Zero;
                for (int i = 0; i < f.Length; ++i) { normal += pts[f[i]].Cross(pts[f[(i + 1) % f.Length]]); centre += pts[f[i]] / f.Length; }
                bool flip = normal.Dot(centre) < 0;
                for (int i = 1; i < f.Length - 1; ++i) tris.Add(flip ? new Index3i(f[0], f[i + 1], f[i]) : new Index3i(f[0], f[i], f[i + 1]));
            }
            var rng = new Random(seed);
            Vector3d axis = new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized;
            var q = new Quaterniond(axis, 360.0 * rng.NextDouble());
            var mesh = new DMesh3();
            foreach (Vector3d p in pts) mesh.AppendVertex(q * p);
            var rr = new Random(seed * 7 + 1);
            foreach (Index3i t in tris.OrderBy(_ => rr.Next()))
            {
                int k = rr.Next(3);
                mesh.AppendTriangle(k == 0 ? t.a : k == 1 ? t.b : t.c, k == 0 ? t.b : k == 1 ? t.c : t.a, k == 0 ? t.c : k == 1 ? t.a : t.b);
            }
            return mesh;
        }

        static MeshMiteredOffset Run(DMesh3 m, double d, double miterLimit)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = miterLimit, SafeRounding = true };
            op.Compute();
            return op;
        }

        // the offset succeeds, is closed, clean, contains the input, and every vertex of it is at least 0.9 d from the input (the bound of the verification, checked again here)
        static void AssertOffsetSucceeded(MeshMiteredOffset op, DMesh3 input, double d, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed(), label);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(Invariance.Volume(op.Result) > Invariance.Volume(input), label);
            var tree = new DMeshAABBTree3(input, true);
            foreach (int vid in op.Result.VertexIndices())
            {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(vid), out double dist);
                Assert.True(dist >= 0.9 * d, label + ": vertex at " + dist / d + " d");
            }
        }

        [Fact]
        public void TheBuilder_GivesAClosedSolidWithAVertexInTheCrease()
        {
            DMesh3 mesh = ChamferedBoxWithCreaseVertex(1, 0.9, 0.2, 0.9);
            Assert.Equal(11, mesh.VertexCount);
            Assert.True(mesh.IsClosed());
            Assert.True(Invariance.Volume(mesh) > 0);
        }

        // each of these failed on master (the vertex distance in the message, or RoundingNotClean for the last two)
        [Theory]
        [InlineData(0.9, 0.2, 0.9, 1, 0.2, 4.0)]    // 0.16 d
        [InlineData(0.9, 0.2, 0.9, 9, 0.2, 4.0)]    // 0 d, the vertex M
        [InlineData(0.9, 0.2, 0.9, 9, 0.2, 2.0)]
        [InlineData(0.9, 0.2, 0.9, 7, 0.2, 4.0)]    // 0.25 d
        [InlineData(0.9, 0.9, 0.2, 1, 0.2, 2.0)]    // 0 d
        [InlineData(0.9, 0.9, 0.2, 8, 0.2, 4.0)]    // 0 d
        [InlineData(0.9, 0.9, 0.2, 7, 0.2, 2.0)]    // 0.08 d
        [InlineData(0.9, 0.2, 0.9, 12, 0.2, 2.0)]   // RoundingNotClean
        [InlineData(0.9, 0.9, 0.2, 12, 0.2, 4.0)]   // RoundingNotClean
        public void ChamferedCrease_Outward_Succeeds(double tA, double tB, double tC, int seed, double d, double miterLimit)
        {
            DMesh3 mesh = ChamferedBoxWithCreaseVertex(seed, tA, tB, tC);
            AssertOffsetSucceeded(Run(mesh, d, miterLimit), mesh, d, $"cut {tA}/{tB}/{tC} seed {seed} d {d} miter {miterLimit}");
        }

        // the 2^k frames give the scaled result bit for bit (the planes the wedges exchange are scaled exactly, and the canonical order is the same), every other frame a successful offset
        [Theory]
        [InlineData(0.9, 0.2, 0.9, 9, 0.2, 4.0)]
        [InlineData(0.9, 0.9, 0.2, 1, 0.2, 2.0)]
        public void ChamferedCrease_Outward_Pow2FramesBitForBit(double tA, double tB, double tC, int seed, double d, double miterLimit)
        {
            DMesh3 input = ChamferedBoxWithCreaseVertex(seed, tA, tB, tC);
            MeshMiteredOffset reference = Run(input, d, miterLimit);
            AssertOffsetSucceeded(reference, input, d, "reference");
            int exactFrames = 0;
            foreach (Similarity s in Similarity.All())
            {
                DMesh3 framed = Invariance.Transformed(input, s);
                double ds = s.ApplyLength(d);
                MeshMiteredOffset op = Run(framed, ds, miterLimit);
                AssertOffsetSucceeded(op, framed, ds, s.Name);
                if (s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero)
                {
                    ++exactFrames;
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                }
            }
            Assert.True(exactFrames > 0);
        }

        [Fact]
        public void ChamferedCrease_Outward_ReuseGivesTheSameResult()
        {
            DMesh3 input = ChamferedBoxWithCreaseVertex(9, 0.9, 0.2, 0.9);
            var op = new MeshMiteredOffset { Mesh = input, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.2, MiterLimit = 4.0, SafeRounding = true };
            Assert.True(op.Compute());
            var first = new DMesh3(op.Result);
            Assert.True(op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }

        // the pipeline fuzzer's shrunk chain of #2579 (nightly seed 1021586's family): a MiteredOffset of the Boolean of a remeshed solid, a vertex in a straight crease at a clipped wedge
        [Fact]
        public void PipelineChain_MiteredOffset_ShrunkChainOf2579()
        {
            var chain = PipelineChain.Parse("cylinder 3 78 | SimilarityTransform 203067 | QuadRemesh 987923 | SolidBoolean 522835 | FarOffset 178052 | ExactBoolean 209813 | SolidBoolean 964525 | QuadRemesh 751483 | MiteredOffset 655618");
            PipelineFailure f = PipelineFuzzer.Run(chain, new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }

        // ---- the book of planned wedges (unit level) ----

        static readonly Vector3d[] Profile = { Vector3d.Zero, new Vector3d(0, 0.1, 0), new Vector3d(0.1, 0.1, 0), new Vector3d(0.1, 0, 0) };

        static MeshMiteredOffset.WedgeClipPlan Wedge(int idA, int idB, Vector3d pa, Vector3d pb, params (Vector3d n, Vector3d origin, double offset, int patch)[] own)
        {
            return new MeshMiteredOffset.WedgeClipPlan { IdA = idA, IdB = idB, Pa = pa, Pb = pb, Profile = Profile, Eps = 1e-12, Own = own.Length == 0 ? null : own.ToList() };
        }

        // (the cap polygon at a vertex at the origin spans y from 0 to 0.1: this plane cuts it at y = 0.05, the other one lies above it)
        static readonly (Vector3d n, Vector3d origin, double offset, int patch) SplittingPlane = (Vector3d.AxisY, Vector3d.Zero, 0.05, 1);
        static readonly (Vector3d n, Vector3d origin, double offset, int patch) MissingPlane = (Vector3d.AxisY, Vector3d.Zero, 0.5, 2);

        static MeshMiteredOffset.WedgeClipBook Book(params (int a, int b, MeshMiteredOffset.WedgeClipPlan plan)[] plans)
        {
            var book = new MeshMiteredOffset.WedgeClipBook { Collecting = true };
            foreach (var p in plans) book.Add((false, p.a, p.b), p.plan);
            book.Propagate();
            book.Collecting = false;
            return book;
        }

        [Fact]
        public void Book_APlaneThatSplitsASharedCapClipsTheOtherWedgeToo()
        {
            // wedge 1 ends at vertex 5 (at the origin) with a plane that splits the cap there; wedge 2 starts at vertex 5 with the same profile
            var w1 = Wedge(4, 5, new Vector3d(-1, 0, 0), Vector3d.Zero, SplittingPlane);
            var w2 = Wedge(5, 6, Vector3d.Zero, new Vector3d(1, 0, 0));
            var book = Book((4, 5, w1), (5, 6, w2));
            Assert.Null(w1.Extra);
            Assert.Single(w2.Extra);
            Assert.True(w1.Shared && w2.Shared);
            var merged = book.Merge((false, 5, 6), null);
            Assert.Single(merged);
            Assert.Equal(SplittingPlane, merged[0]);
        }

        [Fact]
        public void Book_APlaneThatDoesNotSplitTheCapIsNotShared()
        {
            var w1 = Wedge(4, 5, new Vector3d(-1, 0, 0), Vector3d.Zero, MissingPlane);
            var w2 = Wedge(5, 6, Vector3d.Zero, new Vector3d(1, 0, 0));
            var book = Book((4, 5, w1), (5, 6, w2));
            Assert.Null(w2.Extra);
            Assert.False(w1.Shared || w2.Shared);
            Assert.Null(book.Merge((false, 5, 6), null));
            var own = new List<(Vector3d n, Vector3d origin, double offset, int patch)> { MissingPlane };
            Assert.Same(own, book.Merge((false, 4, 5), own));   // (a wedge with nothing exchanged keeps its list and its order)
        }

        [Fact]
        public void Book_WedgesWithAnotherCrossSectionDoNotShareACap()
        {
            var w1 = Wedge(4, 5, new Vector3d(-1, 0, 0), Vector3d.Zero, SplittingPlane);
            var w2 = Wedge(5, 6, Vector3d.Zero, new Vector3d(1, 0, 0));
            w2.Profile = new[] { Vector3d.Zero, new Vector3d(0, 0.1, 0), new Vector3d(0.1, 0.1, 1e-9), new Vector3d(0.1, 0, 0) };
            Book((4, 5, w1), (5, 6, w2));
            Assert.Null(w2.Extra);
        }

        [Fact]
        public void Book_ThePlaneTravelsAlongAChainWhileItSplitsTheCaps()
        {
            // wedge 1 (plane) | vertex 5 | wedge 2 | vertex 6 | wedge 3 | vertex 7 | wedge 4: the plane splits the caps at 5 and 6 (the wedges lie along y = 0, the caps at 5 and 6 span y 0 to 0.1), not the cap at 7
            // (wedge 3 ends at vertex 7 with the cap shifted up by 0.2)
            var w1 = Wedge(4, 5, new Vector3d(-1, 0, 0), Vector3d.Zero, SplittingPlane);
            var w2 = Wedge(5, 6, Vector3d.Zero, new Vector3d(1, 0, 0));
            var w3 = Wedge(6, 7, new Vector3d(1, 0, 0), new Vector3d(2, 0.2, 0));
            var w4 = Wedge(7, 8, new Vector3d(2, 0.2, 0), new Vector3d(3, 0.2, 0));
            Book((6, 7, w3), (5, 6, w2), (4, 5, w1), (7, 8, w4));   // (the groups are met in the order that needs a second round)
            Assert.Single(w2.Extra);
            Assert.Single(w3.Extra);
            Assert.Null(w4.Extra);
        }

        [Fact]
        public void Book_TheTwoWedgesClipTheirPlanesInOneCanonicalOrder()
        {
            var other = (Vector3d.AxisY, Vector3d.Zero, 0.02, 3);
            var w1 = Wedge(4, 5, new Vector3d(-1, 0, 0), Vector3d.Zero, SplittingPlane, other);
            var w2 = Wedge(5, 6, Vector3d.Zero, new Vector3d(1, 0, 0));
            var book = Book((4, 5, w1), (5, 6, w2));
            var a = book.Merge((false, 4, 5), w1.Own);
            var b = book.Merge((false, 5, 6), null);
            Assert.Equal(2, a.Count);
            Assert.Equal(a, b);
            Assert.True(a[0].offset < a[1].offset);   // (sorted, whichever order the planes were found in)
        }

        [Fact]
        public void Book_APlaneWithTheWholeCapOutsideOrOnlyTouchingItIsNotShared()
        {
            // (a plane that has the whole cap outside would remove the other wedge's cap, one that only touches it leaves the polygon as it is: neither splits the cap)
            foreach (var plane in new[] { (Vector3d.AxisY, Vector3d.Zero, -0.5, 4), (Vector3d.AxisY, Vector3d.Zero, 0.1, 5), (Vector3d.AxisY, Vector3d.Zero, 0.0, 6) })
            {
                var w1 = Wedge(4, 5, new Vector3d(-1, 0, 0), Vector3d.Zero, plane);
                var w2 = Wedge(5, 6, Vector3d.Zero, new Vector3d(1, 0, 0));
                Book((4, 5, w1), (5, 6, w2));
                Assert.True(w2.Extra == null, "plane at " + plane.Item3);
            }
        }

        [Fact]
        public void EmitEdgeWedge_AnInheritedPlaneThatWouldRemoveTheWedgeIsLeftOut()
        {
            // a wedge along x with the faces y and z; the plane x <= -5 would clip all of it away: as a plane of its own that refuses the wedge (as before), as an inherited plane it is dropped
            // and the wedge is emitted with its own planes (none)
            var plane = (new Vector3d(1, 0, 0), Vector3d.Zero, -5.0, 1);
            var plan = new MeshMiteredOffset.WedgeClipPlan { Profile = Profile, Eps = 1e-12, Extra = new List<(Vector3d n, Vector3d origin, double offset, int patch)> { plane }, Shared = true };
            var book = new MeshMiteredOffset.WedgeClipBook();
            book.Add((false, 0, 1), plan);
            var dst = new DMesh3();
            bool nonPositive = false;
            // (the first pass only plans the wedge: nothing is emitted, the wedge is booked, and the caller counts it as not emitted)
            var planning = new MeshMiteredOffset.WedgeClipBook { Collecting = true };
            Assert.False(MeshMiteredOffset.emit_edge_wedge(dst, Vector3d.Zero, new Vector3d(1, 0, 0), 0, 1, new Vector3d(0, -1, 0), Vector3d.AxisY, Vector3d.AxisZ, 0.1, 3.0, false, 0, 1,
                new List<List<int>>[2], new Dictionary<long, int>(), new Vector3d[2], out _, ref nonPositive, null, planning));
            Assert.Equal(0, dst.TriangleCount);
            Assert.Equal(1, planning.Count);
            bool ok = MeshMiteredOffset.emit_edge_wedge(dst, Vector3d.Zero, new Vector3d(1, 0, 0), 0, 1, new Vector3d(0, -1, 0), Vector3d.AxisY, Vector3d.AxisZ, 0.1, 3.0, false, 0, 1,
                new List<List<int>>[2], new Dictionary<long, int>(), new Vector3d[2], out _, ref nonPositive, null, book);
            Assert.True(ok);
            Assert.True(dst.TriangleCount >= 8);
            Assert.True(Invariance.Volume(dst) > 0);
        }
    }
}
