using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2451: ExactMeshArrangement.triangulate_touched inserts the points of a face with more than BrioMinPoints points in a
    /// BRIO + Hilbert order instead of the monotone ComparePoints order (quadratic Lawson flips and locate() walks on thousands
    /// of nearly collinear points). Same points and constraints, same triangle count; only the diagonals of cocircular points
    /// may differ. Procedural input: a rotated fan cylinder minus a rotated box (the box_hub case of #2230).
    /// </summary>
    public class ExactTriangulationBrioOrderTests
    {
        internal static DMesh3 FanCylinderPub(double r, double h, int s) => FanCylinder(r, h, s);
        internal static DMesh3 BoxPub(double a, double b, double c, double d, double e, double f) => Box(a, b, c, d, e, f);
        static DMesh3 FanCylinder(double r, double h, int slices)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(0, 0, 0));
            int tc = m.AppendVertex(new Vector3d(0, 0, h));
            var lo = new int[slices];
            var hi = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double a = 2.0 * Math.PI * i / slices;
                lo[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0));
                hi[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), h));
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bc, lo[j], lo[i]);
                m.AppendTriangle(tc, hi[i], hi[j]);
                m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(lo[i], hi[j], hi[i]);
            }
            return m;
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
            new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                                new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)))
            }.Generate().MakeDMesh();

        static List<DMesh3> Input(int slices, Similarity s)
        {
            var rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            var rotated = new Similarity("rot37", 1, rot, Vector3d.Zero);
            DMesh3 a = Invariance.Transformed(Invariance.Transformed(FanCylinder(50, 10, slices), rotated), s);
            DMesh3 b = Invariance.Transformed(Invariance.Transformed(Box(-20, -20, -2, 20, 20, 12), rotated), s);
            return new List<DMesh3> { a, b };
        }

        static ExactMeshArrangement Run(List<DMesh3> meshes, int brioMin)
        {
            var arr = new ExactMeshArrangement(meshes) { BrioMinPoints = brioMin };
            arr.Compute();
            return arr;
        }

        static string P(ExactMeshArrangement arr, int id)
        {
            Vector3d p = arr.Approx(arr.Canonical(id));
            return p.x.ToString("R") + "," + p.y.ToString("R") + "," + p.z.ToString("R");
        }

        // the triangles in output order, by coordinates
        static List<string> Triangles(ExactMeshArrangement arr) =>
            arr.Output.Select(t => t.Mesh + "/" + t.Source + ":" + P(arr, t.A) + "|" + P(arr, t.B) + "|" + P(arr, t.C)).ToList();

        static double TotalArea(ExactMeshArrangement arr)
        {
            double s = 0;
            foreach (var t in arr.Output) {
                Vector3d a = arr.Approx(arr.Canonical(t.A)), b = arr.Approx(arr.Canonical(t.B)), c = arr.Approx(arr.Canonical(t.C));
                s += 0.5 * (b - a).Cross(c - a).Length;
            }
            return s;
        }

        [Fact]
        public void Brio_ReordersLargeFaces_SameVerticesTriangleCountAndArea()
        {
            var meshes = Input(400, Similarity.Identity);
            var mono = Run(Input(400, Similarity.Identity), -1);
            var brio = Run(meshes, 64);
            Assert.True(brio.BrioFaces >= 8, "faces reordered: " + brio.BrioFaces);
            Assert.Equal(0, mono.BrioFaces);
            Assert.Equal(mono.Output.Count, brio.Output.Count);
            // the vertices of the triangulation (not the diagonals) are the same points
            var vm = new HashSet<string>(mono.Output.SelectMany(t => new[] { P(mono, t.A), P(mono, t.B), P(mono, t.C) }));
            var vb = new HashSet<string>(brio.Output.SelectMany(t => new[] { P(brio, t.A), P(brio, t.B), P(brio, t.C) }));
            Assert.True(vm.SetEquals(vb));
            Assert.Equal(mono.ConstraintEdges.Count, brio.ConstraintEdges.Count);
            // (grid units, areas up to 1e36: the sums differ in the order of the terms only)
            double am = TotalArea(mono), ab = TotalArea(brio);
            Assert.True(Math.Abs(am - ab) <= 1e-12 * Math.Max(am, ab), "area " + am + " vs " + ab);
        }

        [Fact]
        public void Brio_SmallFaces_AreBitIdenticalToMonotone()
        {
            // 24 slices: at most 6 points per face, below the gate
            var mono = Run(Input(24, Similarity.Identity), -1);
            var brio = Run(Input(24, Similarity.Identity), 64);
            Assert.Equal(0, brio.BrioFaces);
            Assert.Equal(Triangles(mono), Triangles(brio));
        }

        [Fact]
        public void Brio_Order_IsAPermutationThatIsSpreadFirstAndLocalAfterwards()
        {
            // the box faces carry the points of both cap lines (nearly collinear): the order must not be the monotone one
            // (spread: the first points cover the face), and each round must follow the curve (local: consecutive points of
            // the last round are neighbours in the ComparePoints order, which fails for a wrong projection or no curve)
            var arr = Run(Input(400, Similarity.Rotated), 64);
            int checkedFaces = 0;
            var bySource = arr.Output.GroupBy(o => o.Source).ToDictionary(g => g.Key, g => g.ToList());
            foreach (var kv in bySource) {
                var t = arr.Triangles[kv.Key];
                var set = new HashSet<int>(kv.Value.SelectMany(o => new[] { arr.Canonical(o.A), arr.Canonical(o.B), arr.Canonical(o.C) }));
                for (int c = 0; c < 3; ++c) set.Remove(arr.Canonical(t.Corners[c]));
                int[] pts = set.ToArray();
                Array.Sort(pts, arr.ComparePoints);
                if (pts.Length <= 70) continue;
                int[] order = arr.insertion_order(t, pts);
                Assert.Equal(pts.Length, order.Length);
                var rank = new Dictionary<int, int>();
                for (int k = 0; k < pts.Length; ++k) rank[pts[k]] = k;
                Assert.Equal(Enumerable.Range(0, pts.Length), order.Select(p => rank[p]).OrderBy(r => r));
                int m = pts.Length;
                // the first quarter: spread over more than half of the ranks (monotone: a quarter)
                int head = m / 4;
                var firstRanks = order.Take(head).Select(p => rank[p]).ToList();
                Assert.True(firstRanks.Max() - firstRanks.Min() > m / 2, "head spread " + (firstRanks.Max() - firstRanks.Min()) + " of " + m);
                // the last half (the biggest round): consecutive points are close in rank
                var tail = order.Skip(m / 2).Select(p => rank[p]).ToList();
                double jump = 0;
                for (int k = 1; k < tail.Count; ++k) jump += Math.Abs(tail[k] - tail[k - 1]);
                Assert.True(jump / (tail.Count - 1) < 12, "mean jump " + jump / (tail.Count - 1));
                checkedFaces++;
            }
            Assert.True(checkedFaces >= 4, "faces " + checkedFaces);
        }

        [Fact]
        public void Brio_CutsTheLawsonFlipsOfNearlyCollinearFaces()
        {
            // 16k input triangles: about 1000 points per box face on two nearly collinear lines. The monotone order flips
            // quadratically often (82k flips here, 4.9M at 128k triangles), BRIO + Hilbert about n log n (13k).
            // (rotated: generic faces; identity: faces perpendicular to an axis, where the projection must drop that axis)
            foreach (var sim in new[] { Similarity.Rotated, Similarity.Identity }) {
                var mono = Run(Input(4000, sim), -1);
                var brio = Run(Input(4000, sim), 64);
                Assert.True(mono.TriangulationFlips > 40000, sim + " monotone flips " + mono.TriangulationFlips);
                Assert.True(brio.TriangulationFlips * 3 < mono.TriangulationFlips, sim + " flips " + brio.TriangulationFlips + " vs " + mono.TriangulationFlips);
            }
        }

        [Fact]
        public void Brio_Boolean_IsCleanAndClosed()
        {
            var meshes = Input(400, Similarity.Rotated);
            var eb = new ExactMeshBoolean(meshes[0], meshes[1], ExactMeshBoolean.Operations.Difference);
            eb.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, eb.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(eb.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void Brio_Pow2Similarities_GiveTheSameTrianglesBitForBit()
        {
            // the order depends on approximations scaled by 2^k exactly: same keys, same insertion order, same triangles
            var identity = Run(Input(400, Similarity.Identity), 64);
            foreach (var s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                var arr = Run(Input(400, s), 64);
                Assert.Equal(identity.Output.Count, arr.Output.Count);
                var back = arr.Output.Select(t => string.Join("|", new[] { t.A, t.B, t.C }.Select(v => Normalize(Math.Pow(2.0, arr.ScaleExp) * arr.Approx(arr.Canonical(v)) / s.Scale)))).ToList();
                var ref0 = identity.Output.Select(t => string.Join("|", new[] { t.A, t.B, t.C }.Select(v => Normalize(Math.Pow(2.0, identity.ScaleExp) * identity.Approx(identity.Canonical(v)))))).ToList();
                Assert.Equal(ref0, back);
            }
        }

        static string Normalize(Vector3d p) => p.x.ToString("R") + "," + p.y.ToString("R") + "," + p.z.ToString("R");

        [Fact]
        public void Brio_IsDeterministic_RepeatedAndSerialEqualParallel()
        {
            var first = Triangles(Run(Input(400, Similarity.Rotated), 64));
            Assert.Equal(first, Triangles(Run(Input(400, Similarity.Rotated), 64)));
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal(first, Triangles(Run(Input(400, Similarity.Rotated), 64)));
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }

        [Fact]
        public void Brio_ReuseOfOneInstance_ComputeTwice()
        {
            var arr = Run(Input(400, Similarity.Identity), 64);
            var first = Triangles(arr);
            arr.Compute();
            Assert.Equal(first, Triangles(arr));
        }
    }
}
